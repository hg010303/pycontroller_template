#!/usr/bin/env python
import threading

import cv_bridge
import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty
from std_srvs.srv import Empty as EmptySrv
from std_srvs.srv import EmptyResponse, SetBool, SetBoolResponse

from pycontroller_template.controls.chunk_compose import compose_chunk
from pycontroller_template.controls.rl_controller import RlController
from pycontroller_template.utils.data import LatestDataInterpolator
from pycontroller_template.utils.timer import Timer
from pycontroller_template.msg import ActionChunk


_MSG_NAMES_TO_TYPES = {
    "JointState": JointState,
    "Pose": Pose,
    "PoseStamped": PoseStamped,
    "Twist": Twist,
    "Image": Image,
}
CV_BRIDGE = cv_bridge.CvBridge()


class DataConverter:
    @staticmethod
    def convert_joint_msg(msg: JointState) -> np.ndarray:
        return np.array(msg.position)

    @staticmethod
    def convert_pose_msg(msg: Pose) -> np.ndarray:
        return np.array(
            [
                msg.position.x,
                msg.position.y,
                msg.position.z,
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
            ]
        )

    @staticmethod
    def convert_pose_stamped_msg(msg: PoseStamped) -> np.ndarray:
        return DataConverter.convert_pose_msg(msg.pose)

    @staticmethod
    def convert_twist_msg(msg: Twist) -> np.ndarray:
        return np.array(
            [
                msg.linear.x,
                msg.linear.y,
                msg.linear.z,
                msg.angular.x,
                msg.angular.y,
                msg.angular.z,
            ]
        )

    @staticmethod
    def convert_img_msg(msg: Image) -> np.ndarray:
        data = CV_BRIDGE.imgmsg_to_cv2(msg)
        if data.dtype == np.uint8:
            return data.astype(np.float32) / 255.0
        return np.array(msg.data)

    @staticmethod
    def resolve_converter(msg_type: str):
        converters = {
            "JointState": DataConverter.convert_joint_msg,
            "Pose": DataConverter.convert_pose_msg,
            "PoseStamped": DataConverter.convert_pose_stamped_msg,
            "Twist": DataConverter.convert_twist_msg,
            "Image": DataConverter.convert_img_msg,
        }
        if msg_type not in converters:
            raise ValueError(f"Unknown message type {msg_type}.")
        return converters[msg_type]


class DataSubscriber:
    def __init__(
        self, name: str, topic: str, msg_type: str, interpolation_type: str, mutex=None
    ) -> None:
        if msg_type not in _MSG_NAMES_TO_TYPES:
            raise ValueError(f"Unknown message type {msg_type}.")

        self.name = name
        self.topic = topic
        self.msg_type = msg_type
        self._converter = DataConverter.resolve_converter(msg_type)
        self._mutex = threading.Lock() if mutex is None else mutex

        if interpolation_type == "latest":
            self._data = LatestDataInterpolator()
        else:
            raise ValueError(f"Unknown interpolation type {interpolation_type}.")

        self._sub = rospy.Subscriber(
            topic, _MSG_NAMES_TO_TYPES[msg_type], self._cb, queue_size=1
        )

    def _cb(self, msg) -> None:
        msg_data = self._converter(msg)
        with self._mutex:
            self._data.process_raw(msg.header.stamp.to_sec(), msg_data)

    def get_data(self, time) -> np.ndarray | None:
        with self._mutex:
            if len(self._data) == 0:
                return None
            return self._data.get_value(time)


class RosControllerNode:
    """ROS wrapper around an :class:`RlController` policy with action chunking."""

    def __init__(self) -> None:
        device = rospy.get_param("~device", "cpu")
        endpoint_url = rospy.get_param("~internal_controller/endpoint_url")
        instruction = rospy.get_param(
            "~internal_controller/instruction", "Pick up the pan"
        )
        data_key = rospy.get_param(
            "~internal_controller/data_key", "fractal20220817_data"
        )
        image_keys = rospy.get_param(
            "~internal_controller/image_keys", ["external_image", "wrist_image"]
        )
        self._chunk_size = int(rospy.get_param("~internal_controller/chunk_size", 8))
        request_timeout = float(
            rospy.get_param("~internal_controller/request_timeout", 5.0)
        )

        self._max_translation_step = float(
            rospy.get_param("~max_translation_step", 0.05)
        )
        self._anchor_max_age = float(rospy.get_param("~anchor_max_age", 0.5))

        self._timer = Timer("Controller Inference Speed:", print_interval=1.0)
        self._controller = RlController(
            endpoint_url=endpoint_url,
            instruction=instruction,
            data_key=data_key,
            image_keys=image_keys,
            chunk_size=self._chunk_size,
            request_timeout=request_timeout,
            device=device,
        )

        # End-effector workspace box used to clip target positions.
        self._workspace = rospy.get_param(
            "~workspace_box",
            {
                "x_min": 0.3, "x_max": 0.8,
                "y_min": -0.3, "y_max": 0.3,
                "z_min": 0.01, "z_max": 0.5,
            },
        )

        self._reset_pose = rospy.get_param(
            "~reset_pose",
            {
                "frame_id": "panda_link0",
                "position": [0.476, 0.040, 0.15],
                "orientation": [-0.675, 0.737, 0.0, 0.0],
            },
        )
        self._base_frame = self._reset_pose.get("frame_id", "panda_link0")

        self._traj_pub = rospy.Publisher(
            rospy.get_param("~traj_cmd_topic", "/cmd_trajectory"),
            ActionChunk,
            queue_size=1,
        )
        self._reset_pose_pub = rospy.Publisher(
            rospy.get_param("~reset_pose_topic", "/cmd_pose_reset"),
            PoseStamped,
            queue_size=1,
        )
        self._gripper_pub = rospy.Publisher(
            rospy.get_param("~gripper_cmd_topic", "/gripper/joint_commands"),
            JointState,
            queue_size=1,
        )

        self._running = False
        self._chunk_in_flight = False
        self._mutex = threading.Lock()

        # Latest anchor pose (= final commanded waypoint of the previous chunk).
        # Used to integrate the next chunk's EE-frame deltas. Falls back to the
        # measured EE pose when stale or unavailable.
        self._last_cmd_pose: tuple[float, np.ndarray, np.ndarray] | None = None
        self._last_cmd_pose_sub = rospy.Subscriber(
            rospy.get_param("~last_cmd_pose_topic", "/last_cmd_pose"),
            PoseStamped,
            self._handle_last_cmd_pose,
            queue_size=1,
        )
        self._chunk_done_sub = rospy.Subscriber(
            rospy.get_param("~chunk_done_topic", "/chunk_done"),
            Empty,
            self._handle_chunk_done,
            queue_size=1,
        )

        self._subscribers: dict[str, DataSubscriber] = {}
        for observation in rospy.get_param("~observations", []):
            self._subscribers[observation["name"]] = DataSubscriber(
                observation["name"],
                observation["topic"],
                observation["type"],
                observation["interpolation_type"],
                self._mutex,
            )

        rospy.loginfo("Finished setting up pycontroller. Subscribed to:")
        for sub in self._subscribers.values():
            rospy.loginfo(f"- {sub.topic} ({sub.msg_type})")

        self._reset_srv = rospy.Service(
            rospy.get_param("~reset_service", "/reset_controller"),
            EmptySrv,
            self._handle_reset,
        )
        self._start_srv = rospy.Service(
            rospy.get_param("~start_service", "/start_controller"),
            SetBool,
            self._handle_start,
        )

    def _handle_start(self, req: SetBool) -> SetBoolResponse:
        with self._mutex:
            self._running = req.data
            if not self._running:
                self._chunk_in_flight = False
        rospy.loginfo(f"Controller {'started' if req.data else 'stopped'}.")
        return SetBoolResponse(success=True, message="ok")

    def _handle_reset(self, _req) -> EmptyResponse:
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = self._reset_pose["frame_id"]
        pose_msg.header.stamp = rospy.Time.now()
        px, py, pz = self._reset_pose["position"]
        ox, oy, oz, ow = self._reset_pose["orientation"]
        pose_msg.pose.position.x = px
        pose_msg.pose.position.y = py
        pose_msg.pose.position.z = pz
        pose_msg.pose.orientation.x = ox
        pose_msg.pose.orientation.y = oy
        pose_msg.pose.orientation.z = oz
        pose_msg.pose.orientation.w = ow
        self._reset_pose_pub.publish(pose_msg)
        with self._mutex:
            self._running = False
            self._chunk_in_flight = False
            self._last_cmd_pose = None
        return EmptyResponse()

    def _handle_last_cmd_pose(self, msg: PoseStamped) -> None:
        pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        quat = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
        )
        with self._mutex:
            self._last_cmd_pose = (msg.header.stamp.to_sec(), pos, quat)

    def _handle_chunk_done(self, _msg) -> None:
        with self._mutex:
            self._chunk_in_flight = False

    def _resolve_anchor(self, now: float) -> tuple[np.ndarray, np.ndarray] | None:
        """Pick the integration anchor: the most recent commanded waypoint if
        fresh, otherwise the measured EE pose."""
        with self._mutex:
            cached = self._last_cmd_pose
        if cached is not None and (now - cached[0]) < self._anchor_max_age:
            return cached[1], cached[2]

        measured = self._subscribers["ee_pose"].get_data(now)
        if measured is None:
            return None
        return measured[:3], measured[3:]

    def _clip_to_workspace(self, position: np.ndarray) -> np.ndarray:
        wb = self._workspace
        return np.array(
            [
                np.clip(position[0], wb["x_min"], wb["x_max"]),
                np.clip(position[1], wb["y_min"], wb["y_max"]),
                np.clip(position[2], wb["z_min"], wb["z_max"]),
            ]
        )

    def _cap_translation(self, deltas: np.ndarray) -> np.ndarray:
        """Cap each per-step translation magnitude at ``max_translation_step``."""
        capped = deltas.copy()
        norms = np.linalg.norm(capped[:, :3], axis=1)
        too_big = norms > self._max_translation_step
        if np.any(too_big):
            scale = self._max_translation_step / np.maximum(norms[too_big], 1e-9)
            capped[too_big, :3] = capped[too_big, :3] * scale[:, None]
        return capped

    def _publish_chunk(self, actions: np.ndarray, anchor_pos: np.ndarray,
                       anchor_quat: np.ndarray, now: rospy.Time) -> None:
        deltas = self._cap_translation(actions[:, :6])
        positions, quats = compose_chunk(anchor_pos, anchor_quat, deltas)

        chunk_msg = ActionChunk()
        chunk_msg.header.frame_id = self._base_frame
        chunk_msg.header.stamp = now
        for i in range(positions.shape[0]):
            clipped = self._clip_to_workspace(positions[i])
            pose = Pose()
            pose.position.x = clipped[0]
            pose.position.y = clipped[1]
            pose.position.z = clipped[2]
            pose.orientation.x = quats[i, 0]
            pose.orientation.y = quats[i, 1]
            pose.orientation.z = quats[i, 2]
            pose.orientation.w = quats[i, 3]
            chunk_msg.poses.append(pose)
        chunk_msg.gripper = [float(g) for g in actions[:, 6]]
        self._traj_pub.publish(chunk_msg)

    def process(self) -> None:
        with self._mutex:
            if not self._running or self._chunk_in_flight:
                return

        now = rospy.Time.now()
        time_now = now.to_sec()

        observations: dict[str, np.ndarray] = {}
        for observer in self._subscribers.values():
            obs = observer.get_data(time_now)
            if obs is None:
                rospy.logwarn_throttle(
                    1,
                    f"Could not get observation {observer.name} on topic {observer.topic}.",
                )
                return
            observations[observer.name] = obs

        anchor = self._resolve_anchor(time_now)
        if anchor is None:
            rospy.logwarn_throttle(1, "No EE pose anchor available; skipping inference.")
            return
        anchor_pos, anchor_quat = anchor

        with self._timer:
            try:
                output = self._controller(observations)
            except Exception as exc:
                rospy.logerr_throttle(1, f"Policy inference failed: {exc}")
                return

        actions = output["actions"]
        if actions.size == 0:
            rospy.logwarn_throttle(1, "Policy returned an empty action chunk.")
            return

        with self._mutex:
            self._chunk_in_flight = True
        self._publish_chunk(actions, anchor_pos, anchor_quat, now)


if __name__ == "__main__":
    rospy.init_node("controller_node", anonymous=True)
    node = RosControllerNode()
    frequency = rospy.get_param("~frequency", 30)
    rospy.loginfo(f"Controller node tick rate: {frequency} Hz.")
    rospy.Timer(rospy.Duration(1.0 / frequency), lambda _: node.process())
    rospy.spin()
