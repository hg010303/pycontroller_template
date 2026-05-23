#!/usr/bin/env python
from __future__ import annotations

from threading import Lock

import numpy as np
import rospy
import tf
import tf.transformations as tft
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

from pycontroller_template.msg import ActionChunk


def quaternion_to_axis_angle(q: np.ndarray) -> tuple[np.ndarray, float]:
    q_norm = q / np.linalg.norm(q)
    angle = 2 * np.arccos(np.clip(q_norm[-1], -1.0, 1.0))

    sin_theta = np.sqrt(max(1 - q_norm[-1] ** 2, 0.0))
    if sin_theta < 1e-6:
        axis = np.array([1.0, 0.0, 0.0])
    else:
        axis = q_norm[:-1] / sin_theta

    angle = min(angle, 2 * np.pi - angle)
    return axis, angle


class Waypoint:
    """A densified tracker waypoint: pose plus the source chunk gripper value."""

    __slots__ = ("pos", "quat", "gripper")

    def __init__(self, pos: np.ndarray, quat: np.ndarray, gripper: float) -> None:
        self.pos = np.asarray(pos)
        self.quat = np.asarray(quat)
        self.gripper = float(gripper)


class TrackingNode:
    def __init__(self) -> None:
        traj_input_topic = rospy.get_param("~traj_input_topic", "/cmd_trajectory")
        reset_input_topic = rospy.get_param("~reset_input_topic", "/cmd_pose_reset")
        pose_output_topic = rospy.get_param("~pose_output_topic", "/goal")
        gripper_output_topic = rospy.get_param(
            "~gripper_output_topic", "/gripper/joint_commands"
        )
        last_cmd_pose_topic = rospy.get_param("~last_cmd_pose_topic", "/last_cmd_pose")
        chunk_done_topic = rospy.get_param("~chunk_done_topic", "/chunk_done")

        self._ee_frame = rospy.get_param("~ee_frame", "panda_EE")
        self._base_frame = rospy.get_param("~base_frame", "panda_link0")
        self._distance_resolution = rospy.get_param("~distance_resolution", 0.02)
        self._angle_resolution = rospy.get_param("~angle_resolution", 0.2)
        self._tracking_mode = rospy.get_param("~tracking_mode", "CLOSED_LOOP")
        self._tracking_distance_threshold = rospy.get_param(
            "~tracking_distance_threshold", 0.05
        )
        self._tracking_angle_threshold = rospy.get_param(
            "~tracking_angle_threshold", 0.2
        )

        self._pose_cmd_pub = rospy.Publisher(pose_output_topic, PoseStamped, queue_size=1)
        self._gripper_pub = rospy.Publisher(gripper_output_topic, JointState, queue_size=1)
        self._last_cmd_pose_pub = rospy.Publisher(
            last_cmd_pose_topic, PoseStamped, queue_size=1, latch=True
        )
        self._chunk_done_pub = rospy.Publisher(chunk_done_topic, Empty, queue_size=1)
        self._vis_traj_pub = rospy.Publisher(
            "/planned_trajectory", MarkerArray, queue_size=1
        )

        self._tf_listener = tf.TransformListener()
        self._trajectory_mutex = Lock()
        self._trajectory: list[Waypoint] = []
        self._pending_trajectory: list[Waypoint] | None = None
        self._was_tracking = False

        rospy.Subscriber(
            traj_input_topic, ActionChunk, self._chunk_cb, queue_size=1
        )
        rospy.Subscriber(
            reset_input_topic, PoseStamped, self._reset_pose_cb, queue_size=1
        )

        rospy.loginfo("Tracking node initialized.")
        rospy.loginfo(f"  chunk input: {traj_input_topic}")
        rospy.loginfo(f"  reset input: {reset_input_topic}")
        rospy.loginfo(f"  pose output: {pose_output_topic}")
        rospy.loginfo(f"  gripper output: {gripper_output_topic}")
        rospy.loginfo(
            f"  resolution: {self._distance_resolution} m / {self._angle_resolution} rad"
        )

    def _lookup_ee(self, time: rospy.Time) -> tuple[np.ndarray, np.ndarray] | None:
        try:
            self._tf_listener.waitForTransform(
                self._base_frame, self._ee_frame, time, rospy.Duration(0.2)
            )
            pos, ori = self._tf_listener.lookupTransform(
                self._base_frame, self._ee_frame, time
            )
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            rospy.logwarn_throttle(1, "Could not get current end-effector pose.")
            return None
        return np.asarray(pos), np.asarray(ori)

    def _publish_pose(self, wp: Waypoint, stamp: rospy.Time) -> None:
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = self._base_frame
        pose_msg.header.stamp = stamp
        pose_msg.pose.position.x = wp.pos[0]
        pose_msg.pose.position.y = wp.pos[1]
        pose_msg.pose.position.z = wp.pos[2]
        pose_msg.pose.orientation.x = wp.quat[0]
        pose_msg.pose.orientation.y = wp.quat[1]
        pose_msg.pose.orientation.z = wp.quat[2]
        pose_msg.pose.orientation.w = wp.quat[3]
        self._pose_cmd_pub.publish(pose_msg)

        gripper_msg = JointState()
        gripper_msg.header.stamp = stamp
        gripper_msg.position = [1.0 - wp.gripper]
        self._gripper_pub.publish(gripper_msg)

    def _tracking_cb(self, _event) -> None:
        with self._trajectory_mutex:
            if self._pending_trajectory is not None:
                self._trajectory = self._pending_trajectory
                self._pending_trajectory = None

        if len(self._trajectory) == 0:
            if self._was_tracking:
                self._was_tracking = False
                self._chunk_done_pub.publish(Empty())
            return

        ee = self._lookup_ee(rospy.Time.now())
        if ee is None:
            return
        curr_pos, curr_ori = ee

        # Find the furthest progressed waypoint still within the tracking
        # threshold — lets us drop already-reached waypoints.
        best_dist = -np.inf
        best_ori_dist = np.inf
        best_idx: int | None = None
        for i, wp in enumerate(self._trajectory):
            dist = np.linalg.norm(curr_pos - wp.pos)
            _, ori_dist = quaternion_to_axis_angle(
                tft.quaternion_multiply(curr_ori, tft.quaternion_inverse(wp.quat))
            )
            if dist < self._tracking_distance_threshold and dist >= best_dist:
                best_dist = dist
                best_ori_dist = ori_dist
                best_idx = i

        on_track = (
            best_idx is not None
            and best_dist < self._tracking_distance_threshold
            and best_ori_dist < self._tracking_angle_threshold
        )
        if self._tracking_mode == "OPEN_LOOP" or on_track:
            with self._trajectory_mutex:
                idx = min(best_idx + 1, len(self._trajectory) - 1) if best_idx is not None else 0
                self._trajectory = self._trajectory[idx:]
            self._vis_trajectory()
            if len(self._trajectory) == 0:
                self._was_tracking = False
                self._chunk_done_pub.publish(Empty())
                return

        self._was_tracking = True
        self._publish_pose(self._trajectory[0], rospy.Time.now())

    def _densify_segment(
        self,
        start_pos: np.ndarray,
        start_quat: np.ndarray,
        end_pos: np.ndarray,
        end_quat: np.ndarray,
        gripper: float,
        include_start: bool,
    ) -> list[Waypoint]:
        delta_position = end_pos - start_pos
        delta_orientation = tft.quaternion_multiply(
            end_quat, tft.quaternion_inverse(start_quat)
        )
        _, delta_angle = quaternion_to_axis_angle(delta_orientation)

        n_steps = max(
            int(np.ceil(delta_angle / self._angle_resolution)),
            int(np.ceil(np.linalg.norm(delta_position) / self._distance_resolution)),
            1,
        )

        samples: list[Waypoint] = []
        first = 0 if include_start else 1
        for i in range(first, n_steps + 1):
            t = i / n_steps
            pos = start_pos + t * delta_position
            quat = np.asarray(tft.quaternion_slerp(start_quat, end_quat, t))
            samples.append(Waypoint(pos, quat, gripper))
        return samples

    def _chunk_cb(self, msg: ActionChunk) -> None:
        if len(msg.poses) == 0:
            return
        if len(msg.gripper) != len(msg.poses):
            rospy.logwarn(
                f"ActionChunk has {len(msg.poses)} poses but "
                f"{len(msg.gripper)} gripper values; ignoring chunk."
            )
            return

        ee = self._lookup_ee(rospy.Time.now())
        if ee is None:
            return
        prev_pos, prev_quat = ee

        densified: list[Waypoint] = []
        for i, pose in enumerate(msg.poses):
            end_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
            end_quat = np.array(
                [
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ]
            )
            gripper = float(msg.gripper[i])
            densified.extend(
                self._densify_segment(
                    prev_pos, prev_quat, end_pos, end_quat,
                    gripper=gripper, include_start=False,
                )
            )
            prev_pos, prev_quat = end_pos, end_quat

        with self._trajectory_mutex:
            self._pending_trajectory = densified

        # Latch the final commanded waypoint so the controller node can use it
        # as the integration anchor for the next chunk.
        final_pose = PoseStamped()
        final_pose.header.frame_id = self._base_frame
        final_pose.header.stamp = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()
        final_pose.pose = msg.poses[-1]
        self._last_cmd_pose_pub.publish(final_pose)

        self._vis_trajectory()

    def _reset_pose_cb(self, msg: PoseStamped) -> None:
        ee = self._lookup_ee(rospy.Time.now())
        if ee is None:
            return
        curr_pos, curr_ori = ee

        end_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        end_quat = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
        )
        densified = self._densify_segment(
            curr_pos, curr_ori, end_pos, end_quat, gripper=0.0, include_start=False
        )
        with self._trajectory_mutex:
            self._pending_trajectory = densified

        latched = PoseStamped()
        latched.header.frame_id = self._base_frame
        latched.header.stamp = rospy.Time.now()
        latched.pose = msg.pose
        self._last_cmd_pose_pub.publish(latched)
        self._vis_trajectory()

    def _vis_trajectory(self) -> None:
        clear = Marker()
        clear.header.frame_id = self._base_frame
        clear.header.stamp = rospy.Time.now()
        clear.action = Marker.DELETEALL
        self._vis_traj_pub.publish(MarkerArray(markers=[clear]))

        markers = MarkerArray()
        for i, wp in enumerate(self._trajectory):
            m = Marker()
            m.header.frame_id = self._base_frame
            m.header.stamp = rospy.Time.now()
            m.id = i
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose.position.x = wp.pos[0]
            m.pose.position.y = wp.pos[1]
            m.pose.position.z = wp.pos[2]
            m.pose.orientation.x = wp.quat[0]
            m.pose.orientation.y = wp.quat[1]
            m.pose.orientation.z = wp.quat[2]
            m.pose.orientation.w = wp.quat[3]
            m.scale.x = 0.05
            m.scale.y = 0.01
            m.scale.z = 0.01
            m.color.a = 1.0
            m.color.r = 1.0
            markers.markers.append(m)
        self._vis_traj_pub.publish(markers)


if __name__ == "__main__":
    rospy.init_node("trajectory_tracker_node", anonymous=True)
    node = TrackingNode()
    freq = rospy.get_param("~frequency", 50)
    rospy.Timer(rospy.Duration(1.0 / freq), node._tracking_cb)
    rospy.spin()
