#!/usr/bin/env python
"""Record teleoperation rosbags for VLA training.

The node spawns a ``rosbag record`` subprocess capturing the topics declared in
``~record_topics``. Each episode is written to its own directory containing the
bag plus a ``metadata.json`` sidecar holding the language instruction. The
companion converter ``scripts/bag_to_lerobot.py`` turns these bags into a
LeRobot dataset.

Services
--------
- ``~start_episode`` (pycontroller_template/StartEpisode):
    ``task`` is the language instruction; ``episode_id`` is an optional name
    (auto-generated from the timestamp when empty). Returns the bag path.
- ``~stop_episode`` (std_srvs/Trigger): finalize the recording.
- ``~discard_episode`` (std_srvs/Trigger): stop and delete the episode dir.
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
import threading
from datetime import datetime
from pathlib import Path

import rospy
from std_srvs.srv import Trigger, TriggerResponse

from pycontroller_template.srv import StartEpisode, StartEpisodeResponse


_DEFAULT_TOPICS = [
    "/camera/color/image_raw",
    "/wrist_camera/color/image_raw",
    "/joint_states",
    "/gripper/joint_commands",
    "/tf",
    "/tf_static",
]


class DataCollectionNode:
    def __init__(self) -> None:
        self._output_dir = Path(
            rospy.get_param("~output_dir", "/tmp/pycontroller_episodes")
        )
        self._output_dir.mkdir(parents=True, exist_ok=True)
        self._topics: list[str] = list(
            rospy.get_param("~record_topics", _DEFAULT_TOPICS)
        )
        self._rosbag_finalize_timeout = float(
            rospy.get_param("~rosbag_finalize_timeout", 10.0)
        )

        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None
        self._current_episode_dir: Path | None = None
        self._current_metadata: dict | None = None

        rospy.Service("~start_episode", StartEpisode, self._on_start)
        rospy.Service("~stop_episode", Trigger, self._on_stop)
        rospy.Service("~discard_episode", Trigger, self._on_discard)

        rospy.loginfo(f"Data collection node ready. Output dir: {self._output_dir}")
        rospy.loginfo("Recording topics:")
        for t in self._topics:
            rospy.loginfo(f"  - {t}")

    @property
    def _is_recording(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def _on_start(self, req: StartEpisode) -> StartEpisodeResponse:
        with self._lock:
            if self._is_recording:
                return StartEpisodeResponse(
                    success=False, message="already recording", bag_path=""
                )

            task = req.task.strip()
            if not task:
                return StartEpisodeResponse(
                    success=False,
                    message="`task` (language instruction) is required",
                    bag_path="",
                )

            episode_id = req.episode_id.strip() or datetime.now().strftime(
                "episode_%Y%m%d_%H%M%S"
            )
            episode_dir = self._output_dir / episode_id
            if episode_dir.exists():
                return StartEpisodeResponse(
                    success=False,
                    message=f"episode dir already exists: {episode_dir}",
                    bag_path="",
                )
            episode_dir.mkdir(parents=True)

            bag_path = episode_dir / "rollout.bag"
            metadata = {
                "episode_id": episode_id,
                "task": task,
                "topics": self._topics,
                "started_at": datetime.now().isoformat(timespec="seconds"),
                "bag_path": str(bag_path),
            }
            self._write_metadata(episode_dir, metadata)

            cmd = ["rosbag", "record", "-O", str(bag_path), *self._topics]
            try:
                # New process group so we can clean-shutdown rosbag with SIGINT.
                self._proc = subprocess.Popen(cmd, preexec_fn=os.setsid)
            except FileNotFoundError:
                shutil.rmtree(episode_dir, ignore_errors=True)
                return StartEpisodeResponse(
                    success=False,
                    message="`rosbag` not found on PATH (is ROS sourced?)",
                    bag_path="",
                )

            self._current_episode_dir = episode_dir
            self._current_metadata = metadata
            rospy.loginfo(f"Started episode '{episode_id}' (task={task!r})")
            return StartEpisodeResponse(
                success=True, message="recording", bag_path=str(bag_path)
            )

    def _on_stop(self, _req) -> TriggerResponse:
        with self._lock:
            if not self._is_recording:
                return TriggerResponse(success=False, message="not recording")

            self._stop_proc()
            assert self._current_episode_dir is not None
            assert self._current_metadata is not None

            self._current_metadata["stopped_at"] = datetime.now().isoformat(
                timespec="seconds"
            )
            self._write_metadata(self._current_episode_dir, self._current_metadata)

            episode_dir = self._current_episode_dir
            self._reset_episode_state()
            rospy.loginfo(f"Stopped episode; saved to {episode_dir}")
            return TriggerResponse(success=True, message=str(episode_dir))

    def _on_discard(self, _req) -> TriggerResponse:
        with self._lock:
            if not self._is_recording:
                return TriggerResponse(success=False, message="not recording")

            self._stop_proc()
            episode_dir = self._current_episode_dir
            self._reset_episode_state()
            if episode_dir is not None:
                shutil.rmtree(episode_dir, ignore_errors=True)
                rospy.loginfo(f"Discarded episode; removed {episode_dir}")
            return TriggerResponse(success=True, message=f"discarded {episode_dir}")

    def _stop_proc(self) -> None:
        if self._proc is None:
            return
        try:
            os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
        except ProcessLookupError:
            self._proc = None
            return
        try:
            self._proc.wait(timeout=self._rosbag_finalize_timeout)
        except subprocess.TimeoutExpired:
            rospy.logwarn(
                f"rosbag did not finalize in {self._rosbag_finalize_timeout}s; "
                "sending SIGTERM."
            )
            self._proc.terminate()
            try:
                self._proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        self._proc = None

    def _reset_episode_state(self) -> None:
        self._current_episode_dir = None
        self._current_metadata = None

    @staticmethod
    def _write_metadata(episode_dir: Path, metadata: dict) -> None:
        with open(episode_dir / "metadata.json", "w") as f:
            json.dump(metadata, f, indent=2)

    def shutdown(self) -> None:
        with self._lock:
            if not self._is_recording:
                return
            rospy.loginfo("Node shutting down while recording; finalizing bag.")
            self._stop_proc()
            if (
                self._current_episode_dir is not None
                and self._current_metadata is not None
            ):
                self._current_metadata["stopped_at"] = datetime.now().isoformat(
                    timespec="seconds"
                )
                self._current_metadata["interrupted"] = True
                self._write_metadata(
                    self._current_episode_dir, self._current_metadata
                )
            self._reset_episode_state()


if __name__ == "__main__":
    rospy.init_node("data_collection_node")
    node = DataCollectionNode()
    rospy.on_shutdown(node.shutdown)
    rospy.spin()
