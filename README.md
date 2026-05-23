# pycontroller_template

A ROS Noetic package that rolls out a **DROID-style vision-language-action (VLA) policy** on a Franka Panda. The policy is queried over HTTP; each call returns an 8-step action chunk that a trajectory tracker plays through the `cartesian_impedance_example_controller`.

The code is structured so the policy client and integration math are pure-Python (testable without ROS); the ROS plumbing is confined to the `nodes/` directory.

---

## Architecture

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                          Camera + EE-pose observations                       │
│           (external_image, wrist_image, ee_pose, joint_states)               │
└──────────────────────────────────────────────────────────────────────────────┘
                                       │
                                       ▼
                       ┌─────────────────────────────────┐
                       │      controller_node            │
                       │  • call RlController (HTTP)     │
                       │  • compose EE-frame chunk into  │
                       │    base-frame waypoints         │
                       │  • cap step size + workspace box│
                       │  • publish ActionChunk          │
                       │  • wait for /chunk_done         │
                       └─────────────────────────────────┘
                                       │
                          /cmd_trajectory (ActionChunk)
                                       │
                                       ▼
                       ┌─────────────────────────────────┐
                       │   trajectory_tracker_node       │
                       │  • slerp/lerp densify between   │
                       │    chunk waypoints              │
                       │  • carry gripper per sample     │
                       │  • closed-loop progress check   │
                       │  • emit /chunk_done when empty  │
                       │  • latch /last_cmd_pose         │
                       └─────────────────────────────────┘
                                       │
            /cartesian_impedance_example_controller/equilibrium_pose
                           + /gripper/joint_commands
```

### Action convention (DROID)

Each chunk element is a **7-D vector** `[dx, dy, dz, drx, dry, drz, gripper]`:

| Component | Frame | Description |
|---|---|---|
| `dx, dy, dz` | **current EE frame** | Translation delta (m). Rotated to base frame by `R_current @ dp` at integration time. |
| `drx, dry, drz` | **current EE frame** | SO(3) rotation vector (axis × angle, radians). Right-multiplies the current orientation: `R_new = R_current @ Exp(drotvec)`. |
| `gripper` | scalar | `0 = open`, `1 = close`. |

The proprioceptive EE pose (`ee_pose` observation) stays in the robot base frame.

The accumulation math lives in [`compose_chunk`](src/pycontroller_template/controls/chunk_compose.py) and is unit-tested in [`tests/test_chunk_compose.py`](tests/test_chunk_compose.py).

### Custom message

`msg/ActionChunk.msg`:

```
Header header
geometry_msgs/Pose[] poses   # absolute base-frame waypoints
float64[] gripper            # same length as poses
```

---

## Installation

### Prerequisites

- Ubuntu 20.04 with [ROS Noetic](http://wiki.ros.org/ROS/Installation) (Desktop-Full).
- `python3-catkin-tools`.
- For real-robot use: `franka_control`, `realsense2_camera`, `robotiq_2f_hw_usb`, and `panda_moveit_config` available in your workspace or apt index.

### Build

```bash
# Set up a catkin workspace if you don't already have one.
sudo apt-get install python3-catkin-tools
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws
catkin init
catkin config --extend /opt/ros/noetic
catkin config --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
catkin config --merge-devel

# Clone and build.
cd ~/catkin_ws/src
git clone <repo-url> pycontroller_template
cd pycontroller_template
pip install -r requirements.txt
cd ~/catkin_ws
catkin build pycontroller_template

# Source the workspace.
source ~/catkin_ws/devel/setup.bash
```

`catkin build` also generates the Python stub for `ActionChunk.msg` and installs the inner `pycontroller_template` Python package via `catkin_python_setup()`.

---

## Quick start (simulation)

The sim bringup launches `dummy_publisher.py` (zero images, zero joints, identity EE pose) plus the controller node — useful for wiring checks without hardware.

```bash
roslaunch pycontroller_template bringup_sim.launch
```

You still need:

1. **A policy server.** The controller POSTs each image as a multipart `files` field plus an instruction string to `internal_controller.endpoint_url`. The default points at `http://localhost:8000/api/process` — adjust [`config/controller_params.yaml`](config/controller_params.yaml) to match your server.
2. **The trajectory tracker.** Either include it via the real-robot bringup, or:
   ```bash
   roslaunch pycontroller_template trajectory_interpolator.launch
   ```

Start the controller loop:

```bash
rosservice call /start_controller "data: true"
```

Inspect what's happening:

```bash
rostopic echo /cmd_trajectory          # ActionChunk per inference call
rostopic echo /cartesian_impedance_example_controller/equilibrium_pose
rostopic echo /gripper/joint_commands
rostopic echo /chunk_done              # std_msgs/Empty when the tracker drains
rostopic echo /last_cmd_pose           # latched final waypoint of the active chunk
```

`rqt_graph` and `rosrun plotjuggler plotjuggler` are useful for visual inspection.

---

## Running on the real robot

```bash
# Terminal 1 — robot drivers, controller, RViz, RealSense, trajectory tracker.
roslaunch pycontroller_template bringup_real.launch

# Reset to the configured home pose (defined under `reset_pose` in the YAML).
rosservice call /reset_controller "{}"

# Begin rollout.
rosservice call /start_controller "data: true"

# Stop the rollout (the tracker holds the last commanded pose).
rosservice call /start_controller "data: false"
```

If the arm freezes on a recoverable Franka error:

```bash
rostopic pub -1 /franka_control/error_recovery/goal franka_msgs/ErrorRecoveryActionGoal "{}"
```

> The default `bringup_real.launch` ships with a single external RealSense. To use a wrist camera, add a second `<include file="$(find realsense2_camera)/launch/rs_camera.launch">` with `camera:=wrist_camera` so it publishes on `/wrist_camera/color/image_raw` (the topic the YAML expects).

---

## Configuration

Everything is rosparam-driven. The two config files cover all knobs:

### [`config/controller_params.yaml`](config/controller_params.yaml)

| Section | Key | Purpose |
|---|---|---|
| `internal_controller` | `endpoint_url` | VLA inference server URL. |
| | `instruction` | Text instruction sent with every request. |
| | `data_key` | Dataset key forwarded to the server (e.g. `fractal20220817_data`). |
| | `chunk_size` | Number of actions expected back per call (default 8). |
| | `image_keys` | Names of observation entries uploaded as multipart files. |
| | `request_timeout` | HTTP timeout in seconds. |
| top-level | `frequency` | Controller tick rate (Hz). Inference is gated by `/chunk_done`, so this only bounds replan latency. |
| | `max_translation_step` | Per-step translation magnitude cap (m) applied before integration. |
| | `anchor_max_age` | If `/last_cmd_pose` is older than this (s), the controller falls back to the measured EE pose as the integration anchor. |
| | `workspace_box` | Min/max XYZ used to clip every chunk waypoint position. |
| | `reset_pose` | Single absolute pose sent on `/reset_controller`. |
| | `observations` | List of `{name, topic, type, interpolation_type}` entries. The framework auto-wires subscribers; the policy reads them by name. |

### [`config/trajectory_tracker.yaml`](config/trajectory_tracker.yaml)

| Key | Purpose |
|---|---|
| `traj_input_topic` | ActionChunk source (controller publishes here). |
| `reset_input_topic` | Single-target PoseStamped used by `/reset_controller`. |
| `pose_output_topic` | Densified pose stream to the impedance controller. |
| `gripper_output_topic` | Gripper command stream, synced to each emitted pose. |
| `last_cmd_pose_topic` | Latched PoseStamped of the most recent chunk's final waypoint — used by the controller as the next-chunk anchor. |
| `chunk_done_topic` | `std_msgs/Empty` emitted when the densified buffer drains. |
| `distance_resolution`, `angle_resolution` | Densification granularity (m / rad) per chunk segment. |
| `tracking_mode` | `CLOSED_LOOP` (advance only when close enough) or `OPEN_LOOP` (advance on every tick). |
| `tracking_distance_threshold`, `tracking_angle_threshold` | Closed-loop progress thresholds. |
| `frequency` | Tracker tick rate (Hz). |

---

## Data collection

For finetuning the VLA (or training a new one) on your own teleoperation data, this package ships a two-step pipeline:

1. **`data_collection_node`** records each rollout to a rosbag plus a `metadata.json` sidecar holding the language instruction.
2. **`scripts/bag_to_lerobot.py`** converts a bag into a [LeRobot](https://github.com/huggingface/lerobot) dataset episode (resampled, with EE-frame action deltas computed using the same convention as inference).

The split keeps the on-robot node lightweight: the heavy LeRobot/PyTorch stack only needs to be installed on the conversion machine.

### Recording

Launch the recorder alongside whatever teleop stack you use:

```bash
roslaunch pycontroller_template data_collection.launch
```

By default it writes to `/tmp/pycontroller_episodes/episode_<timestamp>/`. Override via [`config/data_collection.yaml`](config/data_collection.yaml).

Start a new episode with the language instruction:

```bash
rosservice call /data_collection_node/start_episode \
    "task: 'pick up the pan'
episode_id: ''"
# → success: True, message: "recording", bag_path: "/tmp/.../rollout.bag"
```

Stop and save:

```bash
rosservice call /data_collection_node/stop_episode "{}"
```

Throw away a bad take:

```bash
rosservice call /data_collection_node/discard_episode "{}"
```

The set of topics captured into the bag is configurable in `data_collection.yaml`. The defaults cover both cameras, joint states, the gripper command, and `/tf` + `/tf_static` — the EE pose is recovered offline by the converter via a TF lookup, so the recording does not depend on a specific Cartesian controller being active.

### Conversion to LeRobot

Install the conversion-only deps on your training/conversion machine (these are intentionally **not** in the main `requirements.txt`):

```bash
pip install lerobot opencv-python
```

Then convert one bag at a time:

```bash
python scripts/bag_to_lerobot.py \
    --bag /tmp/pycontroller_episodes/episode_<id>/rollout.bag \
    --output /tmp/lerobot_datasets \
    --repo_id local/pycontroller_pickplace \
    --fps 15 \
    --base_frame panda_link0 \
    --ee_frame panda_link8
```

If `--task` is omitted, the instruction is read from `metadata.json` next to the bag. Running with the same `--repo_id` and `--output` appends new episodes to the existing dataset.

The EE pose is recovered by replaying `/tf` + `/tf_static` from the bag into a `tf2_ros.BufferCore` and looking up `--base_frame → --ee_frame` at each resampled timestamp. Frames where the lookup fails (e.g. early in the bag before all transforms have been published) are trimmed automatically — the longest contiguous valid range is kept.

### Data conventions in the resulting dataset

| Feature | Shape | Description |
|---|---|---|
| `observation.images.external_image` | `(H, W, 3)` RGB | External camera. |
| `observation.images.wrist_image` | `(H, W, 3)` RGB | Wrist-mounted camera. |
| `observation.state` | `(7,)` float32 | Joint positions, in `/joint_states` order. |
| `action` | `(7,)` float32 | `[dx, dy, dz, drx, dry, drz, gripper]` — translation + SO(3) rotation-vector delta in the **current EE frame** (DROID convention), plus gripper in `{0=open, 1=close}` policy convention. |

The EE-frame action label is computed by [`decompose_to_eef_deltas`](src/pycontroller_template/controls/chunk_compose.py) — the exact inverse of the integration math run at rollout time, so a policy trained on this data can be rolled out through `controller_node` without any frame fix-ups.

> **Note on the EE frame:** the EE pose is taken from a TF lookup of `panda_link8` (overridable via `--ee_frame`). This matches the training contract used elsewhere in the project. The Cartesian controller's `measured_pose` topic is *not* used because it reports on TCP / `panda_hand` rather than the link the policy expects — proprio and action labels must live in the same frame as the rest of the training data.

---

## Tests

The action-integration math has no ROS dependency and is covered by pytest:

```bash
PYTHONPATH=src python3 -m pytest tests/ -v
```

Tests cover identity, pure translation under identity and rotated anchors, pure rotation, body-frame rotation composition, and combined rotation-then-translation cases.

---

## Layout

```
pycontroller_template/
├── CMakeLists.txt            # catkin build + ActionChunk.msg generation
├── package.xml
├── setup.py                  # exposes src/pycontroller_template as a pip package
├── requirements.txt          # numpy, pillow, requests, scipy
├── config/                   # YAML rosparams for the two nodes
├── launch/                   # roslaunch files (sim + real bringup, standalone)
├── msg/
│   └── ActionChunk.msg
├── srv/
│   └── StartEpisode.srv
├── nodes/                    # ROS-aware entrypoints
│   ├── controller_node.py
│   ├── trajectory_tracker_node.py
│   ├── data_collection_node.py
│   └── dummy_publisher.py
├── scripts/
│   └── bag_to_lerobot.py     # offline rosbag → LeRobot dataset converter
├── src/pycontroller_template/   # pure-Python package
│   ├── controls/
│   │   ├── rl_controller.py     # HTTP VLA client
│   │   └── chunk_compose.py     # EE-frame ↔ base-frame integration
│   └── utils/                   # latest-data interpolator, timer, throttle
└── tests/
    └── test_chunk_compose.py
```

The split is deliberate: anything in `src/pycontroller_template/` must import cleanly without `rospy`, so it can be unit tested and reused outside ROS.

---

## Extending

- **Different action shapes.** Swap or subclass `RlController` in `src/pycontroller_template/controls/rl_controller.py`. Keep `advance()` returning `{"actions": np.ndarray of shape (chunk_size, 7)}` and the integration math stays unchanged.
- **Different action convention** (e.g. base-frame deltas, Euler rotations). Update `chunk_compose.compose_chunk` (or replace it) and the unit tests; the rest of the pipeline is convention-agnostic past that boundary.
- **Receding-horizon replanning** (K < chunk_size). The wire format already carries enough info; have the tracker publish a `consumed_count` and let `controller_node` replan once `consumed_count >= replan_every_k` instead of only on `/chunk_done`.
- **Additional cameras.** Add another `observations` entry of type `Image`, extend `internal_controller.image_keys` to include it, and your server starts receiving the extra multipart field.

---

## Contributing

Install [pre-commit](https://pre-commit.com/) hooks before committing:

```bash
pip install pre-commit
pre-commit install
```
