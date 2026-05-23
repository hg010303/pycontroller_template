from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R


def compose_chunk(
    anchor_pos: np.ndarray,
    anchor_quat_xyzw: np.ndarray,
    deltas: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Integrate a sequence of EE-frame deltas into absolute base-frame waypoints.

    DROID-style action convention: each delta is ``[dp(3), drotvec(3)]`` expressed
    in the *current* end-effector frame. The translation delta is rotated by the
    current EE orientation to land in the base frame; the rotation delta is an
    SO(3) rotation vector that right-multiplies the current orientation
    (``new_R_base = R_current @ Exp(drotvec_eef)``).

    Args:
        anchor_pos: ``(3,)`` starting position in the base frame.
        anchor_quat_xyzw: ``(4,)`` starting orientation as a quaternion (x, y, z, w).
        deltas: ``(N, 6)`` array of EE-frame deltas (translation followed by rotation vector).

    Returns:
        ``positions``: ``(N, 3)`` base-frame waypoint positions.
        ``quats_xyzw``: ``(N, 4)`` base-frame waypoint quaternions (x, y, z, w).
    """
    deltas = np.asarray(deltas, dtype=float).reshape(-1, 6)
    n = deltas.shape[0]
    positions = np.zeros((n, 3))
    quats = np.zeros((n, 4))

    cur_pos = np.asarray(anchor_pos, dtype=float).copy()
    cur_rot = R.from_quat(anchor_quat_xyzw)

    for i, delta in enumerate(deltas):
        cur_pos = cur_pos + cur_rot.apply(delta[:3])
        cur_rot = cur_rot * R.from_rotvec(delta[3:6])
        positions[i] = cur_pos
        quats[i] = cur_rot.as_quat()

    return positions, quats


def decompose_to_eef_deltas(
    positions: np.ndarray,
    quats_xyzw: np.ndarray,
) -> np.ndarray:
    """Inverse of :func:`compose_chunk`.

    Given ``N`` consecutive absolute base-frame waypoints, return the
    ``(N-1, 6)`` array of EE-frame ``[dp, drotvec]`` deltas such that
    integrating them from waypoint 0 via :func:`compose_chunk` reproduces
    waypoints 1..N-1.

    Used by the data conversion pipeline to label rosbag-recorded
    teleop trajectories with the DROID-style action that produced them.
    """
    positions = np.asarray(positions, dtype=float)
    quats_xyzw = np.asarray(quats_xyzw, dtype=float)
    n = positions.shape[0]
    deltas = np.zeros((n - 1, 6))
    rotations = R.from_quat(quats_xyzw)
    for i in range(n - 1):
        deltas[i, :3] = rotations[i].inv().apply(positions[i + 1] - positions[i])
        d_rot = rotations[i].inv() * rotations[i + 1]
        deltas[i, 3:6] = d_rot.as_rotvec()
    return deltas
