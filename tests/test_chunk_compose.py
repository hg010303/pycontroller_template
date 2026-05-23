from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

from pycontroller_template.controls.chunk_compose import (
    compose_chunk,
    decompose_to_eef_deltas,
)


IDENTITY_Q = np.array([0.0, 0.0, 0.0, 1.0])


def test_identity_deltas_keep_anchor_pose():
    positions, quats = compose_chunk(np.zeros(3), IDENTITY_Q, np.zeros((4, 6)))
    np.testing.assert_allclose(positions, 0.0)
    np.testing.assert_allclose(quats, np.tile(IDENTITY_Q, (4, 1)))


def test_pure_translation_with_identity_orientation_accumulates_along_axis():
    deltas = np.zeros((3, 6))
    deltas[:, 0] = 0.1  # 0.1 m per step along EE-x (== base-x when R = I)
    positions, _ = compose_chunk(np.zeros(3), IDENTITY_Q, deltas)
    np.testing.assert_allclose(positions[:, 0], [0.1, 0.2, 0.3])
    np.testing.assert_allclose(positions[:, 1:], 0.0)


def test_pure_translation_with_rotated_anchor_rotates_into_base_frame():
    # Anchor rotated +90 deg about Z: EE-x axis maps to base-y axis.
    anchor_quat = R.from_euler("z", 90, degrees=True).as_quat()
    deltas = np.array([[0.1, 0.0, 0.0, 0.0, 0.0, 0.0]])
    positions, _ = compose_chunk(np.zeros(3), anchor_quat, deltas)
    np.testing.assert_allclose(positions[0], [0.0, 0.1, 0.0], atol=1e-9)


def test_pure_rotation_lands_at_correct_orientation():
    deltas = np.zeros((1, 6))
    deltas[0, 5] = np.pi / 2  # 90 deg about EE-z
    _, quats = compose_chunk(np.zeros(3), IDENTITY_Q, deltas)
    expected = R.from_euler("z", 90, degrees=True).as_quat()
    np.testing.assert_allclose(
        R.from_quat(quats[0]).as_matrix(),
        R.from_quat(expected).as_matrix(),
        atol=1e-9,
    )


def test_rotation_composes_right_to_left_in_body_frame():
    # Two consecutive 45 deg yaw rotations should land at 90 deg yaw.
    deltas = np.zeros((2, 6))
    deltas[:, 5] = np.pi / 4
    _, quats = compose_chunk(np.zeros(3), IDENTITY_Q, deltas)
    expected = R.from_euler("z", 90, degrees=True).as_quat()
    np.testing.assert_allclose(
        R.from_quat(quats[1]).as_matrix(),
        R.from_quat(expected).as_matrix(),
        atol=1e-9,
    )


def test_decompose_recovers_original_deltas():
    rng = np.random.default_rng(42)
    n = 8
    anchor_pos = rng.normal(size=3)
    anchor_quat = R.random(random_state=rng).as_quat()

    deltas = np.zeros((n, 6))
    deltas[:, :3] = rng.normal(scale=0.05, size=(n, 3))
    deltas[:, 3:] = rng.normal(scale=0.2, size=(n, 3))

    positions, quats = compose_chunk(anchor_pos, anchor_quat, deltas)
    all_pos = np.concatenate([anchor_pos[None, :], positions])
    all_quat = np.concatenate([anchor_quat[None, :], quats])

    recovered = decompose_to_eef_deltas(all_pos, all_quat)
    np.testing.assert_allclose(recovered, deltas, atol=1e-9)


def test_combined_translation_after_rotation():
    # Step 1: rotate +90 deg yaw (no translation).
    # Step 2: translate +0.1 along EE-x — should land along base-y because the
    # frame has rotated.
    deltas = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 2],
            [0.1, 0.0, 0.0, 0.0, 0.0, 0.0],
        ]
    )
    positions, _ = compose_chunk(np.zeros(3), IDENTITY_Q, deltas)
    np.testing.assert_allclose(positions[0], [0.0, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(positions[1], [0.0, 0.1, 0.0], atol=1e-9)
