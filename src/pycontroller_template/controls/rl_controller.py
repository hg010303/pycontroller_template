from __future__ import annotations

import io
import logging
from typing import Iterable

import numpy as np
import requests
from PIL import Image


_LOG = logging.getLogger(__name__)


class RlController:
    """Remote vision-language-action controller (DROID-style action chunking).

    Each call POSTs one or more camera images plus a text instruction to a remote
    inference endpoint and returns a chunk of 7D actions
    ``[dp(3), drotvec(3), gripper]``. Translation and rotation deltas are in the
    *current end-effector frame*; the integration to base-frame waypoints lives
    in :func:`pycontroller_template.controls.chunk_compose.compose_chunk`.
    """

    def __init__(
        self,
        endpoint_url: str,
        instruction: str = "Pick up the pan",
        data_key: str = "fractal20220817_data",
        image_keys: Iterable[str] = ("external_image", "wrist_image"),
        chunk_size: int = 8,
        request_timeout: float = 5.0,
        device: str = "cpu",
    ) -> None:
        self._url = endpoint_url
        self._instruction = instruction
        self._data_key = data_key
        self._image_keys = tuple(image_keys)
        self._chunk_size = chunk_size
        self._request_timeout = request_timeout
        self.device = device

    def __call__(self, state: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        return self.advance(state)

    @staticmethod
    def _encode_image(image: np.ndarray) -> io.BytesIO:
        if image.dtype != np.uint8:
            image = np.clip(image * 255.0, 0, 255).astype(np.uint8)
        buf = io.BytesIO()
        Image.fromarray(image).save(buf, format="JPEG")
        buf.seek(0)
        return buf

    def _query_remote(self, state: dict[str, np.ndarray]) -> np.ndarray:
        files = {key: self._encode_image(state[key]) for key in self._image_keys}
        response = requests.post(
            self._url,
            files=files,
            data={"instruction": self._instruction, "data_key": self._data_key},
            timeout=self._request_timeout,
        )
        response.raise_for_status()
        raw = np.asarray(response.json().get("action", []), dtype=float)
        return raw.reshape(-1, 7)

    def advance(self, state: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
        """Run inference and return the next action chunk.

        Returns:
            ``{"actions": np.ndarray}`` of shape ``(chunk_size, 7)``. Columns are
            ``[dx, dy, dz, drx, dry, drz, gripper]``; translation and rotation
            are EE-frame deltas (rotation as a rotation vector in radians), and
            gripper is 0 (open) or 1 (close).
        """
        actions = self._query_remote(state)
        if actions.shape[0] != self._chunk_size:
            _LOG.warning(
                "Got %d actions from the policy, expected %d.",
                actions.shape[0],
                self._chunk_size,
            )
        return {"actions": actions}
