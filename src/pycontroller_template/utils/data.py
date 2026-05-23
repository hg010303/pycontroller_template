from __future__ import annotations

from abc import ABC, abstractmethod
from typing import NamedTuple

import numpy as np


class Measurement(NamedTuple):
    """Simple Measurement class that stores the timestamp and the value of a measurement."""

    ts: float
    value: np.ndarray


class MeasurementInterpolator(ABC):
    """Abstract base class for a measurement interpolations."""

    @abstractmethod
    def process(self, measurement: Measurement) -> None:
        """Processes a measurement and stores it internally."""
        pass

    def process_raw(self, ts: float, value: np.ndarray) -> None:
        """Processes a measurement and stores it internally."""
        self.process(Measurement(ts, value))

    @abstractmethod
    def get_value(self, ts: float) -> np.ndarray:
        """Returns the interpolated value at the given timestamp."""
        pass

    @abstractmethod
    def __len__(self) -> int:
        """Returns the number of measurements that are stored."""
        pass


class LatestDataInterpolator(MeasurementInterpolator):
    """Simple measurement interpolator that always returns the latest measurement."""

    def __init__(self) -> None:
        super().__init__()
        self._latest_measurement: Measurement | None = None

    def process(self, measurement: Measurement) -> None:
        self._latest_measurement = measurement

    def get_value(self, ts: float) -> np.ndarray:
        if self._latest_measurement is None:
            raise ValueError("No measurement has been processed yet.")
        return self._latest_measurement.value

    def __len__(self) -> int:
        return 0 if self._latest_measurement is None else 1
