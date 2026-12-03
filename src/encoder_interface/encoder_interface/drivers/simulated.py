"""Simulated encoder driver for testing without hardware."""

from __future__ import annotations

import time
from typing import List, Optional

from encoder_interface.drivers import EncoderDriver


class SimulatedDriver(EncoderDriver):
    def __init__(self, num_wheels: int = 2, params: str = '') -> None:
        self._n = max(1, int(num_wheels))
        self._t0 = time.monotonic()

    def open(self) -> None:
        self._t0 = time.monotonic()

    def close(self) -> None:
        pass

    def read_ticks(self) -> Optional[List[float]]:
        t = time.monotonic() - self._t0
        base = 1000.0 * t
        return [base, base * 1.02][: self._n]
