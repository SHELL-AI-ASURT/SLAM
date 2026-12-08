"""Pluggable encoder drivers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Optional


class EncoderDriver(ABC):
    @abstractmethod
    def open(self) -> None:
        ...

    @abstractmethod
    def close(self) -> None:
        ...

    @abstractmethod
    def read_ticks(self) -> Optional[List[float]]:
        ...


def create_driver(driver_type: str, params: str, num_wheels: int) -> EncoderDriver:
    if driver_type == 'simulated':
        from encoder_interface.drivers.simulated import SimulatedDriver
        return SimulatedDriver(num_wheels=num_wheels, params=params)
    if driver_type == 'serial':
        from encoder_interface.drivers.serial_driver import SerialDriver
        return SerialDriver(num_wheels=num_wheels, params=params)
    raise ValueError(
        f"unknown driver_type '{driver_type}'. Known: 'simulated', 'serial'.")
