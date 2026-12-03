"""Serial encoder driver — placeholder until datasheet is available."""

from __future__ import annotations

from typing import Dict, List, Optional

from encoder_interface.drivers import EncoderDriver


class SerialDriver(EncoderDriver):
    def __init__(self, num_wheels: int = 2, params: str = '') -> None:
        self._n = max(1, int(num_wheels))
        self._params: Dict[str, str] = self._parse_params(params)
        self._serial = None

    @staticmethod
    def _parse_params(params: str) -> Dict[str, str]:
        out: Dict[str, str] = {}
        for part in params.split(','):
            part = part.strip()
            if not part or '=' not in part:
                continue
            k, v = part.split('=', 1)
            out[k.strip()] = v.strip()
        return out

    def open(self) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                'pyserial is required for driver_type:=serial. '
                'Install with: sudo apt install python3-serial') from exc
        port = self._params.get('port', '/dev/ttyUSB0')
        baud = int(self._params.get('baud', '115200'))
        self._serial = serial.Serial(port=port, baudrate=baud, timeout=0.05)

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None

    def read_ticks(self) -> Optional[List[float]]:
        raise NotImplementedError(
            'Serial protocol not yet implemented. '
            'Provide the encoder datasheet and implement read_ticks().')
