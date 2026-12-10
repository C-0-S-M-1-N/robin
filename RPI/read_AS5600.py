"""
AS5600 (12-bit magnetic rotary encoder) reader for Raspberry Pi 4B.

`port` is the Linux I2C bus number, i.e. /dev/i2c-<port>.
The AS5600 is fixed at address 0x36, so there can only be one per bus.

Requires:  pip install smbus2
"""

import sys
import time

from smbus2 import SMBus


class AS5600:
    ADDRESS = 0x36

    # Registers
    REG_STATUS = 0x0B
    REG_RAW_ANGLE = 0x0C  # 12 bit, unscaled
    REG_ANGLE = 0x0E      # 12 bit, after ZPOS/MPOS scaling
    REG_AGC = 0x1A
    REG_MAGNITUDE = 0x1B

    # STATUS bits
    MH = 0x08  # magnet too strong
    ML = 0x10  # magnet too weak
    MD = 0x20  # magnet detected

    STEPS = 4096

    def __init__(self, port=1, address=ADDRESS):
        """port: I2C bus number (/dev/i2c-<port>)"""
        self.port = port
        self.address = address
        self.bus = SMBus(port)

        try:
            self.bus.read_byte_data(self.address, self.REG_STATUS)
        except OSError as e:
            self.bus.close()
            raise RuntimeError(
                f"AS5600 not found on i2c-{port} @ 0x{address:02X}"
            ) from e

        # multi-turn tracking state
        self._last_raw = self.raw_angle()
        self._turns = 0

    # ---- low level -------------------------------------------------------
    def _read12(self, reg):
        hi, lo = self.bus.read_i2c_block_data(self.address, reg, 2)
        return ((hi & 0x0F) << 8) | lo

    # ---- public API ------------------------------------------------------
    def raw_angle(self):
        """Unscaled angle, 0..4095."""
        return self._read12(self.REG_RAW_ANGLE)

    def angle(self):
        """Scaled angle (honours ZPOS/MPOS), 0..4095."""
        return self._read12(self.REG_ANGLE)

    def degrees(self):
        """Angle in degrees, 0..360."""
        return self.angle() * 360.0 / self.STEPS

    def status(self):
        s = self.bus.read_byte_data(self.address, self.REG_STATUS)
        return {
            "magnet_detected": bool(s & self.MD),
            "magnet_too_weak": bool(s & self.ML),
            "magnet_too_strong": bool(s & self.MH),
        }

    def agc(self):
        return self.bus.read_byte_data(self.address, self.REG_AGC)

    def magnitude(self):
        return self._read12(self.REG_MAGNITUDE)

    def update(self):
        """
        Multi-turn tracking. Call this regularly (must be polled faster than
        half a revolution per call). Returns total rotation in degrees,
        including full turns (can be negative).
        """
        raw = self.raw_angle()
        delta = raw - self._last_raw
        if delta > self.STEPS // 2:
            self._turns -= 1
        elif delta < -self.STEPS // 2:
            self._turns += 1
        self._last_raw = raw
        return (self._turns * self.STEPS + raw) * 360.0 / self.STEPS

    def reset_turns(self):
        self._turns = 0
        self._last_raw = self.raw_angle()

    def close(self):
        self.bus.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    with AS5600(port) as enc:
        while True:
            total = enc.update()
            print(f"angle={enc.degrees():7.2f}°  total={total:9.2f}°  {enc.status()}")
            time.sleep(0.05)
