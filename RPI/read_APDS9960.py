"""
APDS-9960 (color / ambient light / proximity) reader for Raspberry Pi 4B.

`port` is the Linux I2C bus number, i.e. /dev/i2c-<port>.
    port=1  -> default bus (GPIO2 SDA / GPIO3 SCL)
    port=3..6 -> extra buses enabled with dtoverlay (see README notes below)

Requires:  pip install smbus2
"""

import sys
import time

from smbus2 import SMBus


class APDS9960:
    ADDRESS = 0x39

    # Registers
    REG_ENABLE = 0x80
    REG_ATIME = 0x81
    REG_WTIME = 0x83
    REG_PPULSE = 0x8E
    REG_CONTROL = 0x8F
    REG_ID = 0x92
    REG_STATUS = 0x93
    REG_CDATAL = 0x94  # clear, red, green, blue (16 bit LE each)
    REG_PDATA = 0x9C

    # ENABLE bits
    PON = 0x01
    AEN = 0x02
    PEN = 0x04

    # STATUS bits
    AVALID = 0x01
    PVALID = 0x02

    VALID_IDS = (0xAB, 0xA8, 0x9C)  # genuine part and common variants/clones

    def __init__(self, port=1, address=ADDRESS, integration_ms=100,
                 color_gain=1, led_drive=0, prox_gain=2):
        """
        port           : I2C bus number (/dev/i2c-<port>)
        integration_ms : color integration time, 2.78 ms .. 712 ms
        color_gain     : 0=1x, 1=4x, 2=16x, 3=64x
        led_drive      : proximity LED current, 0=100mA, 1=50mA, 2=25mA, 3=12.5mA
        prox_gain      : 0=1x, 1=2x, 2=4x, 3=8x
        """
        self.port = port
        self.address = address
        self.bus = SMBus(port)

        chip_id = self._read(self.REG_ID)
        if chip_id not in self.VALID_IDS:
            self.bus.close()
            raise RuntimeError(
                f"APDS9960 not found on i2c-{port} @ 0x{address:02X} "
                f"(read ID 0x{chip_id:02X})"
            )

        self._integration_ms = integration_ms
        self._write(self.REG_ENABLE, 0x00)  # everything off
        atime = max(0, min(255, 256 - int(round(integration_ms / 2.78))))
        self._write(self.REG_ATIME, atime)
        self._write(self.REG_WTIME, 0xFF)
        self._write(self.REG_PPULSE, 0x87)  # 8 us pulse length, 8 pulses
        self._write(
            self.REG_CONTROL,
            ((led_drive & 3) << 6) | ((prox_gain & 3) << 2) | (color_gain & 3),
        )

        self._write(self.REG_ENABLE, self.PON)
        time.sleep(0.01)
        self._write(self.REG_ENABLE, self.PON | self.AEN | self.PEN)
        time.sleep(integration_ms / 1000.0 + 0.01)  # let first sample finish

    # ---- low level -------------------------------------------------------
    def _read(self, reg):
        return self.bus.read_byte_data(self.address, reg)

    def _write(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value)

    def _wait_valid(self, mask, timeout=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self._read(self.REG_STATUS) & mask:
                return
            time.sleep(0.005)
        raise TimeoutError("APDS9960: data not valid before timeout")

    # ---- public API ------------------------------------------------------
    def read_color(self):
        """Returns dict with raw 16-bit clear, red, green, blue values."""
        self._wait_valid(self.AVALID)
        d = self.bus.read_i2c_block_data(self.address, self.REG_CDATAL, 8)
        return {
            "a": d[0] | (d[1] << 8),
            "r": d[2] | (d[3] << 8),
            "g": d[4] | (d[5] << 8),
            "b": d[6] | (d[7] << 8),
        }

    def read_proximity(self):
        """Returns 0..255 (higher = closer)."""
        self._wait_valid(self.PVALID)
        return self._read(self.REG_PDATA)

    def read_all(self):
        data = self.read_color()
        data["d"] = self.read_proximity()
        return data

    def close(self):
        try:
            self._write(self.REG_ENABLE, 0x00)
        finally:
            self.bus.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    with APDS9960(port) as sensor:
        while True:
            print(sensor.read_all())
            time.sleep(0.2)
