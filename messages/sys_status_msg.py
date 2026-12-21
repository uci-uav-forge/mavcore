from enum import Enum
from typing import Literal

from ..mav_message import MAVMessage


class SysStatus(MAVMessage):
    """
    SYS_STATUS message.
    Provides sensor presence, enabled state, and health bitmasks.
    Health: Value of 0: error. Value of 1: healthy.
    """

    def __init__(self, cb=lambda msg: None):
        super().__init__("SYS_STATUS", callback_func=cb)

        self.present = 0
        self.enabled = 0
        self.health = 0
        self.voltage_battery = 65535
        self.current_battery = -1
        self.battery_remaining = -1

    def decode(self, msg):
        self.present = msg.onboard_control_sensors_present
        self.enabled = msg.onboard_control_sensors_enabled
        self.health = msg.onboard_control_sensors_health
        self.voltage_battery = getattr(msg, "voltage_battery", 65535)
        self.current_battery = getattr(msg, "current_battery", -1)
        self.battery_remaining = getattr(msg, "battery_remaining", -1)

    def _decode_health(self, value: bool) -> Literal["HEALTHY", "UNHEALTHY", "UNKNOWN"]:
        if self.timestamp == 0.0:
            return "UNKNOWN"
        elif value:
            return "HEALTHY"
        else:
            return "UNHEALTHY"

    @property
    def accel_health(self):
        return self._decode_health(bool((self.health & 2**1) >> 1))

    @property
    def baro_health(self):
        return self._decode_health(bool((self.health & 2**3) >> 3))

    @property
    def compass_health(self):
        return self._decode_health(bool((self.health & 2**2) >> 2))

    @property
    def level_health(self):
        return self._decode_health(bool((self.health & 2**11) >> 11))

    @property
    def estop(self):
        return bool((self.health & 2**15) >> 15)
