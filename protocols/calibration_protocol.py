from threading import Event, Thread

from pymavlink.dialects.v20 import all as dialect

from ..mav_protocol import MAVProtocol
from ..messages import AccelCal, BaroCal, CompassCal, LevelCal, MAVResult
from ..messages.command_ack_msg import CommandAck


class _CalibrationAck(CommandAck):
    """Ignore acknowledgments from other vehicles and components."""

    def __init__(self, system: int, component: int):
        super().__init__()
        self.system = system
        self.component = component

    def decode(self, msg):
        if msg.get_srcSystem() == self.system and self.component in (
            0,
            msg.get_srcComponent(),
        ):
            super().decode(msg)
        else:
            self.command_id = -1


class _CalibrationProtocol(MAVProtocol):
    command_id = dialect.MAV_CMD_PREFLIGHT_CALIBRATION
    message_type: type

    def __init__(
        self,
        target_system: int = 1,
        target_component: int = 1,
        timeout_s: float = 10.0,
    ):
        super().__init__()
        self.finished = False
        self.request = self.message_type(target_system, target_component)
        self.timeout_s = timeout_s
        self._result = MAVResult.UNKNOWN

    def get_result(self) -> MAVResult:
        """Return the terminal command result, or UNKNOWN on timeout."""
        return self._result

    def run(self, sender, receiver):
        self.finished = False
        self._result = MAVResult.UNKNOWN
        Thread(target=self._run, args=(sender, receiver), daemon=True).start()

    def _run(self, sender, receiver):
        done = Event()

        def on_ack(ack):
            if ack.command_id != self.command_id or ack.result == MAVResult.IN_PROGRESS:
                return
            self._result = ack.result
            done.set()

        ack = _CalibrationAck(self.request.target_system, self.request.target_component)
        ack.callback_func = on_ack
        receiver.add_listener(ack)
        try:
            if sender.connection.portdead:
                return
            sender.send_msg(self.request)
            done.wait(self.timeout_s)
        finally:
            receiver.remove_listener(ack)
            ack.end = True
            self.finished = True


class AccelCalProtocol(_CalibrationProtocol):
    message_type = AccelCal


class BaroCalProtocol(_CalibrationProtocol):
    message_type = BaroCal


class CompassCalFixedYawProtocol(_CalibrationProtocol):
    """Fixed-yaw calibration using CompassCal's assumed heading of zero degrees."""

    message_type = CompassCal
    command_id = dialect.MAV_CMD_FIXED_MAG_CAL_YAW


class LevelCalProtocol(_CalibrationProtocol):
    message_type = LevelCal
