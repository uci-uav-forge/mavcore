import threading

from ..mav_protocol import MAVProtocol
from ..mavtypes.param_types import Param
from ..messages import ParamRequestRead, ParamValue

PARAM_REQUEST_TIMEOUT = 5.0  # seconds to wait in between messages before giving up


class ParamReadProtocol(MAVProtocol):
    def __init__(
        self,
        param_name: str,
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__()
        self.target_system = target_system
        self.target_component = target_component
        self.param_name = param_name
        self.finished = False
        self.param: Param | None = None
        self._received = threading.Event()
        self._thread = None

        self.request = ParamRequestRead(param_name, target_system, target_component)

    def run(self, sender, receiver):
        self.finished = False
        self.param = None
        self._received.clear()
        self._thread = threading.Thread(
            target=self._receive_params, args=(sender, receiver), daemon=True
        )
        self._thread.start()

    def _receive_params(self, sender, receiver):
        listener = ParamValue(
            self._param_value_callback, self.target_system, self.target_component
        )
        receiver.add_listener(listener)
        try:
            if not sender.connection.portdead:
                sender.send_msg(self.request)
                self._received.wait(PARAM_REQUEST_TIMEOUT)
        finally:
            receiver.remove_listener(listener)
            listener.end = True
            self.finished = True

    def stop(self):
        self._received.set()
        self._thread.join()

    def _param_value_callback(self, msg: ParamValue):
        if (
            msg.matched_source
            and msg.param_name == self.param_name
            and self.param is None
        ):
            self.param = Param(
                msg.param_name, msg.param_value, msg.param_type, msg.param_index
            )
            self._received.set()
