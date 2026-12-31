import threading
import time
from math import isclose

from ..mav_protocol import MAVProtocol
from ..mavtypes import MAVParamType, Param
from ..messages import ParamSet, ParamValue
from .param_read_protocol import PARAM_REQUEST_TIMEOUT, ParamReadProtocol


class ParamSetProtocol(MAVProtocol):
    """Look up the parameter type if needed, then wait for the controller's echo."""

    def __init__(
        self,
        param_name: str,
        param_value: float,
        param_type: MAVParamType | None = None,
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__()
        self.param_name = param_name
        self.param_value = param_value
        self.param_type = param_type
        self.target_system = target_system
        self.target_component = target_component
        self.param: Param | None = None
        self.finished = False
        self._received = threading.Event()

    def run(self, sender, receiver):
        self.finished = False
        self.param = None
        self._received.clear()
        self._thread = threading.Thread(
            target=self._write, args=(sender, receiver), daemon=True
        )
        self._thread.start()

    def _write(self, sender, receiver):
        param_type = self.param_type
        if param_type is None:
            read = ParamReadProtocol(
                self.param_name, self.target_system, self.target_component
            )
            read.run(sender, receiver)
            while not read.finished:
                time.sleep(0.02)
            if read.param is None:
                self.finished = True
                return
            param_type = read.param.param_type

        request = ParamSet(
            self.param_name,
            self.param_value,
            param_type,
            self.target_system,
            self.target_component,
        )
        listener = ParamValue(
            self._param_value_callback, self.target_system, self.target_component
        )
        receiver.add_listener(listener)
        try:
            if not sender.connection.portdead:
                sender.send_msg(request)
                self._received.wait(PARAM_REQUEST_TIMEOUT)
        finally:
            receiver.remove_listener(listener)
            listener.end = True
            self.finished = True

    def _param_value_callback(self, msg: ParamValue):
        if not msg.matched_source or msg.param_name != self.param_name:
            return
        if isclose(msg.param_value, self.param_value, rel_tol=1e-7):
            self.param = Param(
                msg.param_name, msg.param_value, msg.param_type, msg.param_index
            )
            self._received.set()
