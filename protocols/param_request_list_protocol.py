import threading
import time

from ..mav_protocol import MAVProtocol
from ..mavtypes.param_types import Param
from ..messages import ParamRequestList, ParamValue

PARAM_REQUEST_TIMEOUT = 5.0  # seconds to wait in between messages before giving up


class ParamRequestListProtocol(MAVProtocol):
    def __init__(
        self,
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__()
        self.target_system = target_system
        self.target_component = target_component
        self.finished = False
        self.params: list[Param] = []
        self._indices = set()
        self.count = -1
        self._last_time = time.time()
        self._thread = None

        self.param_request_list_msg = ParamRequestList(
            self.target_system, self.target_component
        )

    def run(self, sender, receiver):
        self.params = []
        self._indices.clear()
        self.count = -1
        self.finished = False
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
            if sender.connection.portdead:
                return
            self._last_time = time.time()
            sender.send_msg(self.param_request_list_msg)
            while len(self.params) != self.count:
                if time.time() - self._last_time > PARAM_REQUEST_TIMEOUT:
                    break
                time.sleep(0.2)
        finally:
            receiver.remove_listener(listener)
            listener.end = True
            self.finished = True

    def _param_value_callback(self, msg: ParamValue):
        if not msg.matched_source or not 0 <= msg.param_index < msg.param_count:
            return
        if msg.param_index in self._indices:
            return
        self._indices.add(msg.param_index)
        self.count = msg.param_count
        self.params.append(
            Param(msg.param_name, msg.param_value, msg.param_type, msg.param_index)
        )
        self._last_time = time.time()
