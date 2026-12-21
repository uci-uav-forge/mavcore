import threading
from typing import Callable
import time

from ..mav_protocol import MAVProtocol
from ..mav_receiver import Receiver
from ..mav_sender import Sender
from ..messages import ParamRequestRead, ParamValue


class OnRebootProtocol(MAVProtocol):
    """Monitor ArduPilot's STAT_BOOTCNT until stop() is called.

    The first reply establishes boot_count silently. Each subsequent change
    updates boot_count and calls callback() on the listener thread. A missed
    reply leaves the previous count intact.
    """

    def __init__(
        self,
        callback: Callable[[], None],
        poll_interval_s: float = 1.0,
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__()
        if poll_interval_s <= 0:
            raise ValueError("poll_interval_s must be positive")
        self.callback = callback
        self.poll_interval_s = poll_interval_s
        self.boot_count: int | None = None
        self._request = ParamRequestRead(
            "STAT_BOOTCNT", target_system=target_system, target_component=target_component
        )
        self._stop = False
        self._thread: threading.Thread | None = None

    def _on_value(self, reply: ParamValue):
        param = reply.param
        if (
            self._stop
            or param is None
            or param.name != self._request.param_id
            or param.system != self._request.target_system
            or param.component != self._request.target_component
        ):
            return

        previous = self.boot_count
        self.boot_count = int(param.value)
        if previous is not None and previous != self.boot_count:
            self.callback()

    def run(self, sender: Sender, receiver: Receiver):
        if self._thread is not None and self._thread.is_alive():
            raise RuntimeError("OnRebootProtocol is already running")
        self.boot_count = None
        self._listener = ParamValue(cb=self._on_value)
        receiver.add_listener(self._listener)
        self._thread = threading.Thread(
            target=self._poll, args=(sender, receiver), daemon=True
        )
        self._thread.start()

    def _poll(self, sender: Sender, receiver: Receiver):
        while not self._stop:
            if not sender.connection.portdead:
                sender.send_msg(self._request)
            time.sleep(self.poll_interval_s)
        receiver.remove_listener(self._listener)
        self._listener.end = True

    def stop(self):
        """Stop polling and unregister the parameter listener."""
        self._stop = True
        if self._thread is not None:
            self._thread.join()
        self._thread = None
        self._stop = False
