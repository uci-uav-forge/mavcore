import threading
from collections.abc import Callable

from ..mav_protocol import MAVProtocol
from .param_read_protocol import ParamReadProtocol


class OnRebootProtocol(MAVProtocol):
    """Establish a baseline, then report changes to STAT_BOOTCNT until stopped."""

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
        self._read = ParamReadProtocol("STAT_BOOTCNT", target_system, target_component)
        self._stop = threading.Event()
        self._thread = None

    def run(self, sender, receiver):
        if self._thread is not None and self._thread.is_alive():
            raise RuntimeError("OnRebootProtocol is already running")
        self.boot_count = None
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._poll, args=(sender, receiver), daemon=True
        )
        self._thread.start()

    def _poll(self, sender, receiver):
        while not self._stop.is_set():
            self._read.run(sender, receiver)
            self._stop.wait(self.poll_interval_s)
            self._read.stop()
            if self._stop.is_set() or self._read.param is None:
                continue
            previous = self.boot_count
            self.boot_count = int(self._read.param.value)
            if previous is not None and previous != self.boot_count:
                self.callback()

    def stop(self):
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join()
