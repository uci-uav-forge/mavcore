from collections.abc import Callable

from ..mav_message import MAVMessage, thread_safe
from ..mavtypes.param_types import MAVParamType


class ParamValue(MAVMessage):
    def __init__(
        self,
        cb_func: Callable[["ParamValue"], None],
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__("PARAM_VALUE", callback_func=cb_func)
        self.target_system = target_system
        self.target_component = target_component
        self.matched_source = False
        self.param_name = ""
        self.param_value = 0.0
        self.param_type = MAVParamType.UNKNOWN
        self.param_count = 0
        self.param_index = 0

    def decode(self, msg):
        self.matched_source = (
            msg.get_srcSystem() == self.target_system
            and msg.get_srcComponent() == self.target_component
        )
        name = msg.param_id
        if isinstance(name, bytes):
            name = name.decode("ascii")
        self.param_name = name.rstrip("\x00")
        self.param_value = msg.param_value
        self.param_type = MAVParamType(msg.param_type)
        self.param_count = msg.param_count
        self.param_index = msg.param_index

    @thread_safe
    def __repr__(self):
        return f"(PARAM_VALUE) timestamp: {self.timestamp}"
