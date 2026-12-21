import pymavlink.dialects.v20.all as dialect

from ..mav_message import MAVMessage, thread_safe
from ..mavtypes.param_types import MAVParamType


class ParamSet(MAVMessage):

    def __init__(self, param_name: str, param_value: float, param_type: MAVParamType, target_system: int = 1, target_component: int = 1):
        super().__init__("PARAM_SET")
        self.target_system = target_system
        self.target_component = target_component
        self.param_name = param_name
        self.param_value = param_value
        self.param_type = param_type

    def encode(self, system_id, component_id):
        param_id = (self.param_name.encode('utf-8') + b'\x00')[:16]  # Ensure param_id is at most 16 bytes and null-terminated
        return dialect.MAVLink_param_set_message(target_system=self.target_system,
                                                 target_component=self.target_component,
                                                 param_id=param_id,
                                                 param_value=self.param_value,
                                                 param_type=self.param_type.value)

    @thread_safe
    def __repr__(self):
        return f"(PARAM_SET) timestamp: {self.timestamp}"
