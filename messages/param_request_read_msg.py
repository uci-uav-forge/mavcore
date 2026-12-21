import pymavlink.dialects.v20.all as dialect

from ..mav_message import MAVMessage, thread_safe


class ParamRequestRead(MAVMessage):

    def __init__(self, param_name: str, target_system: int = 1, target_component: int = 1):
        super().__init__("PARAM_REQUEST_READ")
        self.target_system = target_system
        self.target_component = target_component
        self.param_name = param_name

    def encode(self, system_id, component_id):
        param_id = (self.param_name.encode('utf-8') + b'\x00')[:16]  # Ensure param_id is at most 16 bytes and null-terminated
        return dialect.MAVLink_param_request_read_message(target_system=self.target_system, 
                                                          target_component=self.target_component, 
                                                          param_id=param_id, 
                                                          param_index=-1)  # Use -1 to indicate to query by name

    @thread_safe
    def __repr__(self):
        return f"(PARAM_REQUEST_READ) timestamp: {self.timestamp}"
