from math import isclose

from ..messages import ParamSet, ParamValue
from ..mavtypes import MAVParamType
from .param_read_protocol import ParamReadProtocol


class ParamSetProtocol(ParamReadProtocol):
    """A set gets the same reply as a read, but the value must also match."""

    def __init__(
        self,
        param_name: str,
        param_value: float,
        param_type: MAVParamType,
        target_system: int = 1,
        target_component: int = 1,
    ):
        super().__init__(param_name, target_system, target_component)
        self.request = ParamSet(param_name, param_value, param_type, target_system, target_component)

    def _param_value_callback(self, msg: ParamValue):
        if isclose(msg.param_value, self.request.param_value, rel_tol=1e-7):
            super()._param_value_callback(msg)
