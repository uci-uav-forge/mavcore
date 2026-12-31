from dataclasses import dataclass
from enum import IntEnum


class MAVParamType(IntEnum):
    UNKNOWN = -1
    UINT8 = 1
    INT8 = 2
    UINT16 = 3
    INT16 = 4
    UINT32 = 5
    INT32 = 6
    UINT64 = 7
    INT64 = 8
    REAL32 = 9
    REAL64 = 10


@dataclass
class Param:
    name: str
    value: float | int
    param_type: MAVParamType
    index: int
