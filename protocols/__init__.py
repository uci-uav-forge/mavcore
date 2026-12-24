from mavcore.protocols.moving_drop_protocol import (
    MovingDropProtocol as MovingDropProtocol,
)

from .arm_protocol import ArmProtocol as ArmProtocol
from .attitude_setpoint_protocol import (
    AttitudeSetpointProtocol as AttitudeSetpointProtocol,
)
from .battery_update_protocol import (
    UpdateBatteryProtocol as UpdateBatteryProtocol,
)
from .calibration_protocol import (
    AccelCalProtocol as AccelCalProtocol,
)
from .calibration_protocol import (
    BaroCalProtocol as BaroCalProtocol,
)
from .calibration_protocol import (
    CompassCalFixedYawProtocol as CompassCalFixedYawProtocol,
)
from .calibration_protocol import (
    LevelCalProtocol as LevelCalProtocol,
)
from .fence_clear_protocol import (
    FenceClearProtocol as FenceClearProtocol,
)
from .fence_upload_protocol import (
    FenceUploadProtocol as FenceUploadProtocol,
)
from .heartbeat_protocol import HeartbeatProtocol as HeartbeatProtocol
from .local_setpoint_protocol import (
    LocalSetpointProtocol as LocalSetpointProtocol,
)
from .on_reboot_protocol import OnRebootProtocol as OnRebootProtocol
from .param_read_protocol import ParamReadProtocol as ParamReadProtocol
from .param_request_list_protocol import (
    ParamRequestListProtocol as ParamRequestListProtocol,
)
from .param_set_protocol import ParamSetProtocol as ParamSetProtocol
from .rc_override_protocol import (
    RCOverrideProtocol as RCOverrideProtocol,
)
from .reboot_protocol import RebootProtocol as RebootProtocol
from .request_msg_protocol import (
    RequestMessageProtocol as RequestMessageProtocol,
)
from .request_single_msg_protocol import (
    RequestSingleMessageProtocol as RequestSingleMessageProtocol,
)
from .set_home_protocol import SetHomeProtocol as SetHomeProtocol
from .set_mode_protocol import SetModeProtocol as SetModeProtocol
from .single_set_velocity_protocol import (
    SingleVelocitySetpointProtocol as SingleVelocitySetpointProtocol,
)
from .status_text_protocol import (
    StatusTextProtocol as StatusTextProtocol,
)
from .takeoff_protocol import TakeoffProtocol as TakeoffProtocol
from .velocity_setpoint_protocol import (
    VelocitySetpointProtocol as VelocitySetpointProtocol,
)
