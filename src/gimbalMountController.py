from enum import IntEnum

class GimbalControlSource(IntEnum):
    RETRACT = 0
    NEUTRAL = 1
    MAVLINK_TARGETING = 2
    RC_TARGETING = 3
    GPS_POINT = 4
    SYS_ID_TARGET = 5
    HOME_LOCATION = 6

class GimbalMountController:
    def __init__(self):
        self.gimbal_pitch_speed = 30
        self.gimbal_yaw_speed = 30

        self.current_mount_mode = GimbalControlSource.RC_TARGETING 

