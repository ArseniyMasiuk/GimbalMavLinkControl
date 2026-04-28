from enum import Enum

class GimbalControlSource(Enum):
    RC_TARGETING = int(3)
    MAVLINK_TARGETING = 4

class GimbalMountController:
    def __init(self):
        self.gimbal_pitch_speed = 15
        self.gimbal_yaw_speed = 15

        self.current_mount_mode = GimbalControlSource.RC_TARGETING # 3 = RC_TARGETING, 4 = MAVLINK_TARGETING

