import math
import asyncio
import logging
from pymavlink import mavutil
from gimbalMountController import GimbalMountController, GimbalControlSource

class VehicleControl:
    def __init__(self):
        self.subscribers = {}
        self.heart_beat_timeout = 30 # in seconds
        self.gimbal_controller = GimbalMountController()

    async def __del__(self):
        await self.disconnect()
    
    def connect(self, connection_string, baud = 460800):
        logging.info(f'Connecting to {connection_string}')
        self.vehicle = mavutil.mavlink_connection(connection_string, baud=baud)

        # IMPORTANT: Some flight stacks won't send heartbeats until they receive one
        self.vehicle.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                        mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

        logging.info("Waiting for vehicle heartbeat...")

        heartbeat_message = self.vehicle.wait_heartbeat(blocking=True, timeout=self.heart_beat_timeout)
        if heartbeat_message:
            logging.info(f"Connected to System {self.vehicle.target_system}, Component {self.vehicle.target_component}")
            self.watch_connection_task = asyncio.create_task(self.listen_to_the_messages())
            return True
        
        logging.error(f'No heartbeat detected from {connection_string} after {self.heart_beat_timeout} seconds')
        return False

    async def disconnect(self):
        logging.info('VehicleControl:disconnect: Called disconnect')
        if self.watch_connection_task is not None:
            self.watch_connection_task.cancel()
            try:
                await self.watch_connection_task
            except asyncio.CancelledError:
                pass
            self.watch_connection_task = None

        self.vehicle.close()

    def subscribe(self, msg_type, callback):
        """Register subscriber"""
        if msg_type not in self.subscribers:
            self.subscribers[msg_type] = [] # i am setting here array but using it as single variable, need to fix later

        self.subscribers[msg_type].append(callback)

    async def listen_to_the_messages(self):
        """Main cycle of buffer handler"""
        while True:
            msg = self.vehicle.recv_msg()
            if msg:
                # print(f'received message with type: {msg.get_type()}')
                msg_type = msg.get_type()
                if msg_type in self.subscribers:
                    for callback in self.subscribers[msg_type]:
                        self.process_message(msg, callback)
            
            # give some time for the rest of the app
            await asyncio.sleep(0.01)

    def process_message(self, msg, callback):
        """Route message to dedicated handler."""
        message_type = msg.get_type()
        logging.debug(f'Got message with type {message_type}')

        match message_type:
            case 'VFR_HUD':
                heading = self.handle_heading_message(msg)
                callback(heading)
                return

            case 'LOCAL_POSITION_NED':
                x, y, z = self.handle_position_NED_message(msg)
                callback(x, y, z)
                return 
            
            case 'ATTITUDE':
                heading = self.handle_attitude_message(msg)
                callback(heading)
                return

            case 'GLOBAL_POSITION_INT' | 'GPS_RAW_INT':
                lat, lon = self.handle_GPS_message(msg)
                callback(lat, lon)
                return
            
            case 'RC_CHANNELS' :
                array_of_rc_channels = self.handle_rc_channels_message(msg)
                callback(array_of_rc_channels)

            case _: logging.error(f"No handler for such message {message_type}")

    def handle_GPS_message(self, msg):
         '''This method accepts 'GLOBAL_POSITION_INT' | 'GPS_RAW_INT' messages, the second one is a raw data from GPS'''
        # There should be additional logic here to only fall back to raw data if global possiton is not calculated in UAV
         if msg is None:
            return None
         
         # Both messages use degrees * 1E7
         return msg.lat / 1e7, msg.lon / 1e7

    def handle_heading_message(self, msg):
        """Retrieves current heading from VFR_HUD message."""
        if msg:
            return msg.heading
        
    def handle_position_NED_message(self, pos_msg):
        if pos_msg:
           return pos_msg.x, pos_msg.y, pos_msg.z
        
        logging.error(f'VehicleControl:handle_position_NED_message Error: message is invalid')
        return 0, 0, 0

    def handle_attitude_message(self, att_msg):
        if att_msg:
           # Convert Yav from radians to degrees
           yaw_deg = math.degrees(att_msg.yaw)
           # If heading is negative (eg. -1.57 rad), make it 0-360
           if yaw_deg < 0:
              yaw_deg += 360
              
           return yaw_deg
        
        logging.error(f'Attitude message is invalid')
        return 0
    
    def handle_rc_channels_message(self, rc_channels_msg):
        if rc_channels_msg:
            msg_dict = rc_channels_msg.to_dict()
    
            channels = [msg_dict.get(f'chan{i}_raw', 0) for i in range(1, 17)]
    
            for index, value in enumerate(channels, start=1):
                print(f"Channel {index}: {value}")
            
# ============================================================================================================

    def set_mavlink_targeting_mount_mode(self):
        self.set_mount_mode(4)
        # self.take_control()

    def set_rc_targeting_mount_mode(self):
        self.set_mount_mode(3)

    def send_gimbal_rate(self, yaw_rate_multiplier, pitch_rate_multiplier):
        # Only send movement commands if we are in MAVLink mode - gemini
        # in official docs https://ardupilot.org/dev/docs/mavlink-gimbal-mount.html
        # about MAV_CMD_DO_MOUNT_CONTROL for mavlink mode says it is not necessary  
        # if self.gimbal_controller.current_mount_mode == GimbalControlSource.MAVLINK_TARGETING:

            # values from controller sould be in the range from -1 to 1
            # so here we have linear dependency between stick movement and top gimbal angle speed
            pitch_rate = pitch_rate_multiplier * self.gimbal_controller.gimbal_pitch_speed
            yaw_rate = yaw_rate_multiplier * self.gimbal_controller.gimbal_yaw_speed

            logging.info(f"pitch rate {pitch_rate}, yaw rate {yaw_rate}")

            self.vehicle.mav.command_long_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                0,
                float('nan'),   # angle in deg
                float('nan'),   # angle in deg
                pitch_rate,     # deg/s
                yaw_rate,       # deg/s
                0,
                0,
                0
            )

    def set_mount_mode(self, mode):
        """
        MAV_CMD_DO_MOUNT_CONTROL (205)
        Param 1-3: Pitch, Roll, Yaw (used if mode is absolute)
        Param 7: Mount Mode (3=RC, 4=MAVLink)
        """
        self.vehicle.mav.command_long_send(
            self.vehicle.target_system,
            self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
            0,
            0, 0, 0, 0, 0, 0, 
            mode  # Param 7: The Mode
        )
        current_mount_mode = mode
        mode_name = "MAVLink" if mode == 4 else "RC"
        logging.info(f"Switched to {mode_name} Targeting Mode")


    def send_gimbal_lock_command(self, pitch_rate=0.0, yaw_rate=0.0):
        """
        Sends a command to move the gimbal while forcing it into LOCK mode.
        """
        GIMBAL_MANAGER_FLAGS_YAW_LOCK = 16

        self.vehicle.mav.command_long_send(
            self.vehicle.target_system,
            self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            0,              # Confirmation
            pitch_rate,     # Param 1: Pitch rate (deg/s)
            yaw_rate,       # Param 2: Yaw rate (deg/s)
            float('nan'),   # Param 3: Pitch (NaN for rate mode)
            float('nan'),   # Param 4: Yaw (NaN for rate mode)
            GIMBAL_MANAGER_FLAGS_YAW_LOCK, # Param 5: FLAG SET TO LOCK (16)
            0,              # Param 6: Gimbal ID
            0               # Param 7: Gimbal Manager ID
        )
        logging.info("Set LOCK mode")

    def take_control(self):
        """
        Explicitly request gimbal control from the ArduPilot Gimbal Manager.
        """
        self.vehicle.mav.command_long_send(
            self.vehicle.target_system,
            self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            0,
            1,  # Sys ID of the new manager (your script/GCS)
            1,  # Comp ID of the new manager
            -1, # Gimbal ID (-1 for all/first)
            0, 0, 0, 0
        )
        logging.info("Control requested from Gimbal Manager")

# ============================================================================================================

    def set_NED_location(self, x, y, z, yaw_deg):
        """
        Sends command to hold local possition and heading
        x, y, z - in meters (NED: North, Eash, Down, z must be negative for the height)
        yaw_deg — angle in degrees (0-360)
        """
        # this operation is done only in GUIDED mode
        self.set_mode("GUIDED")

        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        self.vehicle.mav.set_position_target_local_ned_send(
            0,                              # time_boot_ms (не використовується)
            self.vehicle.target_system,       # target_system
            self.vehicle.target_component,    # target_component
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, # Система координат (від вашого опт. модуля)
            type_mask,
            x, y, z,                        # position in meters
            0, 0, 0,                        # velocity (ignored by bit mask)
            0, 0, 0,                        # acceleration (ignored by bit mask)
            math.radians(yaw_deg),          # Yaw in radians
            0                               # Yaw Rate (ignored by bit mask)
        )

    def get_vehicle_modes(self):
        return self.vehicle.mode_mapping().keys()
    
    def set_mode(self, mode):
        if mode not in self.vehicle.mode_mapping() :
            logging.error(f'VehicleControl:set_mode: Mode \'{mode}\' does not exist.')
            return
    
        self.vehicle.mav.set_mode_send(self.vehicle.target_system,
                                  mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                  self.vehicle.mode_mapping()[mode])
        
        logging.debug(f'VehicleControl:set_mode: Set mode ({mode}) message sent')
