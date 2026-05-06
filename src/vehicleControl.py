import math
import asyncio
import logging
from pymavlink import mavutil

class VehicleControl:
    def __init__(self):
        self.subscribers = {}
        self.heart_beat_timeout = 30 # in seconds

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

            self.setup_minimal_stream()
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

        logging.debug('Starting listening to the MavLink messages')
        while True:
            msg = self.vehicle.recv_msg()
            if msg:
                logging.debug(f'received message with type: {msg.get_type()}')
                msg_type = msg.get_type()
                if msg_type in self.subscribers:
                    for callback in self.subscribers[msg_type]:
                        await self.process_message(msg, callback)
            
            # give some time for the rest of the app
            await asyncio.sleep(0.01)

    async def process_message(self, msg, callback):
        """Route message to dedicated handler."""
        message_type = msg.get_type()
        logging.debug(f'Processing message with type: {message_type}')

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
                channels_map = self.handle_rc_channels_message(msg)
                await callback(channels_map)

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
           rc_map = {i: getattr(rc_channels_msg, f'chan{i}_raw') for i in range(1, 17)}

           return rc_map

    def setup_minimal_stream(self):
        # 1. List of common unwanted message IDs to disable
        unwanted_messages = [
            mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,       # ID: 30
            mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD,        # ID: 74
            mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS,     # ID: 1
            mavutil.mavlink.MAVLINK_MSG_ID_POWER_STATUS,   # ID: 125
            mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU,        # ID: 27
            mavutil.mavlink.MAVLINK_MSG_ID_SCALED_IMU2,    # ID: 116
            mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE,# ID: 29
            mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,    # ID: 24
            mavutil.mavlink.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT, # ID: 62
            mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, # ID: 42

            # Messages you specifically mentioned
            mavutil.mavlink.MAVLINK_MSG_ID_AOA_SSA,              # ID: 11020 (Angle of Attack/Side Slip)
            mavutil.mavlink.MAVLINK_MSG_ID_AHRS,                 # ID: 163 (ArduPilot specific AHRS)
            mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,  # ID: 33
            mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,     # ID: 36
            mavutil.mavlink.MAVLINK_MSG_ID_GPS2_RAW,             # ID: 124
            mavutil.mavlink.MAVLINK_MSG_ID_WIND,                 # ID: 168
            mavutil.mavlink.MAVLINK_MSG_ID_SYSTEM_TIME,          # ID: 2

            mavutil.mavlink.MAVLINK_MSG_ID_TERRAIN_REPORT,            # ID: 136
            mavutil.mavlink.MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS, # ID: 285
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT,         # ID: 193
            mavutil.mavlink.MAVLINK_MSG_ID_VIBRATION,                 # ID: 241
            mavutil.mavlink.MAVLINK_MSG_ID_BATTERY_STATUS,            # ID: 147
            mavutil.mavlink.MAVLINK_MSG_ID_MCU_STATUS,                # ID: 11039
            295,  # MAVLINK_MSG_ID_TARGET_ABSOLUTE (UNKNOWN_295)

            mavutil.mavlink.MAVLINK_MSG_ID_TIMESYNC,                  # ID: 111
            mavutil.mavlink.MAVLINK_MSG_ID_MEMINFO,                   # ID: 152
        ]

        print("Disabling unwanted messages...")
        for msg_id in unwanted_messages:
            self.vehicle.mav.command_long_send(
                self.vehicle.target_system, self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 
                -1, # -1 disables the message
                0, 0, 0, 0, 0
            )

        # 2. Set RC_CHANNELS (ID 65) to 10Hz (100,000 us)
        print("Setting RC_CHANNELS to 10Hz...")
        self.vehicle.mav.command_long_send(
            self.vehicle.target_system, self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS, 
            100000, # 100ms = 10Hz
            0, 0, 0, 0, 0
        )

        # 3. Ensure HEARTBEAT (ID 0) stays active at 1Hz (1,000,000 us)
        self.vehicle.mav.command_long_send(
            self.vehicle.target_system, self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 
            1000000, 
            0, 0, 0, 0, 0
        )
        print("Stream configuration complete.")