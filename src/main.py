import logging
import asyncio
from vehicleControl import VehicleControl
from siyi_sdk import configure_logging, connect_tcp
from siyi_sdk.models import CaptureFuncType
from siyi_sdk.exceptions import TimeoutError

logging.basicConfig(level=logging.ERROR, format='%(filename)s - %(levelname)s: %(message)s', force=True)
configure_logging(level="ERROR")

CHANNEL_CENTER = 1500

PITCH_CHANNEL = 7
YAW_CHANNEL = 6

RETRACT_CHANNEL = 13

REBOOT_THRESHOLD = 1900
REBOOT_CHANNEL = 9

ZOOM_CHANNEL = 14
ZOOM_CENTER_DEADZONE_THRESHOLD = 100
ZOOM_IN = 1
ZOOM_OUT = -1
ZOOM_FOCUS = 0

GIMBAL_MODE_LOCK_FOLLOW_CHANNEL = 5

class MainLoopManager:
    def __init__(self):
        self.vehicle = VehicleControl()
        self.connection_string = "COM52" # for linux PRi4 /dev/tty/serial0

        self.current_rc_map = None
        self.rc_map_available = asyncio.Event()

    async def start(self):
        connect_result = self.vehicle.connect(self.connection_string, baud=115200)

        if connect_result is not True:
            logging.error(f"Failed to connect to {self.connection_string}")
            return False

        try:
            self.client = await connect_tcp("10.1.1.25", 37260)
        except ConnectionError:
            return False
        
        fw = await self.client.get_firmware_version()
        logging.info(f"Camera FW: {fw.camera}, Gimbal FW: {fw.gimbal}, Zoom FW: {fw.zoom}")

        await self.client.set_attitude(0, 0)

        self._setup_gimbal_worker()
        self.vehicle.subscribe('RC_CHANNELS', self._watch_rc_channels)

        logging.info("System started. Press Ctrl+C to stop.")
        return True
    
    async def stop(self):
        if self.gimbal_worker_task is not None:
            self.gimbal_worker_task.cancel()
            try:
                await self.gimbal_worker_task
            except asyncio.CancelledError:
                pass
            self.gimbal_worker_task = None
        
        logging.info("Shutting down...")
        await self.vehicle.disconnect()
        await self.joystick.stop_listening()
        logging.info("Shutdown complete.")

    def _setup_gimbal_worker(self):
        self.rc_map_available.clear()

        self.gimbal_worker_task = asyncio.create_task(self._gimbal_worker())

    async def _gimbal_worker(self):
        while True:
            await self.rc_map_available.wait()
            self.rc_map_available.clear()

            # ================================
            yaw = self._get_expo_value(self.current_rc_map.get(YAW_CHANNEL))
            pitch = self._get_expo_value(self.current_rc_map.get(PITCH_CHANNEL))
            await self.client.rotate(yaw=yaw, pitch=pitch)
            logging.info(f'pitch: {pitch}, yaw={yaw}')

            # ================================
            retract = self._get_on_off_switch(self.current_rc_map.get(RETRACT_CHANNEL))
            if(retract):
                await self.client.set_attitude(0, 0)

            # ================================
            # reboot = self._get_on_off_switch(self.current_rc_map.get(REBOOT_CHANNEL), thresHold=REBOOT_THRESHOLD)
            
            # if(reboot):
            #     logging.info("Rebooting gimbal ...")
            #     try:
            #         await self.client.soft_reboot(gimbal=True)
            #     except TimeoutError:
            #         logging.info("Rebooting… (no ACK — device went offline as expected)")

            # # ================================
            # zoom_in = self._get_on_off_switch(self.current_rc_map.get(ZOOM_CHANNEL), high=True, thresHold=CHANNEL_CENTER + ZOOM_CENTER_DEADZONE_THRESHOLD/2)
            # zoom_out = self._get_on_off_switch(self.current_rc_map.get(ZOOM_CHANNEL), high=False, thresHold=CHANNEL_CENTER - ZOOM_CENTER_DEADZONE_THRESHOLD/2)

            # if(zoom_in is True):
            #     logging.info("Zooming IN")
            #     await self.client.manual_zoom(ZOOM_IN)
            
            # if(zoom_out is True):
            #     logging.info("Zooming OUT")
            #     await self.client.manual_zoom(ZOOM_OUT)
            
            # if(zoom_in is False and zoom_out is False):
            #     logging.info("Zoom FOCUS")
            #     await self.client.manual_zoom(ZOOM_FOCUS)
            
            # # ================================
            # is_gimbal_mode_lock = self._get_on_off_switch(self.current_rc_map.get(GIMBAL_MODE_LOCK_FOLLOW_CHANNEL))

            # if(is_gimbal_mode_lock):
            #     logging.info("LOCK MODE")
            #     await self.client.capture(CaptureFuncType.LOCK_MODE)
            # else:
            #     logging.info("FOLLOW MODE")
            #     await self.client.capture(CaptureFuncType.FOLLOW_MODE)

    async def _watch_rc_channels(self, rc_map):
        # logging.debug("_watch_rc_channels")
        # if self.current_rc_map == None:
        #     self.current_rc_map = rc_map
        #     self.rc_map_available.set()
        #     return
        
        # if(self.current_rc_map != rc_map):
        #     self.current_rc_map = rc_map

        self.current_rc_map = rc_map
        # print(rc_map)
        self.rc_map_available.set()

    def _get_expo_value(self, pwm, expo=2.0):
        """
        pwm: 800 to 2200
        expo: 1.0 (linear), 2.0 (standard soft center), 3.0 (very soft)
        returns: -100 to 100
        """
        # 1. Clamp the input first to prevent overshoot
        pwm = max(1000, min(2000, pwm))
    
        # 2. Normalize to -1.0 to 1.0 range (1500 is center)
        # (x - center) / half_range
        normalized = (pwm - 1500) / 700.0
    
        # 3. Apply Exponential Curve
        # We use abs() to keep the sign (+/-) correct
        if normalized >= 0:
            curved = normalized ** expo
        else:
            curved = -(abs(normalized) ** expo)
        
        # 4. Scale to -100 to 100 and round
        return round(curved * 100)
    
    def _get_on_off_switch(self, pwm, high=True, thresHold=1500):
        if high:
            return pwm > thresHold
        else:
            return pwm < thresHold

async def background_task():
    while True:
        await asyncio.sleep(10)

async def main():
    manager = MainLoopManager()
    
    result = await manager.start()
    if result:
        await background_task()
        
    await manager.stop()

if __name__ == "__main__":
        asyncio.run(main())