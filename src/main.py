import logging
import asyncio
from joystickInputHandler import JoystickInputHandler, JoystickEvents
from vehicleControl import VehicleControl

logging.basicConfig(level=logging.INFO, format='%(filename)s - %(levelname)s: %(message)s', force=True)

class MainLoopManager:
    def __init__(self):
        self.vehicle = VehicleControl()
        self.joystick = JoystickInputHandler()
        self.connection_string = "tcp:127.0.0.1:5763"

    def start(self):
        connect_result = self.vehicle.connect(self.connection_string)

        if connect_result is not True:
            logging.error(f"Failed to connect to {self.connection_string}")
            return False

        self.vehicle.set_mavlink_targeting_mount_mode()
        
        # Start the joystick listener
        self.joystick.start_listening()

        # subscribe for events
        self.joystick.subscribe(JoystickEvents.LEFT_STICK, self.left_stick_input_event)

        logging.info("System started. Press Ctrl+C to stop.")
        return True

    async def stop(self):
        logging.info("Shutting down...")
        await self.vehicle.disconnect()
        await self.joystick.stop_listening()
        logging.info("Shutdown complete.")

    def left_stick_input_event(self, x, y):
        # logging.info(f"Callback: got ccordinates [{x}:{y}]")
        self.vehicle.send_gimbal_rate(x, y)

async def main():
    manager = MainLoopManager()
    
    if manager.start():
        try:
            while True:
                await asyncio.sleep(1)

        except KeyboardInterrupt:
            logging.info("User interrupted the process. Quitting ...")
            await manager.stop()

if __name__ == "__main__":
    # Standard way to run an async entry point
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        # Catching it at the top level to prevent messy stack traces
        pass