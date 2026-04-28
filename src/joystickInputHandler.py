import pygame
import logging
import asyncio
from enum import Enum

class JoystickEvents(Enum):
    LEFT_STICK = "left_stick"
    RIGHT_STICK = "right_stick"
    BUTTON_PRESS = "button_press"
    DPAD = "dpad"

class JoystickInputHandler:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        
        self.joysticks = {}
        self.subscribers = {event: [] for event in JoystickEvents}
        
        # Internal state to track axis values (default to 0.0)
        # Assuming standard mapping: 0:LX, 1:LY, 3:RX, 4:RY
        self.axis_state = {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0, 5: 0.0}
        
        self.callbacks = {
            pygame.JOYBUTTONDOWN: self._on_button_down,
            pygame.JOYAXISMOTION: self._on_axis_motion,
            pygame.JOYHATMOTION: self._on_hat_motion,
            pygame.JOYDEVICEADDED: self._on_device_added,
            pygame.JOYDEVICEREMOVED: self._on_device_removed,
        }
        self.listen_task = None

    def start_listening(self):
        self.listen_task = asyncio.create_task(self._listen_to_events())

    async def stop_listening(self):
        if self.listen_task:
            self.listen_task.cancel()
            try:
                await self.listen_task
            except asyncio.CancelledError:
                pass
        pygame.quit()
        
    def subscribe(self, event_type: JoystickEvents, callback):
        """Register a function to be called when an event occurs."""
        if event_type in self.subscribers:
            self.subscribers[event_type].append(callback)

    def _notify(self, event_type: JoystickEvents, *args):
        """Internal helper to trigger subscriber callbacks."""
        for callback in self.subscribers[event_type]:
            callback(*args)

    def _on_axis_motion(self, event):
        # Update the tracked state for this specific axis
        self.axis_state[event.axis] = event.value

        # Grouping Logic: Left Stick (Axes 0 and 1)
        if event.axis in (0, 1):
            self._notify(JoystickEvents.LEFT_STICK, self.axis_state[0], self.axis_state[1])
        
        # Grouping Logic: Right Stick (Axes 3 and 4)
        elif event.axis in (2, 3):
            self._notify(JoystickEvents.RIGHT_STICK, self.axis_state[3], self.axis_state[4])

    def _on_button_down(self, event):
        self._notify(JoystickEvents.BUTTON_PRESS, event.button, event.instance_id)

    def _on_hat_motion(self, event):
        self._notify(JoystickEvents.DPAD, event.value)

    # --- Connection Management ---
    def _on_device_added(self, event):
        joy = pygame.joystick.Joystick(event.device_index)
        joy.init()
        self.joysticks[joy.get_instance_id()] = joy
        logging.info(f"Controller connected: {joy.get_name()}")

    def _on_device_removed(self, event):
        if event.instance_id in self.joysticks:
            logging.warning(f"Controller {event.instance_id} disconnected")
            del self.joysticks[event.instance_id]

    async def _listen_to_events(self):
        logging.info("Listening to events")
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return
                
                handler = self.callbacks.get(event.type)
                if handler:
                    handler(event)

            await asyncio.sleep(0.01)