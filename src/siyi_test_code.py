import asyncio
from siyi_sdk import configure_logging, connect_tcp
from siyi_sdk.models import CenteringAction

async def main() -> None:
    client = await connect_tcp("10.1.1.25", 37260)
    fw = await client.get_firmware_version()
    print(f"Camera FW: {fw.camera}, Gimbal FW: {fw.gimbal}, Zoom FW: {fw.zoom}")
    att = await client.get_gimbal_attitude()
    print(f"Yaw={att.yaw_deg:.1f}°  Pitch={att.pitch_deg:.1f}°  Roll={att.roll_deg:.1f}°")

    # print("Center")
    # await client.set_attitude(0, 0)
    # await asyncio.sleep(5)

    # await client.rotate(yaw=50, pitch=0)
    # print("panning right at speed 50…")
    # await asyncio.sleep(5)

    # # stop
    # await client.rotate(yaw=0, pitch=0)
    # print("stopped")

    # # tilt down (negative pitch) at speed 30 for 1 second
    # await client.rotate(yaw=0, pitch=-30)
    # print("tilting down at speed 30…")
    # await asyncio.sleep(5)

    # # stop
    # await client.rotate(yaw=0, pitch=0)
    # print("stopped")

    # # return to centre
    # await client.one_key_centering(CenteringAction.CENTER)
    await client.rotate(yaw=-50, pitch=0)

    # stop
    # await client.rotate(yaw=0, pitch=0)
    # print("stopped")

    print("Center camera")
    await client.set_attitude(0, 0)
    await asyncio.sleep(2)

    print("Rotate 90 YAW")
    await client.set_attitude(90, 0)
    await asyncio.sleep(2)

    print("center")
    await client.set_attitude(0, 0)
    await asyncio.sleep(2)
    
    print("rotate 90 PITCH")
    await client.set_attitude(0, -90)
    await asyncio.sleep(2)

    print("Center")
    await client.set_attitude(0, 0)
    await asyncio.sleep(2)



configure_logging(level="INFO")   # human-readable output with log-level labels
asyncio.run(main())



#  async def soft_reboot(self, *, camera: bool = False, gimbal: bool = False) -> tuple[bool, bool]:
#  async def request_gimbal_stream(self, data_type: GimbalDataType, freq: DataStreamFreq) -> None:
#       self.client.request_gimbal_stream(GimbalDataType.ATTITUDE, DataStreamFreq.HZ10),
# async def auto_focus(self, touch_x: int, touch_y: int) -> None: 
# async def manual_zoom(self, direction: int) -> float:
# auto focus can be done with this method when user stopped zooming in/out
# async def get_zoom_range(self) -> ZoomRange:
# 
# async def get_gimbal_mode(self) -> GimbalMotionMode:
# 
# 
# 
# 
# 
# 
# 
# 
