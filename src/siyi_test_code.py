import asyncio
from siyi_sdk import configure_logging, connect_udp

async def main() -> None:
    async with await connect_udp("192.168.144.25", 37260) as client:
        fw = await client.get_firmware_version()
        print(f"Camera FW: {fw.camera}, Gimbal FW: {fw.gimbal}, Zoom FW: {fw.zoom}")
        att = await client.get_gimbal_attitude()
        print(f"Yaw={att.yaw_deg:.1f}°  Pitch={att.pitch_deg:.1f}°  Roll={att.roll_deg:.1f}°")

configure_logging(level="INFO")   # human-readable output with log-level labels
asyncio.run(main())