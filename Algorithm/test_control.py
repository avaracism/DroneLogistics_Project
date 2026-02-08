import asyncio
from mavsdk import System
from mavsdk.offboard import PositionNedYaw

async def run():
    # 1. 连接到无人机 
    drone = System()
    await drone.connect(system_address="tcp://127.0.0.1:14592")

    print("正在等待无人机连接...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("无人机已连接！")
            break

    # 2. 起飞
    print("-- 正在起飞")
    await drone.action.arm()
    await drone.action.takeoff()

    # 等待 5 秒，让它飞稳
    await asyncio.sleep(5)

    # 3. 让他往前飞一点 (向北飞 5 米，保持高度)
    print("-- 正在向前移动")
    # 参数：北, 东, 下 (米), 偏航角
    await drone.offboard.set_position_ned(PositionNedYaw(5.0, 0.0, -2.5, 0.0))
    
    # 必须先启动 Offboard 模式才能执行位置指令
    try:
        await drone.offboard.start()
    except Exception as e:
        print(f"开启 Offboard 模式失败: {e}")
        return

    await asyncio.sleep(5)

    # 4. 降落
    print("-- 正在降落")
    await drone.action.land()

if __name__ == "__main__":
    asyncio.run(run())