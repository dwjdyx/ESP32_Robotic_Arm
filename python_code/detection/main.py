# --- 必须在所有导入之前设置，解决 bleak + OpenCV 线程冲突 ---
import sys, os, asyncio
if sys.platform == "win32":
    asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    os.environ["BLEAK_BACKEND"] = "cpp"  # 强制用 C++ 后端，避免 WinRT/STA 依赖
# ----------------------------------------------------------------
sys.coinit_flags = 0

from ble_connect import connect
from plane_constraint import pos_calculate
import cv2
from frame_process import vision_loop,exit_program
import time
import threading

pos = [0, 0, 0]
time.sleep(3)


def _run_ble(x, y, z):
    """在独立线程中跑 BLE，避免继承 OpenCV 的 STA/COM 状态。"""
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(connect(x, y, z))
    finally:
        loop.close()


try:
    # 1. 获取目标像素坐标
    pixel_x, pixel_y = vision_loop()

    # 2. 清理 OpenCV GUI
    exit_program()
    cv2.waitKey(1)
    time.sleep(0.3)

    if pixel_x is None or pixel_y is None:
        print("视觉采集失败，不继续下发坐标！")
    else:
        # 3. 像素 → 基座坐标
        pos = pos_calculate((pixel_x, pixel_y))
        if pos is None:
            print("pos计算错误,不发送坐标")
        else:
            # 4. BLE 在独立线程中发送
            t = threading.Thread(target=_run_ble, args=(pos[0], pos[1], pos[2]))
            t.start()
            t.join()

except Exception as e:
    print("异常:", e)