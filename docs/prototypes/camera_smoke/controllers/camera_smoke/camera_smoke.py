"""最小可行性验证：相机取图、BGRA->BGR、JPEG 编码，以及 numpy/cv2 可用性。

跑满 200 帧后打印统计并退出。该脚本不参与正式 demo，只用于环境冒烟。
"""

import sys
import time

import cv2
import numpy as np
from controller import Robot


def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    camera = robot.getDevice("camera")
    camera.enable(timestep)

    width, height = camera.getWidth(), camera.getHeight()
    frames = 0
    started = time.monotonic()
    lum_sum = 0
    jpeg_bytes = 0

    for _ in range(200):
        if robot.step(timestep) == -1:
            break
        raw = camera.getImage()
        if raw is None:
            continue
        frames += 1
        # Webots R2025a: BGRA, 4 bytes per pixel
        bgra = np.frombuffer(raw, np.uint8).reshape(height, width, 4)
        bgr = bgra[..., :3]
        lum_sum += float(bgr.mean())
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        jpeg_bytes = len(buf)

    elapsed = time.monotonic() - started
    print(
        f"STAT frames={frames} wall_s={elapsed:.3f} fps={frames / max(elapsed, 1e-9):.1f} "
        f"mean_lum={lum_sum / max(frames, 1):.1f} last_jpeg_bytes={jpeg_bytes}"
    )
    print(
        f"DEPS python={sys.version.split()[0]} numpy={np.__version__} "
        f"cv2={cv2.__version__} image={width}x{height}"
    )


if __name__ == "__main__":
    main()
