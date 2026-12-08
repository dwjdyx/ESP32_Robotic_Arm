import cv2
import numpy as np
from pathlib import Path

# ================= 配置 =================
LOWER_GREEN = np.array([35, 60, 60])
UPPER_GREEN = np.array([90, 255, 255])

MIN_CONTOUR_AREA = 500
MORPH_KERNEL = np.ones((5, 5), np.uint8)

# 文件夹路径：相对于当前 Python 文件
BASE_DIR = Path(__file__).resolve().parent
IMAGE_DIR = BASE_DIR / "images"
OUTPUT_FILE = BASE_DIR / "center.txt"

# 是否显示检测过程
SHOW_IMAGE = True


# ================= 检测函数 =================
def detect_green_center(image):
    """
    检测绿色目标，返回中心点 (cx, cy)
    未检测到则返回 None
    """

    frame_hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        frame_hsv,
        LOWER_GREEN,
        UPPER_GREEN
    )
    cv2.imshow("mask", mask)

    # 形态学处理
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, MORPH_KERNEL
    )
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, MORPH_KERNEL
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        return None

    # 选择最大轮廓
    max_contour = max(contours, key=cv2.contourArea)

    if cv2.contourArea(max_contour) < MIN_CONTOUR_AREA:
        return None

    moments = cv2.moments(max_contour)

    if moments["m00"] == 0:
        return None

    cx = moments["m10"] / moments["m00"]
    cy = moments["m01"] / moments["m00"]

    return cx, cy, max_contour


# ================= 批量处理 =================
def process_images():

    if not IMAGE_DIR.exists():
        print(f"图片文件夹不存在：{IMAGE_DIR}")
        return

    image_paths = sorted(
        p for p in IMAGE_DIR.iterdir()
        if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}
    )

    if not image_paths:
        print("images 文件夹中没有图片")
        return

    results = []

    for index, image_path in enumerate(image_paths, start=1):

        image = cv2.imread(str(image_path))

        if image is None:
            print(f"[{index}] 图片读取失败：{image_path.name}")
            continue

        result = detect_green_center(image)

        if result is None:
            print(f"[{index}] {image_path.name}: 未检测到绿色目标")
            continue

        cx, cy, contour = result

        print(
            f"[{index}] {image_path.name}: "
            f"中心点=({cx:.2f}, {cy:.2f})"
        )

        # 保存检测结果
        results.append((image_path.name, cx, cy))

        if SHOW_IMAGE:
            cv2.drawContours(
                image, [contour], -1, (0, 0, 255), 2
            )

            cv2.circle(
                image,
                (int(round(cx)), int(round(cy))),
                5,
                (255, 0, 0),
                -1
            )

            cv2.putText(
                image,
                f"Center: ({cx:.1f}, {cy:.1f})",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2
            )

            cv2.imshow("Detection", image)

            # 按 q 提前结束
            if cv2.waitKey(0) & 0xFF == ord("q"):
                break

    cv2.destroyAllWindows()

    # ================= 保存中心点 =================
    with open(OUTPUT_FILE, "w", encoding="utf-8") as f:

        for name, cx, cy in results:
            f.write(f"{cx:.4f},{cy:.4f}\n")

    print("\n========== 检测完成 ==========")
    print(f"图片总数：{len(image_paths)}")
    print(f"成功检测：{len(results)}")
    print(f"结果保存位置：{OUTPUT_FILE}")


if __name__ == "__main__":
    process_images()
