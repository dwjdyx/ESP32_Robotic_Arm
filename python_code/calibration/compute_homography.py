
"""计算图像像素坐标到桌面基座坐标系的单应性矩阵 H。

标定流程：
  1. 将机械臂移动到桌面上的指定位置，把绿色方块放在夹爪中心。
  2. 记录当前六个舵机的 alpha 角度，并拍摄一张图像。
  3. 重复上述操作，采集覆盖桌面区域的 6~9 个标定点。
  4. 本脚本检测图像中绿色方块的中心点 (u, v)，
     并通过正运动学 FK 计算该点对应的基座坐标 (X, Y)。
  5. 使用 cv2.findHomography() 计算单应性矩阵 H，
     建立图像像素坐标到桌面坐标的映射关系。

注意：
  - 标定时相机必须保持固定姿态，不能在采集过程中改变机械臂观察姿态。
  - 所有标定点必须位于同一个平面上。
  - FK 计算出的 (X, Y) 必须对应绿色方块中心在桌面上的实际位置。

运行示例：
  python compute_homography.py \
    --alpha-file angle.txt \
    --image-dir images/
"""

import cv2
import numpy as np
import argparse
import sys
from pathlib import Path

# 桌面在机械臂基座坐标系中的 Z 坐标，单位：mm。
# 需要根据实际测量结果进行调整。
TABLE_Z = -70.0

# 获取当前 Python 脚本所在目录
BASE_DIR = Path(__file__).resolve().parent
# 舵机角度文件
alpha_file = BASE_DIR / "angle.txt"
# 标定图片文件夹
image_dir = BASE_DIR / "images"
# 桌面高度
table_z = TABLE_Z
# 单应性矩阵输出路径
output = BASE_DIR.parent / "detection" / "table_homography.npz"

show = True

# ================= 绿色方块检测参数（与 frame_process.py 保持一致） =================

# HSV 颜色空间中绿色的下限和上限。
# cv2.inRange() 会将落在该范围内的像素设置为白色，其余设置为黑色。
LOWER_GREEN = np.array([35, 60, 60])
UPPER_GREEN = np.array([90, 255, 255])

# 形态学操作使用的卷积核。
# 开运算：先腐蚀再膨胀，用于去除小面积噪声。
# 闭运算：先膨胀再腐蚀，用于填补目标区域内部的小孔洞。
MORPH_KERNEL = np.ones((5, 5), np.uint8)

# 绿色轮廓的最小面积阈值，小于该值的区域视为噪声。
MIN_CONTOUR_AREA = 500


# ================= 正运动学 FK 参数（与 ESP32 固件保持一致） =================

# 机械臂 MDH 参数，单位：mm。
L1, L2, L3 = 10.25, 105.0, 68.0
d5, d6 = 62.0, 107.0

# 舵机角度 alpha 与关节角度 theta 之间的转换偏置。
# 具体转换方向由 alpha_to_theta() 中的正负号决定。
C = [135.0, 231.0, 133.0, 41.0, 225.0]


def alpha_to_theta(alpha):
    """将六个舵机角度 alpha 转换为 MDH 关节角度 theta。
    转换关系与 ESP32 固件中的 theta_to_angle() 保持一致。

    参数：
        alpha: 六个舵机的角度数组 [alpha1, ..., alpha6]。
    返回：
        六个关节的 MDH 角度数组 [theta1, ..., theta6]。
    """

    # 转换为浮点数数组，方便进行角度运算。
    a = np.asarray(alpha, float)

    return np.array([
        C[0] - a[0],      # theta1 = 135 - alpha1，方向系数为 -1
        a[1] - C[1],      # theta2 = alpha2 - 231，方向系数为 +1
        C[2] - a[2],      # theta3 = 133 - alpha3，方向系数为 -1
        C[3] - a[3],      # theta4 = 41 - alpha4，方向系数为 -1
        a[4] - C[4],      # theta5 = alpha5 - 225，方向系数为 +1
        0.0,               # theta6 固定为 0，没有对应的实际舵机运动
    ])


def fk_pos(theta):
    """机械臂正运动学 FK，计算末端执行器在基座坐标系中的位置。

    参数：
        theta: 六个关节的 MDH 角度，单位：度。

    返回：
        [x, y, z]：末端执行器中心在基座坐标系中的位置，单位：mm。

    说明：
        这里使用与 ESP32 固件相同的正运动学位置计算公式。
        单应性标定只使用计算得到的 X、Y 坐标。
    """

    # 将角度从度转换为弧度，因为 NumPy 三角函数使用弧度。
    t = np.deg2rad(theta)

    # 提取前四个关节角度。
    t1, t2, t3, t4 = t[0], t[1], t[2], t[3]

    # 计算关节角度累积量。
    # 注意：这里的正负号必须与固件 FK 公式保持一致。
    t23 = t2 - t3
    t234 = t23 - t4

    # 计算第一关节的三角函数值。
    c1 = np.cos(t1)
    s1 = np.sin(t1)

    # 计算末端在机械臂水平面内的径向距离 r。
    # L1：基座偏移
    # L2、L3：机械臂连杆长度
    # d5、d6：末端部分的长度参数
    r = (
        L1
        + L2 * np.cos(t2)
        + L3 * np.cos(t23)
        + (d5 + d6) * np.sin(t234)
    )

    # 将径向距离 r 分解到基座坐标系的 X、Y 方向。
    x = c1 * r
    y = s1 * r

    # 计算末端在基座坐标系中的 Z 坐标。
    z = (
        -L2 * np.sin(t2)
        -L3 * np.sin(t23)
        + (d5 + d6) * np.cos(t234)
    )

    return np.array([x, y, z])


def detect_green_block(image_bgr):
    """检测图像中的绿色方块。

    参数：
        image_bgr: OpenCV 读取的 BGR 格式图像。

    返回：
        (u, v)：绿色区域最大轮廓的质心像素坐标。
        largest：最大绿色轮廓。
        如果没有检测到有效绿色区域，则返回 (None, None)。

    说明：
        检测逻辑与 frame_process.py 中的 vision_loop() 保持一致。
        这里通过轮廓矩计算绿色区域的几何质心。
    """

    # 1. 将 BGR 图像转换到 HSV 颜色空间。
    # HSV 更适合根据颜色范围进行目标分割。
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)

    # 2. 根据绿色 HSV 阈值提取绿色区域，生成二值掩膜。
    mask = cv2.inRange(hsv, LOWER_GREEN, UPPER_GREEN)
    cv2.imshow("mask", mask)

    # 3. 形态学开运算，去除小面积噪声。
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, MORPH_KERNEL)

    # 4. 形态学闭运算，填补目标区域内部的小孔洞。
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL)

    # 5. 查找二值图像中的外部轮廓。
    # RETR_EXTERNAL：只提取最外层轮廓。
    # CHAIN_APPROX_SIMPLE：压缩轮廓点，减少存储量。
    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    # 没有检测到任何轮廓。
    if not contours:
        return None, None

    # 6. 选择面积最大的轮廓，认为它是绿色方块。
    largest = max(contours, key=cv2.contourArea)

    # 7. 检查轮廓面积，过滤掉过小的噪声区域。
    if cv2.contourArea(largest) < MIN_CONTOUR_AREA:
        return None, None

    # 8. 计算轮廓的几何矩。
    M = cv2.moments(largest)

    # m00 为轮廓面积，若为 0，则无法计算质心。
    if M["m00"] == 0:
        return None, None

    # 9. 根据几何矩计算轮廓质心。
    # u 对应图像水平方向像素坐标。
    # v 对应图像垂直方向像素坐标。
    u = M["m10"] / M["m00"]
    v = M["m01"] / M["m00"]

    return (u, v), largest


def main():
    """主函数：读取标定数据、计算对应点并求解单应性矩阵。"""

    # ================= 1. 解析命令行参数 =================
    # parser = argparse.ArgumentParser(
    #     description="Compute pixel-to-table homography from green block images"
    # )

    # # 舵机角度文件：每一行对应一张图像，包含六个舵机角度。
    # parser.add_argument(
    #     "--alpha-file",
    #     required=True,
    #     help="CSV file: one row per image, 6 alpha values"
    # )

    # # 标定图像所在目录。
    # parser.add_argument(
    #     "--image-dir",
    #     required=True,
    #     help="Directory containing calibration images (*.jpg)"
    # )

    # # 桌面在基座坐标系中的 Z 坐标。
    # # 如果不传入该参数，则使用默认值 TABLE_Z。
    # parser.add_argument(
    #     "--table-z",
    #     type=float,
    #     default=TABLE_Z,
    #     help=f"Table surface Z in base frame (default: {TABLE_Z})"
    # )

    # # 单应性矩阵的输出路径。
    # parser.add_argument(
    #     "--output",
    #     default=str(
    #         Path(__file__).resolve().parent.parent
    #         / "detection"
    #         / "table_homography.npz"
    #     ),
    #     help="Output file for homography matrix"
    # )

    # # 是否显示绿色目标检测结果。
    # parser.add_argument(
    #     "--show",
    #     action="store_true",
    #     help="Show detection overlay for each image"
    # )
    # args = parser.parse_args()

    # ================= 2. 读取舵机角度数据 =================

    # 从 CSV 文件中读取舵机角度。
    # delimiter="," 表示使用逗号分隔。
    # ndmin=2 保证即使只有一行数据，读取结果仍然是二维数组。
    alpha_data = np.loadtxt(
        alpha_file,
        delimiter=",",
        ndmin=2,
        encoding="utf-8-sig"
    )

    # 检查角度数据是否至少包含六列。
    if alpha_data.shape[1] < 6:
        print("ERROR: alpha file must have 6 columns (alpha1..alpha6)")
        sys.exit(1)


    # ================= 3. 获取图像文件列表 =================

    img_dir = Path(image_dir)

    # 获取目录下所有 jpg、png、jpeg 图像，并按文件名排序。
    # 后续默认按照排序后的图像顺序与 alpha_data 行顺序一一对应。
    img_paths = sorted(
        p for p in img_dir.iterdir()
        if p.suffix.lower() in {".jpg", ".png", ".jpeg"}
    )

    # 检查图像数量与舵机角度记录数量是否一致。
    if len(img_paths) != len(alpha_data):
        print(
            f"WARNING: {len(img_paths)} images "
            f"but {len(alpha_data)} alpha rows"
        )

    # 只处理两者中数量较少的部分。
    point_count = min(len(img_paths), len(alpha_data))

    print(f"Processing {point_count} points...")


    # ================= 4. 初始化标定点数组 =================

    # 图像坐标点集合，每个点为 (u, v)。
    image_points = []

    # 桌面坐标点集合，每个点为 (X, Y)。
    table_points = []


    # ================= 5. 遍历每组标定数据 =================

    for i in range(point_count):

        ip = img_paths[i]

        # 读取当前标定图像。
        img = cv2.imread(str(ip))

        # 检查图像是否读取成功。
        if img is None:
            print(f"  [{i+1}] Failed to read {ip.name}")
            continue


        # -------- 5.1 检测图像中的绿色方块 --------

        uv, largest = detect_green_block(img)

        # 如果没有检测到有效绿色区域，则跳过当前标定点。
        if uv is None:
            print(f"  [{i+1}] {ip.name}: GREEN BLOCK NOT FOUND")

            # 如果开启了显示模式，则显示检测失败的图像。
            if show:
                cv2.imshow(f"FAIL: {ip.name}", img)
                cv2.waitKey(0)

            continue


        # -------- 5.2 根据舵机角度计算末端位置 --------

        # 将当前舵机角度转换为 MDH 关节角度。
        theta = alpha_to_theta(alpha_data[i])

        # 使用正运动学计算末端在基座坐标系中的位置。
        pos = fk_pos(theta)

        # -------- 5.3 保存图像坐标与桌面坐标的对应关系 --------

        # 图像坐标：(u, v)，单位：pixel。
        image_points.append(uv)

        # 桌面坐标：(X, Y)，单位：mm。
        # 这里只使用 X、Y，因为单应性针对的是一个二维平面。
        table_points.append(pos[:2])


        # 打印当前标定点的检测结果和 FK 计算结果。
        print(
            f"  [{i+1}] {ip.name}: "
            f"(u,v)=({uv[0]:.0f},{uv[1]:.0f})  "
            f"FK=(X={pos[0]:.0f}, Y={pos[1]:.0f}, Z={pos[2]:.0f})"
        )


        # -------- 5.4 可视化当前检测结果 --------

        if show:

            # 复制原图，避免直接修改原始图像。
            display = img.copy()

            # 绘制绿色方块的最大轮廓。
            cv2.drawContours(
                display,
                [largest],
                -1,
                (0, 0, 255),
                2
            )

            # 在检测到的质心位置绘制圆点。
            cv2.circle(
                display,
                (int(uv[0]), int(uv[1])),
                5,
                (0, 0, 0),
                -1
            )

            # 在图像上标注当前 FK 对应的桌面坐标。
            cv2.putText(
                display,
                f"({pos[0]:.0f},{pos[1]:.0f})",
                (int(uv[0]) + 10, int(uv[1])),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2
            )

            # 显示当前标定图像。
            cv2.imshow(ip.name, display)

            # 等待 500ms 后处理下一张图像。
            cv2.waitKey(500)


    # 所有图像处理完成后，关闭显示窗口。
    if show:
        cv2.destroyAllWindows()


    # ================= 6. 检查有效标定点数量 =================

    # 单应性矩阵有 8 个自由度。
    # 理论上至少需要 4 组不共线的点才能求解。
    if len(image_points) < 4:
        print(
            f"\nERROR: Only {len(image_points)} valid points (need >= 4)"
        )
        sys.exit(1)

    print(f"\n{len(image_points)} valid points collected.")


    # ================= 7. 计算单应性矩阵 =================

    # 转换为 NumPy 数组，数据类型使用 float32。
    image_pts = np.array(image_points, dtype=np.float32)
    table_pts = np.array(table_points, dtype=np.float32)

    # 使用 RANSAC 方法估计单应性矩阵。
    #
    # image_pts：源坐标，图像像素坐标 (u, v)。
    # table_pts：目标坐标，基座桌面坐标 (X, Y)。
    # cv2.RANSAC：使用随机采样一致性算法，降低离群点影响。
    # 3.0：RANSAC 重投影阈值，单位与目标坐标一致，即 mm。
    #
    # 最终 H 满足：
    # [X', Y', W']^T = H @ [u, v, 1]^T
    # X = X' / W'
    # Y = Y' / W'
    H, mask = cv2.findHomography(
        image_pts,
        table_pts,
        cv2.RANSAC,
        8.0
    )

    # 检查单应性矩阵是否计算成功。
    if H is None:
        print("ERROR: Homography computation failed")
        sys.exit(1)

    # RANSAC 返回的 mask 标记每个点是否为内点。
    # True 表示该点被认为符合当前单应性模型。
    inliers = mask.ravel().astype(bool)

    print(
        f"RANSAC inliers: {inliers.sum()}/{len(image_points)}"
    )


    # ================= 8. 计算重投影误差 =================

    # 使用求得的 H，将每个图像坐标重新映射到桌面坐标。
    # 将映射结果与 FK 提供的桌面坐标进行比较。
    errors = []

    for i in range(len(image_points)):

        # 将二维图像坐标转换为齐次坐标 [u, v, 1]。
        uv = np.array(
            [*image_points[i], 1.0]
        )

        # 通过单应性矩阵进行坐标变换。
        XY_pred = H @ uv

        # 齐次坐标归一化，得到实际二维坐标。
        XY_pred = XY_pred[:2] / XY_pred[2]

        # 计算预测坐标与 FK 坐标之间的欧氏距离。
        # 单位：mm。
        err = np.linalg.norm(
            XY_pred - table_points[i]
        )

        errors.append(err)

    errors = np.array(errors)

    # 输出所有点的平均误差和最大误差。
    print(
        f"Reprojection error: "
        f"mean={errors.mean():.1f}mm  "
        f"max={errors.max():.1f}mm"
    )


    # ================= 9. 保存单应性标定结果 =================

    # 将 H、标定点、桌面高度和重投影误差保存到 npz 文件。
    # 后续视觉抓取程序可以直接加载 H 使用。
    np.savez(
        output,
        H=H,
        image_points=image_pts,
        table_points=table_pts,
        table_z=table_z,
        reproj_error_mean=errors.mean(),
        reproj_error_max=errors.max()
    )

    print(f"\nHomography saved to: {output}")

    # 打印最终单应性矩阵。
    print(f"H =\n{H}")

    # 输出后续使用 H 的坐标转换公式。
    print(
        "\nUsage: XY = H @ [u, v, 1]; "
        "X = XY[0]/XY[2], Y = XY[1]/XY[2]"
    )


if __name__ == "__main__":
    main()
