import numpy as np
import cv2
import glob
from pathlib import Path

# ================= 配置参数 =================
CHESSBOARD_SIZE = (9, 6)  # 棋盘格内角点数(列数, 行数)，不是方格数
SQUARE_SIZE = 27.0        # 每个方格的物理尺寸(毫米)，不影响 mtx，只影响 tvec 单位
IMAGES_PATH = 'D:/ESP32-S3/2-esp_project/6-6DOF_arm/python_code/calibration/cameras_initial/*.jpg'
OUTPUT_PATH = r'D:\ESP32-S3\2-esp_project\6-6DOF_arm\python_code\detection/camera_calib_params.npz'

SHOW_IMAGES = False       # 是否弹窗逐张显示角点检测结果(无显示器环境请设 False)

# ================= 标定策略 =================
# A：默认五参数(标准)
flags_A = 0

# B：固定 k3 = 0(只在 k3 异常大时使用)
flags_B = cv2.CALIB_FIX_K3

# C：固定 k2 = 0, k3 = 0(极端情况)
flags_C = (
    cv2.CALIB_FIX_K2 |
    cv2.CALIB_FIX_K3
)
CALIB_FLAGS = flags_A     # 默认使用标准五参数标定

# ================= 质量检查阈值 =================
CY_WARN_FRAC = 0.05       # 主点偏移 > 短边*此值 -> 告警
CY_FAIL_FRAC = 0.10       # 主点偏移 > 短边*此值 -> 不合格
DIST_K1_WARN = 0.5        # |k1| 超过此值 -> 告警
DIST_K2_WARN = 1.5        # |k2| 超过此值 -> 告警(覆盖好时允许较大值)
DIST_K3_WARN = 2.0        # |k3| 超过此值 -> 告警(覆盖好时允许较大值)
FOCAL_RATIO_WARN = 0.05   # |fx-fy|/fx 超过此值 -> 告警
REPROJ_WARN = 0.5         # 平均重投影误差(px) 超过此值 -> 告警
REPROJ_FAIL = 1.0         # 平均重投影误差(px) 超过此值 -> 不合格
COVER_EDGE_FRAC = 0.15    # 角点至少要接近图像边缘到这个比例以内才算"覆盖到边缘"
MIN_GRID_CELLS = 7        # 3x3 网格中至少被角点覆盖的格子数(<=9)


def _status(name, ok, detail):
    """打印一条带 PASS/FAIL 的检查结果。ok: None=提示, True=通过, False=不通过"""
    if ok is None:
        tag = "  ·"
    elif ok:
        tag = "[OK]"
    else:
        tag = "[!!]"
    print(f"  {tag} {name}: {detail}")
    return ok is not False


# ================= 1. 生成棋盘格三维角点 =================
def create_object_points(pattern_size, square_size):
    cols, rows = pattern_size
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    objp *= square_size
    return objp


# ================= 2. 检测角点(带近拍子模式回退) =================

def _build_sub_objp(objp, cols, rows, col_offset, row_offset):
    """从完整 objp (9x6) 中取出子区域的 3D 坐标。col_offset/row_offset 为起始列/行索引。"""
    sub = np.zeros((cols * rows, 3), np.float32)
    for r in range(rows):
        for c in range(cols):
            sub[r * cols + c] = objp[(r + row_offset) * CHESSBOARD_SIZE[0] + (c + col_offset)]
    return sub


def _detect_with_fallback(gray, criteria):
    """
    先尝试全模式 (9,6), 失败则回退到 (8,6) 或 (9,5)。
    返回 (corners_Nx2, objp_sub, tag) 或 (None, None, None)。
       tag = 'full' | 'partial-8x6-left' | 'partial-8x6-right' | 'partial-9x5-top' | 'partial-9x5-bottom'
    """
    full = CHESSBOARD_SIZE

    # 1) 全模式
    ret, c = cv2.findChessboardCorners(
        gray, full,
        cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK,
    )
    if ret:
        c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), criteria).reshape(-1, 2)
        return c, None, "full"

    # 2) 回退: 缺一列 (8x6)
    for sub, offset, tag in [((8, 6), 0, "partial-8x6-left"), ((8, 6), 1, "partial-8x6-right")]:
        ret, c = cv2.findChessboardCorners(
            gray, sub,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK,
        )
        if ret:
            c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), criteria).reshape(-1, 2)
            xc = c[:, 0].mean()
            valid = False
            if tag.endswith("left") and xc < gray.shape[1] / 2:
                valid = True  # 角点偏左 -> 缺右列 -> 用 cols 0-7
            elif tag.endswith("right") and xc > gray.shape[1] / 2:
                valid = True  # 角点偏右 -> 缺左列 -> 用 cols 1-8
            if valid:
                return c, offset, tag

    # 3) 回退: 缺一行 (9x5)
    for sub, offset, tag in [((9, 5), 0, "partial-9x5-top"), ((9, 5), 1, "partial-9x5-bottom")]:
        ret, c = cv2.findChessboardCorners(
            gray, sub,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK,
        )
        if ret:
            c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), criteria).reshape(-1, 2)
            yc = c[:, 1].mean()
            valid = False
            if tag.endswith("top") and yc < gray.shape[0] / 2:
                valid = True  # 角点偏上 -> 缺下行 -> 用 rows 0-4
            elif tag.endswith("bottom") and yc > gray.shape[0] / 2:
                valid = True  # 角点偏下 -> 缺上行 -> 用 rows 1-5
            if valid:
                return c, offset, tag

    return None, None, None


def detect_corners(images, full_objp, criteria):
    objpoints, imgpoints = [], []
    meta = []          # 每张图的 bbox / 质心 / 文件名
    img_shape = None

    for fname in sorted(images):
        img = cv2.imread(fname)
        if img is None:
            print(f"[-] 图片读取失败: {fname}")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if img_shape is None:
            img_shape = gray.shape[::-1]  # (宽, 高)

        c, offset, tag = _detect_with_fallback(gray, criteria)
        if c is None:
            print(f"[-] 未检测到角点: {Path(fname).name}")
            continue

        # 构建该图对应的 3D 角点
        if tag == "full":
            objp_img = full_objp
        elif tag in ("partial-8x6-left", "partial-8x6-right"):
            objp_img = _build_sub_objp(full_objp, 8, 6,
                                        col_offset=offset, row_offset=0)
        elif tag in ("partial-9x5-top", "partial-9x5-bottom"):
            objp_img = _build_sub_objp(full_objp, 9, 5,
                                        col_offset=0, row_offset=offset)
        else:
            continue

        objpoints.append(objp_img)
        imgpoints.append(c.reshape(-1, 1, 2))
        hint = f" [{tag}]" if tag != "full" else ""
        print(f"[+] {Path(fname).name}{hint}")

        meta.append({
            "name": Path(fname).name,
            "bbox": (c[:, 0].min(), c[:, 1].min(),
                     c[:, 0].max(), c[:, 1].max()),
            "centroid": (c[:, 0].mean(), c[:, 1].mean()),
        })

        if SHOW_IMAGES:
            cv2.drawChessboardCorners(img, CHESSBOARD_SIZE,
                                      c.reshape(-1, 1, 2), tag == "full")
            cv2.imshow('Chessboard Detection', img)
            cv2.waitKey(100)

    if SHOW_IMAGES:
        cv2.destroyAllWindows()
    return objpoints, imgpoints, meta, img_shape


# ================= 3. 各项质量检查 =================
def check_principal_point(mtx, img_shape):
    W, H = img_shape
    cx, cy = mtx[0, 2], mtx[1, 2]
    ox, oy = abs(cx - W / 2), abs(cy - H / 2)
    short = min(W, H)
    ok = ox <= CY_WARN_FRAC * short and oy <= CY_WARN_FRAC * short
    fail = ox > CY_FAIL_FRAC * short or oy > CY_FAIL_FRAC * short
    detail = f"cx={cx:.1f}(中心{W/2:.0f}, 偏{ox:.1f}px)  cy={cy:.1f}(中心{H/2:.0f}, 偏{oy:.1f}px)"
    _status("主点位置", None if fail else ok,
            detail + ("  <- 主点严重偏离, 标定退化" if fail else
                      ("  <- 主点略偏, 建议补拍覆盖边缘的图" if not ok else "")))
    return not fail


def check_distortion(dist, meta=None):
    # OpenCV dist 系数顺序: [k1, k2, p1, p2, k3]
    d = dist.ravel()
    k1, k2, k3 = d[0], d[1], d[4] if len(d) > 4 else 0.0

    # 覆盖好时允许更大的 k2/k3(不是过拟合, 是镜头本身畸变大)
    ok_k1 = abs(k1) <= DIST_K1_WARN
    ok_k2 = abs(k2) <= DIST_K2_WARN
    ok_k3 = abs(k3) <= DIST_K3_WARN
    ok = ok_k1 and ok_k2 and ok_k3

    detail = f"k1={k1:.3f} k2={k2:.3f} k3={k3:.3f}"
    issues = []
    if not ok_k1: issues.append(f"k1={k1:.3f} 偏大")
    if not ok_k2: issues.append(f"k2={k2:.3f} 偏大")
    if not ok_k3: issues.append(f"k3={k3:.3f} 偏大")

    _status("畸变系数", ok,
            detail + (f"  <- {'; '.join(issues)}" if issues else ""))
    return ok


def check_focal_ratio(mtx):
    fx, fy = mtx[0, 0], mtx[1, 1]
    ratio = abs(fx - fy) / fx
    ok = ratio <= FOCAL_RATIO_WARN
    detail = f"fx={fx:.1f} fy={fy:.1f} (差异 {ratio*100:.1f}%)"
    _status("焦距一致性", ok,
            detail + ("  <- fx/fy 差异过大, 可疑" if not ok else ""))
    return ok


def check_coverage(meta, img_shape):
    W, H = img_shape
    xs = [m["bbox"][0] for m in meta] + [m["bbox"][2] for m in meta]
    ys = [m["bbox"][1] for m in meta] + [m["bbox"][3] for m in meta]
    x_min, x_max, y_min, y_max = min(xs), max(xs), min(ys), max(ys)

    # 3x3 网格覆盖
    grid = np.zeros((3, 3), dtype=bool)
    for m in meta:
        for (gx, gy) in [(m["bbox"][0], m["bbox"][1]), (m["bbox"][2], m["bbox"][3]),
                         (m["centroid"][0], m["centroid"][1])]:
            gi = min(2, int(gx / W * 3))
            gj = min(2, int(gy / H * 3))
            grid[gj, gi] = True
    cells = int(grid.sum())

    # 是否覆盖到上下边缘 / 左右边缘
    reach_top = y_min <= COVER_EDGE_FRAC * H
    reach_bot = y_max >= (1 - COVER_EDGE_FRAC) * H
    reach_left = x_min <= COVER_EDGE_FRAC * W
    reach_right = x_max >= (1 - COVER_EDGE_FRAC) * W

    print(f"  角点像素覆盖范围: x[{x_min:.0f},{x_max:.0f}]  y[{y_min:.0f},{y_max:.0f}] (图 {W}x{H})")
    _status("上下边缘覆盖", reach_top and reach_bot,
            f"上边缘{'✓' if reach_top else '✗'}  下边缘{'✓' if reach_bot else '✗'}")
    _status("左右边缘覆盖", reach_left and reach_right,
            f"左边缘{'✓' if reach_left else '✗'}  右边缘{'✓' if reach_right else '✗'}")
    _status("3x3 网格覆盖", cells >= MIN_GRID_CELLS,
            f"{cells}/9 个格子被覆盖")

    # 距离(尺度)变化检查：棋盘在画面中的大小是否变化明显
    areas = [(m["bbox"][2] - m["bbox"][0]) * (m["bbox"][3] - m["bbox"][1]) for m in meta]
    if areas:
        area_ratio = max(areas) / (min(areas) + 1e-9)
        _status("距离(尺度)变化", area_ratio >= 1.8,
                f"棋盘面积 最大/最小 = {area_ratio:.1f}  (建议 >= 1.8, 即近远都要拍)")
    return reach_top and reach_bot and reach_left and reach_right and cells >= MIN_GRID_CELLS


def check_reprojection(objpoints, imgpoints, rvecs, tvecs, mtx, dist, meta):
    per_img = []
    for i in range(len(objpoints)):
        prj, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
        e = np.sqrt(np.mean((prj.reshape(-1, 2) - imgpoints[i].reshape(-1, 2)) ** 2))
        per_img.append(e)

    mean = float(np.mean(per_img))
    ok = mean <= REPROJ_WARN
    fail = mean > REPROJ_FAIL
    _status("平均重投影误差", None if fail else ok,
            f"{mean:.3f} px  (告警>{REPROJ_WARN}, 不合格>{REPROJ_FAIL})")

    # 找出离群图
    outliers = [meta[i]["name"] for i, e in enumerate(per_img)
                if e > max(2 * mean, REPROJ_FAIL)]
    if outliers:
        _status("重投影离群图", False, f"建议删除: {outliers}")
    return not fail and not outliers


# ================= 4. 主流程 =================
def calibrate_camera():
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    objp = create_object_points(CHESSBOARD_SIZE, SQUARE_SIZE)

    images = glob.glob(IMAGES_PATH)
    if not images:
        print(f"[-] 未找到标定图片，请检查路径: {IMAGES_PATH}")
        return

    print(f"[+] 找到 {len(images)} 张图片，开始检测角点...")
    objpoints, imgpoints, meta, img_shape = detect_corners(images, objp, criteria)
    print(f"[+] 有效图片: {len(objpoints)}/{len(images)}")

    if len(objpoints) < 10:
        print("[-] 有效图片不足 10 张，无法可靠标定。请补拍(建议 20 张以上)。")
        return

    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, img_shape, None, None, flags=CALIB_FLAGS
    )

    print("\n================ 相机标定结果 ================")
    print(f"标定返回: {ret}")
    print(f"内参矩阵 mtx:\n{mtx}")
    print(f"畸变系数 dist: {dist.ravel()}")

    print("\n================ 质量检查 ================")
    c1 = check_principal_point(mtx, img_shape)
    c2 = check_distortion(dist)
    c3 = check_focal_ratio(mtx)
    c4 = check_coverage(meta, img_shape)
    c5 = check_reprojection(objpoints, imgpoints, rvecs, tvecs, mtx, dist, meta)

    print("\n================ 结论 ================")
    all_pass = c1 and c2 and c3 and c4 and c5
    if all_pass:
        print("[PASS] 标定质量良好，可以用于手眼标定。")
    else:
        print("[WARN] 存在未通过的检查项，建议按上面 [!!] 提示补拍/重拍后重新标定。")
        print("       特别是: 主点偏离、k2/k3 过大、棋盘未覆盖全画幅，都会导致手眼标定明显变差。")

    np.savez(OUTPUT_PATH, mtx=mtx, dist=dist, rvecs=rvecs, tvecs=tvecs)
    print(f"\n[+] 标定参数已保存至: {OUTPUT_PATH}")


if __name__ == "__main__":
    calibrate_camera()
