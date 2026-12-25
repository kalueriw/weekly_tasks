#!/usr/bin/env python3
"""Week4 任务 4：消失点与相机姿态（手机拍摄的抬高前后对照图）。

输入两张实拍图:
    imgs/input/pose1_phone.jpg  原姿态  (vivo X200s, IMG_20261224_170807)
    imgs/input/pose2_phone.jpg  抬高高度+镜头上抬 (IMG_20261224_170811)

内参来源: EXIF FocalLengthIn35mmFilm = 23 mm, DigitalZoomRatio = 1.0,
          原图 3072x4096，f_px = 23 * diag / 43.2666，按 1280 宽工作分辨率等比缩放；
          cx, cy 取图像中心；畸变未单独标定（相机主摄近似）。

符号约定（与任务书一致）:
    俯仰 pitch：光轴上抬为正；消失点行号 > 主点行号（地平线落在主点下方）为正。
                pitch = atan2(vp_v - cy, fy)
    偏航 psi  ：车头相对车道方向偏左为正；光轴左偏时车道方向在光轴右侧，
                消失点落在主点右侧（vp_u - cx > 0）为正。
                psi = atan2(vp_u - cx, fx)

注：小车相机固定安装、无法改变姿态，故任务 4 的“变换相机重拍”对照使用这组手机
    抬高/镜头上抬前后图；小车相机两张不同位置图的结果见 week4_pose_car.py 与
    doc/task4_car_stats.md（作为“消失点与车辆位置无关”的补充）。
"""
import argparse
import json
import math
import os

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    from PIL import Image, ExifTags
except Exception:  # pragma: no cover
    Image = None

WORK_W = 1280
F35_DEFAULT = 23.0
FULL_DIAG_35MM = math.hypot(36.0, 24.0)  # 43.2666 mm


def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        raise RuntimeError("encode failed: " + path)
    buf.tofile(path)


def read_exif_f35(path):
    if Image is None or not os.path.exists(path):
        return None
    try:
        ex = Image.open(path).getexif()
        ifd = ex.get_ifd(0x8769)
        tags = {ExifTags.TAGS.get(k, k): v for k, v in ifd.items()}
        v = tags.get("FocalLengthIn35mmFilm")
        return float(v) if v else None
    except Exception:
        return None


def ridge_response(L, d):
    H, W = L.shape
    P = np.pad(L, ((0, 0), (d, d)), mode="edge").astype(np.int16)
    return np.clip(np.minimum(P[:, d:d + W] - P[:, :W],
                              P[:, d:d + W] - P[:, 2 * d:2 * d + W]), 0, 255).astype(np.uint8)


def extract_candidates(ridge, y0, y1, step=4, sep=45, minv=16):
    rsm = cv2.blur(ridge.astype(np.float32), (31, 5))
    pts = []
    for y in range(y0, y1, step):
        row = rsm[y].copy()
        for _ in range(8):
            x = int(row.argmax())
            v = row[x]
            if v < minv:
                break
            pts.append((float(x), float(y), float(v)))
            row[max(0, x - sep):x + sep] = 0
    return np.asarray(pts, dtype=np.float64)


def ransac_line_candidates(P, slope_lo, slope_hi, rng, tol=8.0, iters=6000, min_inliers=40):
    out = []
    n = len(P)
    if n < 10:
        return out
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        dy = P[j, 1] - P[i, 1]
        if abs(dy) < 150:
            continue
        a = (P[j, 0] - P[i, 0]) / dy
        if not (slope_lo <= a <= slope_hi):
            continue
        b = P[i, 0] - a * P[i, 1]
        res = np.abs(P[:, 0] - (a * P[:, 1] + b))
        inl = res < tol
        if inl.sum() < min_inliers:
            continue
        for _ in range(2):
            A = np.vstack([P[inl, 1], np.ones(inl.sum())]).T
            a2, b2 = np.linalg.lstsq(A, P[inl, 0], rcond=None)[0]
            res = np.abs(P[:, 0] - (a2 * P[:, 1] + b2))
            inl = res < tol
            if inl.sum() < min_inliers // 2:
                break
            a, b = a2, b2
        if inl.sum() >= min_inliers:
            w = float(P[inl, 2].sum())
            rows = P[inl, 1]
            out.append(dict(weight=w, n=int(inl.sum()), a=float(a), b=float(b),
                            row_min=float(rows.min()), row_max=float(rows.max()),
                            res_med=float(np.median(res[inl])),
                            res_max=float(res[inl].max())))
    out.sort(key=lambda c: -c["weight"])
    uniq = []
    for c in out:
        if all(abs(c["a"] - u["a"]) > 0.05 or abs(c["b"] - u["b"]) > 30 for u in uniq):
            uniq.append(c)
        if len(uniq) >= 15:
            break
    return uniq


def analyze(img_path, label, f35, seed=1):
    raw = imread_unicode(img_path)
    H0, W0 = raw.shape[:2]
    scale = WORK_W / W0
    img = cv2.resize(raw, (WORK_W, int(round(H0 * scale))), interpolation=cv2.INTER_AREA)
    H, W = img.shape[:2]
    L = cv2.cvtColor(img, cv2.COLOR_BGR2HLS)[:, :, 1]
    ridge = ridge_response(L, 40)
    P = extract_candidates(ridge, int(0.28 * H), int(0.99 * H))
    rng = np.random.default_rng(seed)
    Lc = ransac_line_candidates(P, -2.5, -0.30, rng)
    Rc = ransac_line_candidates(P, 0.30, 2.5, rng)
    best = None
    for l in Lc:
        for r in Rc:
            aL, bL, aR, bR = l["a"], l["b"], r["a"], r["b"]
            if abs(aL - aR) < 1e-6:
                continue
            yv = (bR - bL) / (aL - aR)
            xv = aL * yv + bL
            if not (200 < xv < W - 200 and 0.28 * H < yv < 0.85 * H):
                continue
            score = l["weight"] + r["weight"]
            if best is None or score > best[0]:
                best = (score, l, r, xv, yv)
    if best is None:
        raise RuntimeError(f"{label}: 未找到可行的左右车道线组合")
    _, l, r, vp_x, vp_y = best

    diag_full = math.hypot(W0, H0)
    f_full = f35 * diag_full / FULL_DIAG_35MM
    fx = fy = f_full * scale
    cx, cy = W / 2.0, H / 2.0

    pitch = math.degrees(math.atan2(vp_y - cy, fy))
    yaw = math.degrees(math.atan2(vp_x - cx, fx))
    v_dir = np.linalg.solve(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]]),
                            np.array([vp_x, vp_y, 1.0]))
    v_dir = v_dir / np.linalg.norm(v_dir)
    pitch_k = math.degrees(math.atan2(v_dir[1], v_dir[2]))
    yaw_k = math.degrees(math.atan2(v_dir[0], v_dir[2]))

    y_bottom = H - 1
    xL_b = l["a"] * y_bottom + l["b"]
    xR_b = r["a"] * y_bottom + r["b"]
    width_bottom = xR_b - xL_b
    in_frame = (0 <= xL_b <= W) and (0 <= xR_b <= W)

    vis = img.copy()
    for c, col in [(l, (0, 255, 0)), (r, (0, 255, 0))]:
        y0 = int(c["row_min"]); y1 = int(c["row_max"])
        cv2.line(vis, (int(round(c["a"] * y0 + c["b"])), y0),
                 (int(round(c["a"] * y1 + c["b"])), y1), col, 3)
        cv2.line(vis, (int(round(c["b"])), 0),
                 (int(round(c["a"] * (H - 1) + c["b"])), H - 1), (0, 200, 0), 1)
    cv2.line(vis, (0, int(round(cy))), (W, int(round(cy))), (255, 0, 0), 2)
    cv2.putText(vis, f"zero-pitch horizon row cy={cy:.1f}", (10, int(cy) - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
    cv2.line(vis, (0, int(round(vp_y))), (W, int(round(vp_y))), (0, 0, 255), 2)
    cv2.circle(vis, (int(round(vp_x)), int(round(vp_y))), 12, (0, 0, 255), -1)
    cv2.putText(vis, f"VP=({vp_x:.1f},{vp_y:.1f})", (max(10, int(vp_x) - 120), max(30, int(vp_y) - 15)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    cv2.putText(vis, f"{label}: pitch={pitch:+.2f} deg, yaw={yaw:+.2f} deg",
                (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    return dict(label=label, path=img_path, W0=W0, H0=H0, W=W, H=H,
                fx=fx, fy=fy, cx=cx, cy=cy, f35=f35,
                vp_x=float(vp_x), vp_y=float(vp_y),
                pitch=float(pitch), yaw=float(yaw),
                pitch_Kinv=float(pitch_k), yaw_Kinv=float(yaw_k),
                left=l, right=r, width_bottom=float(width_bottom),
                bottom_in_frame=bool(in_frame), vis=vis)


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    ap.add_argument("--image1", default=os.path.join(root, "imgs", "input", "pose1_phone.jpg"))
    ap.add_argument("--image2", default=os.path.join(root, "imgs", "input", "pose2_phone.jpg"))
    ap.add_argument("--out-dir", default=os.path.join(root, "imgs"))
    ap.add_argument("--docs-dir", default=os.path.join(root, "doc"))
    ap.add_argument("--f35", type=float, default=None, help="35mm 等效焦距(mm)，默认读取 EXIF")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.docs_dir, exist_ok=True)

    f35 = args.f35
    if f35 is None:
        f35 = read_exif_f35(args.image1) or F35_DEFAULT
    print(f"35mm 等效焦距 f35 = {f35} mm")

    r1 = analyze(args.image1, "pose1 (before)", f35, seed=1)
    r2 = analyze(args.image2, "pose2 (after)", f35, seed=1)
    imwrite_unicode(os.path.join(args.out_dir, "task4_pose1.png"), r1["vis"])
    imwrite_unicode(os.path.join(args.out_dir, "task4_pose2.png"), r2["vis"])

    def row(name, unit, getter):
        a, b = getter(r1), getter(r2)
        return f"| {name} | {a:.3f} {unit} | {b:.3f} {unit} | {b - a:+.3f} {unit} |"

    lines = []
    lines.append("# 任务 4 统计结果（消失点与相机姿态，手机抬高前后对照图）\n")
    lines.append(f"- 图像 1（原姿态）：`{os.path.basename(args.image1)}`，{r1['W0']}x{r1['H0']}，工作分辨率 {r1['W']}x{r1['H']}")
    lines.append(f"- 图像 2（抬高高度+镜头上抬）：`{os.path.basename(args.image2)}`，{r2['W0']}x{r2['H0']}，工作分辨率 {r2['W']}x{r2['H']}")
    lines.append(f"- 内参（EXIF 估算，{f35:.1f} mm 等效）：工作分辨率下 fx=fy={r1['fx']:.2f} px，cx={r1['cx']:.1f}，cy={r1['cy']:.1f}；主点取画面中心，畸变未单独标定")
    lines.append("- 左右车道线：对 HLS-L 做脊响应(d=40)，逐行取脊峰作候选点，RANSAC 分别拟合负斜率(左线)/正斜率(右线)直线 x = a*y + b，联合约束交点位于画面中部，取内点权重之和最大的组合\n")
    lines.append("## 符号约定\n")
    lines.append("- 俯仰 pitch：**光轴上抬为正**；消失点行号 > 主点行号（地平线落在主点下方）为正：`pitch = atan2(vp_v - cy, fy)`")
    lines.append("- 偏航 psi：**车头相对车道方向偏左为正**；消失点落在主点右侧为正：`psi = atan2(vp_u - cx, fx)`\n")
    lines.append("## 消失点与姿态估计对照表\n")
    lines.append("| 量 | 原姿态 pose1 (before) | 抬高+镜头上抬 pose2 (after) | 变化 (after−before) |")
    lines.append("|---|---:|---:|---:|")
    lines.append(row("消失点 u (列)", "px", lambda r: r["vp_x"]))
    lines.append(row("消失点 v (行)", "px", lambda r: r["vp_y"]))
    lines.append(f"| 零俯仰地平线行号 cy | {r1['cy']:.1f} px | {r2['cy']:.1f} px | 0.0 px |")
    lines.append(row("vp_v − cy", "px", lambda r: r["vp_y"] - r["cy"]))
    lines.append(f"| 俯仰角 pitch | {r1['pitch']:+.3f}° | {r2['pitch']:+.3f}° | {r2['pitch'] - r1['pitch']:+.3f}° |")
    lines.append(f"| 偏航角 psi | {r1['yaw']:+.3f}° | {r2['yaw']:+.3f}° | {r2['yaw'] - r1['yaw']:+.3f}° |")
    lines.append(f"| 俯仰（K⁻¹方向向量对照） | {r1['pitch_Kinv']:+.3f}° | {r2['pitch_Kinv']:+.3f}° | {r2['pitch_Kinv'] - r1['pitch_Kinv']:+.3f}° |")
    lines.append(f"| 偏航（K⁻¹方向向量对照） | {r1['yaw_Kinv']:+.3f}° | {r2['yaw_Kinv']:+.3f}° | {r2['yaw_Kinv'] - r1['yaw_Kinv']:+.3f}° |")
    lines.append(row("画面底边行左右线(延长线)间距", "px", lambda r: r["width_bottom"]))
    lines.append(f"| 底边处左右线是否在画面内 | {r1['bottom_in_frame']} | {r2['bottom_in_frame']} | — |")
    lines.append(row("左线斜率 a_L", "", lambda r: r["left"]["a"]))
    lines.append(row("右线斜率 a_R", "", lambda r: r["right"]["a"]))
    lines.append("\n## 直线拟合质量\n")
    lines.append("| 图像 | 左线内点数 | 右线内点数 | 左线中位/最大残差(px) | 右线中位/最大残差(px) |")
    lines.append("|---|---:|---:|---:|---:|")
    for r in (r1, r2):
        lines.append(f"| {r['label']} | {r['left']['n']} | {r['right']['n']} | "
                     f"{r['left']['res_med']:.2f} / {r['left']['res_max']:.2f} | "
                     f"{r['right']['res_med']:.2f} / {r['right']['res_max']:.2f} |")
    dp = r2["pitch"] - r1["pitch"]
    dyaw = r2["yaw"] - r1["yaw"]
    lines.append("\n## 发生变化的量与变化幅度\n")
    lines.append(f"- 消失点行号 v：{r1['vp_y']:.1f} → {r2['vp_y']:.1f} px（Δ = {r2['vp_y'] - r1['vp_y']:+.1f} px）")
    lines.append(f"- 消失点列号 u：{r1['vp_x']:.1f} → {r2['vp_x']:.1f} px（Δ = {r2['vp_x'] - r1['vp_x']:+.1f} px）")
    lines.append(f"- 俯仰角：{r1['pitch']:+.2f}° → {r2['pitch']:+.2f}°（Δ = {dp:+.2f}°，光轴上抬）")
    lines.append(f"- 偏航角：{r1['yaw']:+.2f}° → {r2['yaw']:+.2f}°（Δ = {dyaw:+.2f}°，基本不变）")
    lines.append(f"- 画面底边行左右线(延长线)间距：{r1['width_bottom']:.1f} → {r2['width_bottom']:.1f} px")
    lines.append("\n## 结论\n")
    lines.append(f"pose2 相对 pose1 相机被抬高且镜头上抬：消失点行号下移 {r2['vp_y'] - r1['vp_y']:+.1f} px，"
                 f"俯仰角由 {r1['pitch']:+.2f}° 变为 {r2['pitch']:+.2f}°（变化 {dp:+.2f}°，符合“光轴上抬为正”），"
                 f"偏航角变化仅 {dyaw:+.2f}°（基本不变），说明本次重拍主要改变了相机俯仰。"
                 "消失点位置只由相机相对车道的朝向决定，与相机横向位置无关。\n")
    lines.append("## 能否区分“相机装歪”与“车辆未摆正”\n")
    lines.append("**单帧消失点不能区分。** 消失点位置只反映相机光轴相对车道方向的夹角（俯仰、偏航之和）："
                 "相机安装偏航与车辆航向相对车道偏航在几何上完全等价，两者产生相同的消失点偏移；"
                 "俯仰同理，且单个消失点无法观测横滚(roll)。要区分需引入独立参考：车辆 IMU/里程计航向或 yaw rate、"
                 "已知的相机-车身安装外参（标定结果）、直线稳态行驶多次观测统计。"
                 "另外消失点与车辆横向位置无关，因此位置正常而横向误差 e≠0 说明车辆未摆正（或相机安装偏航存在偏差）。\n")
    lines.append("## 说明\n")
    lines.append("- 小车相机固定安装、无法改变姿态，故采用手机拍摄的抬高/镜头上抬前后图完成本项对照；同段蓝色车道的两张小车相机图对照（无姿态变化，仅车辆位置不同）见 `doc/task4_car_stats.md`。")
    lines.append("- 内参由 EXIF 35mm 等效焦距近似（f = f35 × 图像对角线像素 / 43.2666），主点取图像中心、未做畸变校正，绝对角度有百分之几的不确定度，两张图的消失点像素坐标与角度变化量是稳健的。")
    lines.append("- 输出图：`imgs/task4_pose1.png`、`imgs/task4_pose2.png`")

    md = "\n".join(lines)
    with open(os.path.join(args.docs_dir, "task4_stats.md"), "w", encoding="utf-8") as f:
        f.write(md + "\n")
    summary = {}
    for r in (r1, r2):
        summary[r["label"]] = {k: r[k] for k in
                               ["W0", "H0", "W", "H", "fx", "fy", "cx", "cy", "f35",
                                "vp_x", "vp_y", "pitch", "yaw", "pitch_Kinv", "yaw_Kinv",
                                "width_bottom", "bottom_in_frame"]}
        summary[r["label"]]["left"] = {k: r["left"][k] for k in ["a", "b", "n", "row_min", "row_max", "res_med", "res_max"]}
        summary[r["label"]]["right"] = {k: r["right"][k] for k in ["a", "b", "n", "row_min", "row_max", "res_med", "res_max"]}
    with open(os.path.join(args.docs_dir, "task4_stats.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(md)


if __name__ == "__main__":
    main()
