#!/usr/bin/env python3
"""Week4 任务 4：消失点与相机姿态（小车相机图 640x480）。

输入:
    imgs/input/pose1.png  小车相机图 1 (IMG/hash 14af56...，离桥较远，正常光照)
    imgs/input/pose2.png  小车相机图 2 (a20769...，桥下阴影处，车辆位置不同)

内参（组内参考参数，第五组参考资料 / baseline，640x480，bgr8，无畸变）:
    fx=570.64, fy=570.02, cx=329.20, cy=251.58

符号约定（与任务书一致）:
    俯仰 pitch：光轴上抬为正；消失点行号 > 主点行号（地平线落在主点下方）为正。
                pitch = atan2(vp_v - cy, fy)
    偏航 psi  ：车头相对车道方向偏左为正；消失点落在主点右侧（vp_u - cx > 0）为正。
                psi = atan2(vp_u - cx, fx)

说明：两张小车图由固定安装在车上的相机拍摄，车辆沿车道处于不同位置，
      没有“改变相机安装姿态后重拍”的对照图。两图差异用于观察消失点随车辆位置的变化，
      并在报告中如实说明。
"""
import argparse
import json
import math
import os

import cv2
import numpy as np

FX, FY, CX, CY = 570.64, 570.02, 329.20, 251.58  # 小车相机内参 (640x480)


def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        raise RuntimeError("encode failed: " + path)
    buf.tofile(path)


def extract_line_centers(img, y_top=396, y_bot=476, step=2):
    """对 L 通道平滑后逐行找白线亮带，从底部向上跟踪左右两条车道线。

    返回左右线中心点列表 [(y, x_center), ...]。
    """
    hls = cv2.cvtColor(img, cv2.COLOR_BGR2HLS)
    L = hls[:, :, 1].astype(np.float32)
    Lsm = cv2.GaussianBlur(L, (0, 0), sigmaX=4, sigmaY=1)
    H, W = L.shape
    ptsL, ptsR = [], []
    prevL = prevR = None

    def bright_segments(y, thr):
        row = Lsm[y]
        m = row > thr
        xs = np.where(m)[0]
        segs = []
        if len(xs):
            s = xs[0]; p = xs[0]
            for x in xs[1:]:
                if x - p > 6:
                    if p - s + 1 >= 4:
                        segs.append((int(s), int(p)))
                    s = x
                p = x
            if p - s + 1 >= 4:
                segs.append((int(s), int(p)))
        return [(a, b) for a, b in segs if 4 <= (b - a + 1) <= 110]

    for y in range(y_bot, y_top - 1, -step):
        row = Lsm[y]
        med = float(np.median(row))
        segs = bright_segments(y, med + 18)
        if not segs:
            continue
        # 最下方几行初始化：左线在图像左半、右线在右半，且位于车道中心两侧
        if prevL is None:
            lefts = [s for s in segs if (s[0] + s[1]) / 2 < W * 0.45]
            rights = [s for s in segs if (s[0] + s[1]) / 2 > W * 0.45]
            if not (lefts and rights):
                continue
            l = min(lefts, key=lambda s: -row[s[0]:s[1] + 1].max())
            r = max(rights, key=lambda s: row[s[0]:s[1] + 1].max())
            prevL = (l[0] + l[1]) / 2.0
            prevR = (r[0] + r[1]) / 2.0
            ptsL.append((y, prevL)); ptsR.append((y, prevR))
            continue
        # 之后在上一行位置附近找
        cL = [s for s in segs if abs((s[0] + s[1]) / 2.0 - prevL) < 45]
        cR = [s for s in segs if abs((s[0] + s[1]) / 2.0 - prevR) < 45]
        if cL:
            s = min(cL, key=lambda s: abs((s[0] + s[1]) / 2.0 - prevL))
            prevL = (s[0] + s[1]) / 2.0
            ptsL.append((y, prevL))
        if cR:
            s = min(cR, key=lambda s: abs((s[0] + s[1]) / 2.0 - prevR))
            prevR = (s[0] + s[1]) / 2.0
            ptsR.append((y, prevR))
    return ptsL, ptsR


def robust_fit(pts, tol=2.0):
    """对 x = a*y + b 做迭代最小二乘（剔除残差大的点）。"""
    P = np.asarray(pts, float)
    for _ in range(8):
        a, b = np.polyfit(P[:, 0], P[:, 1], 1)
        res = np.abs(P[:, 1] - (a * P[:, 0] + b))
        keep = res < max(tol, np.percentile(res, 75))
        if keep.sum() == len(P) or keep.sum() < 5:
            break
        P = P[keep]
    res = np.abs(P[:, 1] - (a * P[:, 0] + b))
    return float(a), float(b), int(len(P)), float(np.median(res)), float(res.max()), P


def analyze(path, label):
    img = imread_unicode(path)
    H, W = img.shape[:2]
    ptsL, ptsR = extract_line_centers(img)
    if len(ptsL) < 5 or len(ptsR) < 5:
        raise RuntimeError(f"{label}: 车道线点太少 L={len(ptsL)} R={len(ptsR)}")
    aL, bL, nL, medL, maxL, PL = robust_fit(ptsL)
    aR, bR, nR, medR, maxR, PR = robust_fit(ptsR)
    yv = (bR - bL) / (aL - aR)
    xv = aL * yv + bL
    pitch = math.degrees(math.atan2(yv - CY, FY))
    yaw = math.degrees(math.atan2(xv - CX, FX))

    # 用 K^-1 [u,v,1]^T 方向向量（与 atan2 公式代数等价，仅作一致性检查）
    Kinv = np.array([[1.0 / FX, 0, -CX / FX],
                     [0, 1.0 / FY, -CY / FY],
                     [0, 0, 1.0]])
    d = Kinv @ np.array([xv, yv, 1.0])
    d = d / np.linalg.norm(d)
    pitch_k = math.degrees(math.atan2(d[1], d[2]))
    yaw_k = math.degrees(math.atan2(d[0], d[2]))

    # 底边行左右线间距
    y_bottom = H - 1
    xL_b = aL * y_bottom + bL
    xR_b = aR * y_bottom + bR

    # 标注图
    vis = img.copy()
    for c, col in [((aL, bL, PL), (0, 255, 0)), ((aR, bR, PR), (0, 255, 0))]:
        a, b, P = c
        for (y, x) in P[::3]:
            cv2.circle(vis, (int(round(x)), int(round(y))), 2, (255, 0, 255), -1)
        y0, y1 = int(P[:, 0].min()), int(P[:, 0].max())
        cv2.line(vis, (int(round(a * y0 + b)), y0), (int(round(a * y1 + b)), y1), col, 1)
        cv2.line(vis, (int(round(b)), 0), (int(round(a * (H - 1) + b)), H - 1), (0, 180, 0), 1)
    cv2.line(vis, (0, int(round(CY))), (W - 1, int(round(CY))), (255, 0, 0), 1)
    cv2.putText(vis, f"cy={CY:.1f} (zero-pitch horizon)", (5, int(CY) - 4),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
    cv2.line(vis, (0, int(round(yv))), (W - 1, int(round(yv))), (0, 0, 255), 1)
    cv2.circle(vis, (int(round(xv)), int(round(yv))), 5, (0, 0, 255), -1)
    cv2.putText(vis, f"VP=({xv:.1f},{yv:.1f})", (max(4, int(xv) - 110), max(14, int(yv) - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
    cv2.putText(vis, f"{label}: pitch={pitch:+.2f} deg, yaw={yaw:+.2f} deg",
                (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
    return dict(label=label, W=W, H=H, vp_x=float(xv), vp_y=float(yv),
                pitch=float(pitch), yaw=float(yaw),
                pitch_k=float(pitch_k), yaw_k=float(yaw_k),
                aL=aL, bL=bL, nL=nL, medL=medL, maxL=maxL,
                aR=aR, bR=bR, nR=nR, medR=medR, maxR=maxR,
                width_bottom=float(xR_b - xL_b), vis=vis)


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    ap.add_argument("--image1", default=os.path.join(root, "imgs", "input", "pose1.png"))
    ap.add_argument("--image2", default=os.path.join(root, "imgs", "input", "pose2.png"))
    ap.add_argument("--out-dir", default=os.path.join(root, "imgs"))
    ap.add_argument("--docs-dir", default=os.path.join(root, "doc"))
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.docs_dir, exist_ok=True)

    r1 = analyze(args.image1, "pose1 (car img 1)")
    r2 = analyze(args.image2, "pose2 (car img 2)")
    imwrite_unicode(os.path.join(args.out_dir, "task4_car_pose1.png"), r1["vis"])
    imwrite_unicode(os.path.join(args.out_dir, "task4_car_pose2.png"), r2["vis"])

    lines = []
    lines.append("# 任务 4 统计结果（消失点与相机姿态，小车相机 640x480）\n")
    lines.append(f"- 图像 1：`{os.path.basename(args.image1)}`（{r1['W']}x{r1['H']}），离桥较远、正常光照")
    lines.append(f"- 图像 2：`{os.path.basename(args.image2)}`（{r2['W']}x{r2['H']}），桥下阴影处，车辆位置不同")
    lines.append(f"- 相机内参（组内参考参数，640×480，无畸变）：fx={FX}, fy={FY}, cx={CX}, cy={CY}")
    lines.append("- 车道线检测：HLS-L 通道高斯平滑后逐行找白线亮带，从底部向上跟踪左右车道线中心，"
                 "迭代最小二乘拟合 x = a·y + b，两线交点即消失点\n")
    lines.append("## 符号约定\n")
    lines.append("- 俯仰 pitch：**光轴上抬为正**；消失点行号 > 主点行号（地平线落在主点下方）为正：`pitch = atan2(vp_v - cy, fy)`")
    lines.append("- 偏航 psi：**车头相对车道方向偏左为正**；消失点落在主点右侧（vp_u - cx > 0）为正：`psi = atan2(vp_u - cx, fx)`\n")
    lines.append("## 两张图像的消失点与角度估计\n")
    lines.append("| 量 | pose1（图 1） | pose2（图 2） | 变化 (2−1) |")
    lines.append("|---|---:|---:|---:|")
    lines.append(f"| 消失点 u (列) | {r1['vp_x']:.2f} px | {r2['vp_x']:.2f} px | {r2['vp_x']-r1['vp_x']:+.2f} px |")
    lines.append(f"| 消失点 v (行) | {r1['vp_y']:.2f} px | {r2['vp_y']:.2f} px | {r2['vp_y']-r1['vp_y']:+.2f} px |")
    lines.append(f"| 零俯仰地平线行号 cy | {CY:.2f} px | {CY:.2f} px | 0.00 px |")
    lines.append(f"| vp_v − cy | {r1['vp_y']-CY:+.2f} px | {r2['vp_y']-CY:+.2f} px | {(r2['vp_y']-CY)-(r1['vp_y']-CY):+.2f} px |")
    lines.append(f"| 俯仰角 pitch | {r1['pitch']:+.2f}° | {r2['pitch']:+.2f}° | {r2['pitch']-r1['pitch']:+.2f}° |")
    lines.append(f"| 偏航角 psi | {r1['yaw']:+.2f}° | {r2['yaw']:+.2f}° | {r2['yaw']-r1['yaw']:+.2f}° |")
    lines.append(f"| 俯仰（K⁻¹ 等价写法） | {r1['pitch_k']:+.2f}° | {r2['pitch_k']:+.2f}° | {r2['pitch_k']-r1['pitch_k']:+.2f}° |")
    lines.append(f"| 偏航（K⁻¹ 等价写法） | {r1['yaw_k']:+.2f}° | {r2['yaw_k']:+.2f}° | {r2['yaw_k']-r1['yaw_k']:+.2f}° |")
    lines.append(f"| 底边行左右线间距 | {r1['width_bottom']:.1f} px | {r2['width_bottom']:.1f} px | {r2['width_bottom']-r1['width_bottom']:+.1f} px |")
    lines.append("\n## 直线拟合质量\n")
    lines.append("| 图像 | 左线点数 | 右线点数 | 左线中位/最大残差(px) | 右线中位/最大残差(px) | 左线 a | 右线 a |")
    lines.append("|---|---:|---:|---:|---:|---:|---:|")
    for r in (r1, r2):
        lines.append(f"| {r['label']} | {r['nL']} | {r['nR']} | {r['medL']:.2f} / {r['maxL']:.2f} | "
                     f"{r['medR']:.2f} / {r['maxR']:.2f} | {r['aL']:.3f} | {r['aR']:.3f} |")
    lines.append("\n## 发生变化的量与变化幅度\n")
    lines.append(f"- 消失点行号 v：{r1['vp_y']:.2f} → {r2['vp_y']:.2f} px（Δ = {r2['vp_y']-r1['vp_y']:+.2f} px）")
    lines.append(f"- 俯仰角：{r1['pitch']:+.2f}° → {r2['pitch']:+.2f}°（Δ = {r2['pitch']-r1['pitch']:+.2f}°，几乎不变）")
    lines.append(f"- 消失点列号 u：{r1['vp_x']:.2f} → {r2['vp_x']:.2f} px（Δ = {r2['vp_x']-r1['vp_x']:+.2f} px）")
    lines.append(f"- 偏航角：{r1['yaw']:+.2f}° → {r2['yaw']:+.2f}°（Δ = {r2['yaw']-r1['yaw']:+.2f}°）")
    lines.append(f"- 底边行左右线间距：{r1['width_bottom']:.1f} → {r2['width_bottom']:.1f} px（Δ = {r2['width_bottom']-r1['width_bottom']:+.1f} px）")
    lines.append("\n## 结论\n")
    lines.append(f"两张小车图由固定安装的相机在车辆沿车道行进到不同位置时拍摄：消失点行号 {r1['vp_y']:.1f} vs {r2['vp_y']:.1f} px、"
                 f"俯仰角 {r1['pitch']:+.2f}° vs {r2['pitch']:+.2f}° 基本一致，说明消失点位置只由相机相对车道的朝向（安装姿态）决定，"
                 f"与车辆沿车道的纵向位置无关；偏航角差 {r2['yaw']-r1['yaw']:+.2f}°，反映车辆/相机相对车道方向的横向朝向差异（车辆未完全对正车道或远端弯道影响），"
                 "并非相机安装姿态改变所致。"
                 "本次未提供“抬高/改变相机姿态后重拍”的小车对照图，因此无法用小车图给出抬高前后的俯仰变化量；"
                 "（若需要抬高对照，可在车停稳后垫高或调节相机俯仰，保持车辆不动补拍一张即可。）\n")
    lines.append("## 能否区分“相机装歪”与“车辆未摆正”\n")
    lines.append("**单帧消失点不能区分。** 消失点只反映相机光轴相对车道方向的夹角（俯仰、偏航之和）："
                 "相机安装偏航与车辆航向相对车道偏航在几何上完全等价；俯仰同理，且单消失点无法观测横滚(roll)。"
                 "要区分需要独立参考：车辆 IMU/里程计航向或 yaw rate、已知相机-车身安装外参、直线稳态行驶多次观测统计等。"
                 "另外消失点与车辆横向位置无关，因此位置正常而横向偏差 e≠0 说明车辆未摆正（或相机安装偏航存在偏差）。\n")
    lines.append("## 说明\n")
    lines.append("- 内参来自组内参考资料（第五组参考资料/baseline：fx=570.64, fy=570.02, cx=329.20, cy=251.58，640×480，bgr8，无畸变）。")
    lines.append("- 输出图：`imgs/task4_car_pose1.png`、`imgs/task4_car_pose2.png`（绿线=拟合车道线及延长线，蓝线=零俯仰地平线 cy，红点/红线=消失点及其行，紫点=检测到的车道线点）")

    md = "\n".join(lines)
    with open(os.path.join(args.docs_dir, "task4_car_stats.md"), "w", encoding="utf-8") as f:
        f.write(md + "\n")
    summary = {r["label"]: {k: r[k] for k in
                            ["W", "H", "vp_x", "vp_y", "pitch", "yaw", "pitch_k", "yaw_k",
                             "aL", "bL", "nL", "medL", "maxL", "aR", "bR", "nR", "medR", "maxR",
                             "width_bottom"]} for r in (r1, r2)}
    summary["intrinsics"] = dict(fx=FX, fy=FY, cx=CX, cy=CY, width=640, height=480,
                                 source="组内参考参数 (第五组参考资料/baseline)")
    with open(os.path.join(args.docs_dir, "task4_car_stats.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(md)


if __name__ == "__main__":
    main()
