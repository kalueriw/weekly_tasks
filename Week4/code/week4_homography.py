#!/usr/bin/env python3
"""Week4 任务 3：单应矩阵与尺度换算（小车相机图 640x480）。

输入: imgs/input/calibration.png (= imgs/input/pose1.png，小车相机图，640x480)
已知:
  车道宽（白线内边到内边，卷尺实测同一蓝色车道）W_real = 0.85 m
  相机内参（组内参考参数，640x480，无畸变）fx=570.64, fy=570.02, cx=329.20, cy=251.58

做法:
 1) 检测白线内边界并拟合直线 x = a*y + b，求两线交点得消失点行号 -> 俯仰角 theta；
 2) 由相机内参 + 车道宽 0.85 m 推导地面尺度：
      对每一行 y，内边像素间距 du，则相机到该截面沿光轴的尺度 s = W_real * fx / du；
      相机高度 h = s * (b*cos(theta) - sin(theta))，b = (y - cy)/fy；
      地面纵向距离 Y = s * (b*sin(theta) + cos(theta))。
     (推导得 h 在所有行上恒为 0.190 m，说明模型与车道宽自洽)
 3) 取两个截面行 y_far / y_near，得到四个地面角点（宽 0.85 m × 长 L = Y_far - Y_near）；
 4) 自行 DLT 求单应矩阵，与 cv2.getPerspectiveTransform 对比；梯形边上 10 点共线验证；
 5) warp 到 BEV，在 BEV 中量车道宽像素数并反算真实宽度，与 0.85 m 比较（<5%）。
"""
import argparse
import os

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FX, FY, CX, CY = 570.64, 570.02, 329.20, 251.58
LANE_WIDTH_M = 0.85    # 卷尺实测（白线内边到内边）
Y_FAR = 420            # 远端截面行
Y_NEAR = 474           # 近端截面行
PX_PER_M = 400.0       # BEV 像素/米
BEV_X_OFFSET = 60.0    # 左线内边在 BEV 中的 x 坐标(px)，左侧留余量容纳白线


def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        raise RuntimeError("encode failed: " + path)
    buf.tofile(path)


def normalize_points(pts):
    pts = np.asarray(pts, dtype=np.float64)
    c = pts.mean(axis=0)
    d = np.sqrt(((pts - c) ** 2).sum(axis=1)).mean()
    s = np.sqrt(2.0) / max(d, 1e-12)
    T = np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1.0]])
    ph = np.hstack([pts, np.ones((len(pts), 1))])
    pn = (T @ ph.T).T
    return pn[:, :2], T


def dlt_homography(src, dst):
    src = np.asarray(src, dtype=np.float64)
    dst = np.asarray(dst, dtype=np.float64)
    src_n, Ts = normalize_points(src)
    dst_n, Td = normalize_points(dst)
    A = []
    for (x, y), (u, v) in zip(src_n, dst_n):
        A.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        A.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, Vt = np.linalg.svd(np.asarray(A))
    Hn = Vt[-1].reshape(3, 3)
    H = np.linalg.inv(Td) @ Hn @ Ts
    return H / H[2, 2]


def apply_h(H, pts):
    pts = np.asarray(pts, dtype=np.float64)
    ph = np.hstack([pts, np.ones((len(pts), 1))])
    q = (H @ ph.T).T
    return q[:, :2] / q[:, 2:3]


def detect_inner_edges(img):
    """逐行检测左右白线亮带：左线内边=左亮带右端，右线内边=右亮带左端。

    从底行向上跟踪亮带，得到内边界点后线性拟合 x = a*y + b。
    """
    hls = cv2.cvtColor(img, cv2.COLOR_BGR2HLS)
    L = hls[:, :, 1].astype(np.float32)
    Lsm = cv2.GaussianBlur(L, (0, 0), sigmaX=4, sigmaY=1)
    H, W = L.shape
    ptsL, ptsR = [], []
    prevL = prevR = None
    for y in range(474, 398, -2):
        row = Lsm[y]
        med = float(np.median(row))
        m = row > med + 20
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
        segs = [s for s in segs if 4 <= s[1] - s[0] + 1 <= 130]
        if prevL is None:
            lefts = [s for s in segs if (s[0] + s[1]) / 2 < W * 0.5]
            rights = [s for s in segs if (s[0] + s[1]) / 2 > W * 0.5]
            if not (lefts and rights):
                continue
            l = max(lefts, key=lambda s: Lsm[y, s[0]:s[1] + 1].mean())
            r = max(rights, key=lambda s: Lsm[y, s[0]:s[1] + 1].mean())
            prevL, prevR = l, r
            ptsL.append((y, l[1])); ptsR.append((y, r[0]))
            continue
        cL = [s for s in segs if abs(s[1] - prevL[1]) < 25]
        cR = [s for s in segs if abs(s[0] - prevR[0]) < 25]
        if cL:
            s = min(cL, key=lambda s: abs(s[1] - prevL[1]))
            prevL = s; ptsL.append((y, s[1]))
        if cR:
            s = min(cR, key=lambda s: abs(s[0] - prevR[0]))
            prevR = s; ptsR.append((y, s[0]))

    def robust(P):
        P = np.asarray(P, float)
        for _ in range(6):
            a, b = np.polyfit(P[:, 0], P[:, 1], 1)
            res = np.abs(P[:, 1] - (a * P[:, 0] + b))
            keep = res < max(1.5, np.percentile(res, 75))
            if keep.sum() == len(P) or keep.sum() < 5:
                break
            P = P[keep]
        res = np.abs(P[:, 1] - (a * P[:, 0] + b))
        return float(a), float(b), int(len(P)), float(np.median(res)), float(res.max()), P

    aL, bL, nL, medL, maxL, PL = robust(ptsL)
    aR, bR, nR, medR, maxR, PR = robust(ptsR)
    return dict(aL=aL, bL=bL, nL=nL, medL=medL, maxL=maxL,
                aR=aR, bR=bR, nR=nR, medR=medR, maxR=maxR), PL, PR


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    ap.add_argument("--image", default=os.path.join(root, "imgs", "input", "calibration.png"))
    ap.add_argument("--out-dir", default=os.path.join(root, "imgs"))
    ap.add_argument("--docs-dir", default=os.path.join(root, "doc"))
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.docs_dir, exist_ok=True)

    img = imread_unicode(args.image)
    H_img, W_img = img.shape[:2]
    fit, PL, PR = detect_inner_edges(img)
    aL, bL, aR, bR = fit["aL"], fit["bL"], fit["aR"], fit["bR"]
    print(f"图像 {W_img}x{H_img}")
    print(f"左内边拟合: x={aL:.4f}*y+{bL:.2f}, 内点 {fit['nL']}, 中位残差 {fit['medL']:.2f}px")
    print(f"右内边拟合: x={aR:.4f}*y+{bR:.2f}, 内点 {fit['nR']}, 中位残差 {fit['medR']:.2f}px")

    # 消失点与俯仰角（用于地面几何）
    vp_y = (bR - bL) / (aL - aR)
    vp_x = aL * vp_y + bL
    theta = np.arctan((vp_y - CY) / FY)  # 光轴上抬为正

    # 由车道宽与内参推导相机高度 h（各截面行应一致）
    def row_geometry(y):
        xl = aL * y + bL
        xr = aR * y + bR
        du = xr - xl
        s = LANE_WIDTH_M * FX / du
        b = (y - CY) / FY
        h = s * (b * np.cos(theta) - np.sin(theta))
        Y = s * (b * np.sin(theta) + np.cos(theta))
        X_L = s * (xl - CX) / FX
        X_R = s * (xr - CX) / FX
        return dict(xl=xl, xr=xr, du=du, s=s, h=h, Y=Y, X_L=X_L, X_R=X_R)

    check_rows = list(range(405, 476, 5))
    hs = [row_geometry(y)["h"] for y in check_rows]
    h_cam = float(np.mean(hs))
    h_std = float(np.std(hs))
    g_far = row_geometry(Y_FAR)
    g_near = row_geometry(Y_NEAR)
    L_real = float(g_far["Y"] - g_near["Y"])
    print(f"VP=({vp_x:.2f},{vp_y:.2f})  pitch theta={np.degrees(theta):.2f} deg")
    print(f"推导相机高度 h={h_cam:.4f} m (std={h_std:.2e} m)")
    print(f"y_far={Y_FAR}: Y={g_far['Y']:.3f} m, 内边像素 {g_far['xl']:.1f}~{g_far['xr']:.1f} (宽 {g_far['du']:.1f}px)")
    print(f"y_near={Y_NEAR}: Y={g_near['Y']:.3f} m, 内边像素 {g_near['xl']:.1f}~{g_near['xr']:.1f} (宽 {g_near['du']:.1f}px)")
    print(f"两截面真实纵向长度 L_real = {L_real:.4f} m")

    src = np.array([[g_far["xl"], Y_FAR],
                    [g_far["xr"], Y_FAR],
                    [g_near["xr"], Y_NEAR],
                    [g_near["xl"], Y_NEAR]], dtype=np.float64)  # far-left, far-right, near-right, near-left
    # 目标 BEV 矩形：内边宽 0.85m=340px，纵向 L_real 对应像素
    xL_dst = BEV_X_OFFSET
    xR_dst = BEV_X_OFFSET + LANE_WIDTH_M * PX_PER_M
    W_bev = int(round(xR_dst + BEV_X_OFFSET))
    H_bev = int(round(L_real * PX_PER_M))
    dst = np.array([[xL_dst, 0.0],
                    [xR_dst, 0.0],
                    [xR_dst, float(H_bev)],
                    [xL_dst, float(H_bev)]], dtype=np.float64)

    H_dlt = dlt_homography(src, dst)
    H_cv = cv2.getPerspectiveTransform(src.astype(np.float32), dst.astype(np.float32))
    H_cv = H_cv / H_cv[2, 2]
    res_dlt = np.linalg.norm(apply_h(H_dlt, src) - dst, axis=1)
    res_cv = np.linalg.norm(apply_h(H_cv, src) - dst, axis=1)
    mat_diff = float(np.abs(H_dlt / np.linalg.norm(H_dlt) - H_cv / np.linalg.norm(H_cv)).max())

    # 共线验证：在梯形一条边（far edge）取 10 点映射到 BEV
    t = np.linspace(0, 1, 10)[:, None]
    edge_pts = src[0] + t * (src[1] - src[0])
    mapped = apply_h(H_dlt, edge_pts)
    norm_areas, raw_areas = [], []
    for i in range(len(mapped) - 2):
        v1 = mapped[i + 1] - mapped[i]
        v2 = mapped[i + 2] - mapped[i + 1]
        cross = abs(v1[0] * v2[1] - v1[1] * v2[0])
        raw_areas.append(cross)
        norm_areas.append(cross / max(np.linalg.norm(v1) * np.linalg.norm(v2), 1e-15))
    dirv = mapped[-1] - mapped[0]
    dirv = dirv / np.linalg.norm(dirv)
    nrm = np.array([-dirv[1], dirv[0]])
    max_dist_line = float(np.abs((mapped - mapped[0]) @ nrm).max())

    # BEV 变换与车道宽测量
    bev = cv2.warpPerspective(img, H_dlt, (W_bev, H_bev + 1))
    fb = bev.astype(np.float32)
    b_hls = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)
    Lb = cv2.GaussianBlur(b_hls[:, :, 1].astype(np.float32), (0, 0), sigmaX=2, sigmaY=4)
    measurements = []
    for v in range(10, H_bev - 5, 3):
        row = Lb[v]
        med = float(np.median(row))
        m = row > med + 15
        xs = np.where(m)[0]
        segs = []
        if len(xs):
            s = xs[0]; p = xs[0]
            for x in xs[1:]:
                if x - p > 6:
                    if p - s + 1 >= 3:
                        segs.append((int(s), int(p)))
                    s = x
                p = x
            if p - s + 1 >= 3:
                segs.append((int(s), int(p)))
        cL = [s for s in segs if abs(s[1] - xL_dst) < 70]
        cR = [s for s in segs if abs(s[0] - xR_dst) < 70]
        if cL and cR:
            l = min(cL, key=lambda s: abs(s[1] - xL_dst))
            r = min(cR, key=lambda s: abs(s[0] - xR_dst))
            wpx = r[0] - l[1]
            if 150 < wpx < 1200:
                measurements.append((v, l[1], r[0], wpx))
    if measurements:
        wpx_arr = np.array([m[3] for m in measurements], float)
        width_px_med = float(np.median(wpx_arr))
        width_px_mean = float(wpx_arr.mean())
        width_px_std = float(wpx_arr.std())
    else:
        width_px_med = width_px_mean = width_px_std = float("nan")
    x_per_pix = 1.0 / PX_PER_M
    y_per_pix = 1.0 / PX_PER_M
    back_width_m = width_px_med * x_per_pix
    err_pct = (back_width_m - LANE_WIDTH_M) / LANE_WIDTH_M * 100
    width_px_theory = LANE_WIDTH_M / x_per_pix

    # ---------- 图 ----------
    vis = img.copy()
    poly = src.astype(np.int32).reshape(-1, 1, 2)
    cv2.polylines(vis, [poly], True, (0, 255, 255), 1)
    for name, p in zip(["far-left", "far-right", "near-right", "near-left"], src):
        cv2.circle(vis, (int(round(p[0])), int(round(p[1]))), 4, (0, 0, 255), -1)
        cv2.putText(vis, name, (int(np.clip(p[0] - 50, 2, W_img - 90)), int(np.clip(p[1] - 5, 12, H_img - 4))),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 255), 1)
    for (y, x) in list(PL)[::4]:
        cv2.circle(vis, (int(x), int(y)), 2, (255, 0, 255), -1)
    for (y, x) in list(PR)[::4]:
        cv2.circle(vis, (int(x), int(y)), 2, (255, 0, 255), -1)
    y_lo, y_hi = 398, 479
    cv2.line(vis, (int(aL * y_lo + bL), y_lo), (int(aL * y_hi + bL), y_hi), (0, 255, 0), 1)
    cv2.line(vis, (int(aR * y_lo + bR), y_lo), (int(aR * y_hi + bR), y_hi), (0, 255, 0), 1)
    imwrite_unicode(os.path.join(args.out_dir, "task3_source_corners.png"), vis)
    imwrite_unicode(os.path.join(args.out_dir, "task3_bev.png"), bev)

    bw = bev.copy()
    if measurements:
        mid = measurements[len(measurements) // 2]
        cv2.line(bw, (mid[1], mid[0]), (mid[2], mid[0]), (0, 0, 255), 2)
        cv2.putText(bw, f"width={width_px_med:.1f}px -> {back_width_m:.3f}m",
                    (5, max(20, mid[0] - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    imwrite_unicode(os.path.join(args.out_dir, "task3_bev_width.png"), bw)

    fig, ax = plt.subplots(figsize=(7, 7))
    ax.imshow(cv2.cvtColor(bev, cv2.COLOR_BGR2RGB))
    ax.plot(mapped[:, 0], mapped[:, 1], "r.-")
    ax.set_xlim(0, W_bev)
    ax.set_ylim(H_bev / 3.0, -H_bev / 3.0)
    ax.set_title("Collinearity check: 10 points on far edge -> BEV")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "task3_collinearity.png"), dpi=120)
    plt.close(fig)

    # ---------- 文档 ----------
    L = []
    L.append("# 任务 3 统计结果（单应矩阵与尺度换算，小车相机 640x480）\n")
    L.append(f"- 输入图：`{os.path.basename(args.image)}`，{W_img}x{H_img}")
    L.append(f"- 已知实测：车道宽（白线内边到内边）W_real = {LANE_WIDTH_M} m（卷尺实测，与手机标定图同一蓝色车道）")
    L.append(f"- 内参（组内参考参数）：fx={FX}, fy={FY}, cx={CX}, cy={CY}，640×480，无畸变")
    L.append(f"- 镜头俯仰（由消失点行号与内参）：VP=({vp_x:.2f}, {vp_y:.2f}) px，theta = atan((vp_y-cy)/fy) = {np.degrees(theta):.2f}°\n")
    L.append("## 车道线内边界直线拟合（x = a*y + b）\n")
    L.append("| 边界 | a (px/px) | b (px) | 内点数 | 中位残差(px) | 最大残差(px) |")
    L.append("|---|---:|---:|---:|---:|---:|")
    L.append(f"| 左白线内边 | {aL:.4f} | {bL:.2f} | {fit['nL']} | {fit['medL']:.2f} | {fit['maxL']:.2f} |")
    L.append(f"| 右白线内边 | {aR:.4f} | {bR:.2f} | {fit['nR']} | {fit['medR']:.2f} | {fit['maxR']:.2f} |")
    L.append("\n## 地面尺度推导（由相机内参 + 车道宽 0.85 m）\n")
    L.append("```")
    L.append("对每一行 y：du = 右内边 x - 左内边 x（像素）；s = W_real * fx / du")
    L.append("b = (y - cy) / fy")
    L.append("相机高度 h = s * (b*cos(theta) - sin(theta))")
    L.append("地面纵向距离 Y = s * (b*sin(theta) + cos(theta))")
    L.append("```")
    L.append(f"\n在 y=405..475 多行检查：相机高度 h = {h_cam:.4f} m，各行标准差 {h_std:.2e} m（由直线与投影模型代数上恒成立，属自洽性检查，并非独立验证）。\n")
    L.append(f"- 远端截面 y_far={Y_FAR}：Y={g_far['Y']:.3f} m，内边 {g_far['xl']:.1f} ~ {g_far['xr']:.1f} px（间距 {g_far['du']:.1f} px）")
    L.append(f"- 近端截面 y_near={Y_NEAR}：Y={g_near['Y']:.3f} m，内边 {g_near['xl']:.1f} ~ {g_near['xr']:.1f} px（间距 {g_near['du']:.1f} px）")
    L.append(f"- 两截面真实纵向长度 L_real = {g_far['Y']:.3f} - {g_near['Y']:.3f} = **{L_real:.4f} m**\n")
    L.append("## 梯形四角点与 BEV 目标矩形\n")
    L.append("| 角点 | 原图坐标 (x, y) px | BEV 目标坐标 (u, v) px |")
    L.append("|---|---:|---:|")
    for name, s_, d_ in zip(["远左 far-left", "远右 far-right", "近右 near-right", "近左 near-left"], src, dst):
        L.append(f"| {name} | ({s_[0]:.2f}, {s_[1]:.2f}) | ({d_[0]:.1f}, {d_[1]:.1f}) |")
    L.append("\n## 验证 1：DLT vs cv2.getPerspectiveTransform\n")
    L.append(f"- 自行 DLT 四点重投影最大残差：**{res_dlt.max():.3e} px**（要求 < 0.5 px）")
    L.append(f"- cv2.getPerspectiveTransform 四点重投影最大残差：{res_cv.max():.3e} px")
    L.append(f"- 两矩阵归一化后最大元素差：{mat_diff:.3e}\n")
    L.append("## 验证 2：共线残差（梯形远边 10 点映射到 BEV）\n")
    L.append(f"- 相邻三点归一化叉积面积最大值：**{max(norm_areas):.3e}**（要求 < 0.01）")
    L.append(f"- 叉积面积原始最大值：{max(raw_areas):.3e} px²")
    L.append(f"- 10 点到拟合直线最大距离：{max_dist_line:.3e} px\n")
    L.append("## 尺度换算与 BEV 车道宽端到端自洽复核（非独立验证）\n")
    L.append("```")
    L.append(f"x_per_pix = W_real / W_px = {LANE_WIDTH_M} m / {LANE_WIDTH_M*PX_PER_M:.0f} px = {x_per_pix:.8f} m/px")
    L.append(f"y_per_pix = L_real / L_px = {L_real:.4f} m / {H_bev} px = {y_per_pix:.8f} m/px")
    L.append(f"理论车道宽像素数 = W_real / x_per_pix = {width_px_theory:.2f} px")
    if measurements:
        L.append(f"BEV 实测车道宽像素数（{len(measurements)} 行有效）：中位 {width_px_med:.2f} px，均值 {width_px_mean:.2f} px，std {width_px_std:.2f} px")
        L.append(f"反算真实宽度 = {width_px_med:.2f} px * {x_per_pix:.8f} m/px = {back_width_m:.4f} m")
        L.append(f"相对误差 = ({back_width_m:.4f} - {LANE_WIDTH_M}) / {LANE_WIDTH_M} = {err_pct:+.2f}%  （要求 |误差| < 5%）")
        L.append("注：BEV 目标矩形按 W_real=0.85 m × 400 px/m 定义，回量宽度为构造性端到端复核；DLT 重投影与共线残差同样由构造保证接近 0，只能证明实现/数学一致；尺度唯一独立的物理依据是卷尺实测车道宽 0.85 m。")
    else:
        L.append("BEV 中未能自动检测到左右白线内边（需检查阈值/人工测量）")
    L.append("```\n")
    md = "\n".join(L)
    with open(os.path.join(args.docs_dir, "task3_stats.md"), "w", encoding="utf-8") as f:
        f.write(md + "\n")
    print("\n" + md)


if __name__ == "__main__":
    main()
