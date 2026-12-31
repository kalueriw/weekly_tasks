#!/usr/bin/env python3
"""Week5 任务 1：车道线检测与跟踪管线（七环节，可独立调用/可视化）。

七环节：① 透视(BEV) ② 掩膜(脊响应) ③ 逐行搜索 ④ 拟合(二次) ⑤ 质量判定
        ⑥ 米制换算(e, psi) ⑦ 时序跟踪(指数平滑)

几何标定（由 Week5 素材 seq30/frame_00 自标定，见 docs 报告）：
  - 相机内参沿用组内参考参数 fx,fy,cx,cy（640x480）
  - 由消失点求俯仰 theta=5.553°；由卷尺车道宽 0.85 m + 白线内边求相机高度 h=0.1975 m
  - BEV: 640x480，x_per_pix=y_per_pix=0.005 m/px（200 px/m，覆盖宽 3.2 m、纵深 2.4 m）
  - 第 479 行（底边）为车辆参考/测量行，对应地面纵向距离 Y_BOT=1.20 m
  - 车道宽 0.85 m 在 BEV 中名义 170 px（内边到内边），实测底行 165 px = 0.825 m（-2.94%）
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---------------- 几何与尺度常量 ----------------
FX, FY, CX, CY = 570.64, 570.02, 329.20, 251.58   # 组内参考内参
THETA = np.radians(5.553)      # 俯仰角（消失点行 307.0）
H_CAM = 0.1975                 # 相机高度 m（由车道宽 0.85 m 与内边标定）
W_BEV, H_BEV = 640, 480
X_PER_PIX = 0.005              # m/px (200 px/m)
Y_PER_PIX = 0.005              # m/px
Y_BOT = 1.20                   # BEV 底行(479)对应的地面纵向距离 m
V_REF = 479                    # 车辆参考 / 测量行（底行）
LANE_WIDTH_M = 0.85
LANE_WIDTH_PX = LANE_WIDTH_M / X_PER_PIX   # 170 px
L_AXLE_TO_MEAS = 1.8           # 测量点在车轴前 L，m

# 掩膜默认参数（工作点由任务 4 的 d 扫描确定）
D_DEFAULT = 14                 # 脊响应比较距离（线宽量级，px）
THR_DEFAULT = 15               # 脊响应阈值（由任务 4 的跨光照对比与阈值扫描确定）
OPEN_K = (3, 3)
CLOSE_K = (3, 7)

# 质量判定门限（由 30 帧停正序列实测统计并留裕量确定，见 week5_accept30.py 与报告 2.1）
QUALITY_DEFAULT = dict(
    min_rows=80,           # 有效点行数下限（支撑度）
    min_longest_run=60,    # 最长连续检出段下限
    max_rmse=2.5,          # 拟合残差 RMSE 上限（px）
    max_curv=0.004,        # 二次项 |a| 上限（px / row^2）
    max_offset_m=1.10,     # |e| 上限（m）
    min_support_ratio=0.25,
)


# ---------------- 基础 IO ----------------
def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        raise RuntimeError("encode failed: " + path)
    buf.tofile(path)


# ---------------- ① 透视：BEV ----------------
def ground_to_img(X, Y):
    """地面坐标 (X 右为正, Y 前为正, m) -> 原图像素 (u,v)。小孔相机 + 俯仰。"""
    st, sn = np.sin(THETA), np.cos(THETA)
    s = -H_CAM * st + Y * sn
    P = H_CAM * sn + Y * st
    b = P / s
    return np.stack([CX + FX * X / s, CY + FY * b], -1)


def bev_to_ground(u, v):
    X = (u - W_BEV / 2.0) * X_PER_PIX
    Y = Y_BOT + (V_REF - v) * Y_PER_PIX
    return X, Y


def build_homography():
    """BEV 四角 -> 原图四点，返回 (H_src2bev, src_pts, dst_pts)。"""
    dst = np.array([[0, 0], [W_BEV - 1, 0], [W_BEV - 1, H_BEV - 1], [0, H_BEV - 1]], float)
    g = np.array([bev_to_ground(u, v) for u, v in dst])
    src = ground_to_img(g[:, 0], g[:, 1])
    H = cv2.getPerspectiveTransform(src.astype(np.float32), dst.astype(np.float32))
    return H, src, dst


H_BEV_MAT, SRC_CORNERS, DST_CORNERS = build_homography()


def to_bev(img, H=None):
    if H is None:
        H = H_BEV_MAT
    return cv2.warpPerspective(img, H, (W_BEV, H_BEV))


def bevv_valid_mask(shape=(480, 640), H=None):
    if H is None:
        H = H_BEV_MAT
    ones = np.full(shape, 255, np.uint8)
    return cv2.warpPerspective(ones, H, (W_BEV, H_BEV)) > 0


# ---------------- ② 掩膜：脊响应 ----------------
def ridge_response(L, d=D_DEFAULT):
    """横向脊响应 r(x)=2L(x)-L(x-d)-L(x+d)。
    亮线比两侧亮时为正；对乘性光照变化较鲁棒。输入先转 float/int16 防 uint8 溢出。"""
    L = np.asarray(L, dtype=np.float32)
    r = 2.0 * L - np.roll(L, d, axis=1) - np.roll(L, -d, axis=1)
    r[:, :d] = 0
    r[:, -d:] = 0
    return r


def preprocess_bev(bev, valid):
    """取 HLS 的 L 通道；纵向平滑压路面颗粒噪声（横向保留线边缘）。"""
    hls = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)
    L = hls[:, :, 1].astype(np.float32)
    Ls = cv2.GaussianBlur(L, (0, 0), sigmaX=0.8, sigmaY=3.0)
    Ls[~valid] = 0
    return Ls


def make_mask(bev, valid=None, d=D_DEFAULT, thr=THR_DEFAULT,
              open_k=OPEN_K, close_k=CLOSE_K, return_response=False):
    """脊响应 + 阈值 + 形态学开闭，得到 BEV 掩膜。返回 (mask uint8 | dict)。"""
    if valid is None:
        valid = bevv_valid_mask(bev.shape[:2])
    Ls = preprocess_bev(bev, valid)
    r = ridge_response(Ls, d)
    # 去掉黑边(warp 外区域)造成的边界伪响应：valid 横向腐蚀 d+2
    k_er = np.ones((1, 2 * d + 5), np.uint8)
    v_er = cv2.erode(valid.astype(np.uint8), k_er)
    r[v_er == 0] = 0
    m = (r > thr).astype(np.uint8)
    if open_k is not None:
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones(open_k[::-1], np.uint8))
    if close_k is not None:
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones(close_k[::-1], np.uint8))
    m[~valid] = 0
    if return_response:
        return dict(mask=m, ridge=r, L=Ls, valid=valid, d=d, thr=thr)
    return m


# ---------------- ③ 逐行搜索 ----------------
def find_segments(row_mask, min_len=6, gap=3):
    xs = np.where(row_mask)[0]
    segs = []
    if len(xs) == 0:
        return segs
    s = p = int(xs[0])
    for x in xs[1:]:
        x = int(x)
        if x - p > gap:
            if p - s + 1 >= min_len:
                segs.append((s, p))
            s = x
        p = x
    if p - s + 1 >= min_len:
        segs.append((s, p))
    return segs


def _seg_c(seg):
    return 0.5 * (seg[0] + seg[1])


def row_search(mask, valid=None, lane_width_px=LANE_WIDTH_PX,
               seed_row=V_REF, half_w=None, min_len=8,
               max_seed_scan=25, max_miss=35, v_top=15):
    """自下而上逐行搜索。返回 dict(left, right, valid_rows, seed_row, half_w, searched)。"""
    if valid is None:
        valid = mask.astype(bool)
    if half_w is None:
        half_w = lane_width_px / 4.0          # 车道像素宽 1/5~1/4
    lane_center_sep = lane_width_px + 0.11 / X_PER_PIX   # 线中心间距 ≈ 内宽+线宽(0.11m)
    seed = None
    for v in range(seed_row, max(-1, seed_row - max_seed_scan) - 1, -1):
        segs = find_segments(mask[v], min_len=min_len)
        segs = [s for s in segs if valid[v, s[0]:s[1] + 1].mean() > 0.5]
        best = None
        for i in range(len(segs)):
            for j in range(i + 1, len(segs)):
                cl, cr = _seg_c(segs[i]), _seg_c(segs[j])
                sep = cr - cl
                if 0.82 * lane_center_sep <= sep <= 1.25 * lane_center_sep:
                    cost = abs(sep - lane_center_sep)
                    if best is None or cost < best[0]:
                        best = (cost, v, segs[i], segs[j])
        if best is not None:
            seed = best
            break
    if seed is None:
        return dict(left=[], right=[], seed=None, half_w=half_w, searched=0,
                    lane_center_sep=lane_center_sep)
    _, v_seed, segL, segR = seed
    left = [(v_seed, _seg_c(segL), segL)]
    right = [(v_seed, _seg_c(segR), segR)]
    cL, cR = _seg_c(segL), _seg_c(segR)
    slopeL = slopeR = 0.0
    miss = 0
    searched = 1
    for v in range(v_seed - 1, v_top - 1, -1):
        searched += 1
        segs = find_segments(mask[v], min_len=max(4, min_len - 3))
        if not segs:
            miss += 1
            if miss > max_miss:
                break
            cL += slopeL; cR += slopeR
            continue
        pL, pR = cL + slopeL, cR + slopeR
        candL = [s for s in segs if abs(_seg_c(s) - pL) <= half_w]
        candR = [s for s in segs if abs(_seg_c(s) - pR) <= half_w]
        okL = bool(candL); okR = bool(candR)
        if okL:
            sL = min(candL, key=lambda s: abs(_seg_c(s) - pL))
            newL = _seg_c(sL)
            slopeL = 0.7 * slopeL + 0.3 * (newL - cL)
            cL = newL
            left.append((v, newL, sL))
        if okR:
            sR = min(candR, key=lambda s: abs(_seg_c(s) - pR))
            newR = _seg_c(sR)
            slopeR = 0.7 * slopeR + 0.3 * (newR - cR)
            cR = newR
            right.append((v, newR, sR))
        if okL and okR:
            miss = 0
        else:
            miss += 1
            if miss > max_miss:
                break
            if not okL: cL += slopeL
            if not okR: cR += slopeR
    return dict(left=left, right=right, seed=(v_seed, segL, segR),
                half_w=half_w, searched=searched, lane_center_sep=lane_center_sep)


# ---------------- ④ 拟合 ----------------
def robust_polyfit(v, x, deg=2, thresh=3.0, iters=8):
    v = np.asarray(v, float); x = np.asarray(x, float)
    if len(v) < deg + 2:
        return None
    keep = np.ones(len(v), bool)
    coef = np.polyfit(v, x, deg)
    for _ in range(iters):
        res = x - np.polyval(coef, v)
        mad = np.median(np.abs(res[keep])) if keep.sum() else 0
        t = max(thresh, 2.5 * 1.4826 * mad)
        nk = np.abs(res) <= t
        if nk.sum() < deg + 2 or (nk == keep).all():
            break
        keep = nk
        coef = np.polyfit(v[keep], x[keep], deg)
    res = x - np.polyval(coef, v)
    keep = np.abs(res) <= max(thresh, 2.5 * 1.4826 * np.median(np.abs(res)))
    if keep.sum() >= deg + 2:
        coef = np.polyfit(v[keep], x[keep], deg)
        res = x - np.polyval(coef, v)
    return dict(coef=coef, keep=keep, rmse=float(np.sqrt(np.mean(res[keep] ** 2))) if keep.any() else np.inf,
                n=int(keep.sum()))


def fit_lanes(search, v_ref=V_REF, deg=2):
    """拟合左右线（x(v) 二次）与中心线（(xL+xR)/2 二次）。"""
    if len(search["left"]) == 0 or len(search["right"]) == 0:
        return None
    # 同一行同时有左右线的行取中心；左右分别拟合
    dL = {int(v): x for v, x, _ in search["left"]}
    dR = {int(v): x for v, x, _ in search["right"]}
    common = sorted(set(dL) & set(dR))
    if len(common) < 5:
        return None
    vc = np.array(common, float)
    xc = np.array([0.5 * (dL[v] + dR[v]) for v in common], float)
    fitL = robust_polyfit([v for v, _, _ in search["left"]], [x for _, x, _ in search["left"]], deg)
    fitR = robust_polyfit([v for v, _, _ in search["right"]], [x for _, x, _ in search["right"]], deg)
    fitC = robust_polyfit(vc, xc, deg)
    if fitL is None or fitR is None or fitC is None:
        return None
    return dict(fitL=fitL, fitR=fitR, fitC=fitC, v_common=vc,
                vlo=int(vc.min()), vhi=int(vc.max()), n_common=len(common))


# ---------------- ⑥ 米制换算 ----------------
def metric_from_fit(fit, v_ref=V_REF):
    coef = fit["fitC"]["coef"]                 # x_c(v) = a v^2 + b v + c
    a, b, c = (coef[0], coef[1], coef[2]) if len(coef) == 3 else (0.0, coef[0], coef[1])
    x_c = float(np.polyval(coef, v_ref))
    e = (x_c - W_BEV / 2.0) * X_PER_PIX        # 左偏为正
    dxdv = 2 * a * v_ref + b                   # px / row
    dX_dY = -dxdv * X_PER_PIX / Y_PER_PIX      # 前进方向
    psi = float(np.arctan(dX_dY))              # 左偏为正, rad
    return dict(x_c=x_c, e=e, psi=psi, psi_deg=float(np.degrees(psi)),
                curvature_px=float(2 * a))


# ---------------- ⑤ 质量判定 ----------------
def quality_check(search, fit, metric, valid, q=QUALITY_DEFAULT):
    """返回 (ok, reason)。reason ∈ {no_line, too_few_points, bad_fit, offset}。"""
    if search is None or search["seed"] is None or fit is None:
        return False, "no_line"
    dc = fit["v_common"]
    # 最长连续检出段（同时有左右点的行）
    diffs = np.diff(dc)
    runs = np.split(dc, np.where(diffs > 1)[0] + 1)
    longest = int(max(len(r) for r in runs)) if len(runs) else 0
    support_ratio = len(dc) / max(int(search["searched"]), 1)
    if len(dc) < q["min_rows"] or longest < q["min_longest_run"] or support_ratio < q["min_support_ratio"]:
        return False, "too_few_points"
    rmse = max(fit["fitL"]["rmse"], fit["fitR"]["rmse"], fit["fitC"]["rmse"])
    curv = abs(metric["curvature_px"])
    if (not np.isfinite(rmse)) or rmse > q["max_rmse"] or curv > q["max_curv"]:
        return False, "bad_fit"
    if abs(metric["e"]) > q["max_offset_m"]:
        return False, "offset"
    return True, "ok"


# ---------------- ⑦ 时序跟踪 ----------------
class LaneTracker:
    """一阶指数平滑 + 失效保持。alpha = 1 - exp(-2*pi*fc*dt)。"""
    def __init__(self, fc=1.0, dt=0.1, max_hold=10):
        self.fc, self.dt, self.max_hold = fc, dt, max_hold
        self.alpha = 1.0 - np.exp(-2.0 * np.pi * fc * dt)
        self.e = None
        self.psi = None
        self.hold = 0

    def update(self, ok, e=None, psi=None):
        if ok and e is not None:
            if self.e is None:
                self.e, self.psi = e, psi
            else:
                self.e = self.e + self.alpha * (e - self.e)
                self.psi = self.psi + self.alpha * (psi - self.psi)
            self.hold = 0
            return True, self.e, self.psi
        self.hold += 1
        if self.hold <= self.max_hold and self.e is not None:
            return True, self.e, self.psi   # 失效保持
        return False, None, None


# ---------------- 总入口 ----------------
def detect_bev(bev, valid=None, d=D_DEFAULT, thr=THR_DEFAULT, deg=2,
               quality=None, params=None):
    """对 BEV 图执行 ②~⑥，返回结果 dict（含失败原因字符串 reason）。"""
    if valid is None:
        valid = bevv_valid_mask(bev.shape[:2])
    mres = make_mask(bev, valid, d=d, thr=thr, return_response=True)
    mask = mres["mask"]
    search = row_search(mask, valid, **(params or {}))
    fit = fit_lanes(search, V_REF, deg) if search["seed"] is not None else None
    metric = metric_from_fit(fit) if fit is not None else None
    if search["seed"] is None:
        ok, reason = False, "no_line"
    elif fit is None:
        ok, reason = False, "too_few_points"
    else:
        ok, reason = quality_check(search, fit, metric, valid, quality or QUALITY_DEFAULT)
    return dict(ok=ok, reason=reason, e=(metric["e"] if metric else None),
                psi=(metric["psi"] if metric else None),
                psi_deg=(metric["psi_deg"] if metric else None),
                x_c=(metric["x_c"] if metric else None),
                metric=metric, search=search, fit=fit, mask=mask,
                ridge=mres["ridge"], valid=valid, d=d, thr=thr,
                bev=bev)


def detect_image(img, H=None, **kw):
    valid = bevv_valid_mask(img.shape[:2], H)
    bev = to_bev(img, H)
    out = detect_bev(bev, valid, **kw)
    out["image"] = img
    return out


# ---------------- 可视化：四联图 ----------------
def plot_four_panel(res, out_path, src_img=None):
    if src_img is None:
        src_img = res.get("image")
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    h, w = src_img.shape[:2]
    axes[0, 0].imshow(cv2.cvtColor(src_img, cv2.COLOR_BGR2RGB))
    axes[0, 0].set_title(f"Original  {w}x{h} px")
    bev_rgb = cv2.cvtColor(res["bev"], cv2.COLOR_BGR2RGB)
    axes[0, 1].imshow(bev_rgb)
    lw_px = None
    if res["search"] and res["search"]["seed"] is not None:
        _, sL, sR = res["search"]["seed"]
        lw_px = sR[0] - sL[1] - 1
        if lw_px < 50:
            lw_px = None
    lw_note = f"lane inner width @row479: {lw_px} px = {lw_px*X_PER_PIX:.3f} m" if lw_px else f"lane width {LANE_WIDTH_PX}px={LANE_WIDTH_M}m"
    axes[0, 1].set_title(f"BEV {W_BEV}x{H_BEV}  x_per_pix={X_PER_PIX} m/px\n{lw_note}")
    axes[1, 0].imshow(res["mask"], cmap="gray")
    axes[1, 0].set_title(f"Ridge mask  d={res['d']} px, thr={res['thr']}")
    axes[1, 1].imshow(bev_rgb)
    if res["fit"] is not None:
        vv = np.arange(0, H_BEV)
        for name, col in [("fitL", "cyan"), ("fitR", "magenta"), ("fitC", "yellow")]:
            xx = np.polyval(res["fit"][name]["coef"], vv)
            axes[1, 1].plot(xx, vv, col, lw=2, label={"fitL": "left", "fitR": "right", "fitC": "center"}[name])
        axes[1, 1].axhline(V_REF, color="white", ls="--", lw=1)
        axes[1, 1].legend(loc="upper right", fontsize=8)
    e_s = f"{res['e']*100:+.1f} cm" if res["e"] is not None else "N/A"
    psi_s = f"{res['psi_deg']:+.2f} deg" if res["psi_deg"] is not None else "N/A"
    axes[1, 1].set_title(f"Fit overlay  e={e_s}, psi={psi_s}\ndetected={'YES' if res['ok'] else 'NO'} ({res['reason']})")
    for ax in axes.flat:
        ax.set_xticks([]); ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(out_path, dpi=130)
    plt.close(fig)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=os.path.join(root, "images", "input", "seq30", "frame_00_460165.png"))
    ap.add_argument("--stage", default="all",
                    choices=["bev", "mask", "search", "fit", "quality", "metric", "track", "all"])
    ap.add_argument("--d", type=int, default=D_DEFAULT)
    ap.add_argument("--thr", type=float, default=THR_DEFAULT)
    ap.add_argument("--out", default=os.path.join(root, "images", "task1_four_panel.png"))
    args = ap.parse_args()
    img = imread_unicode(args.image)
    res = detect_image(img, d=args.d, thr=args.thr)
    print("image %dx%d" % (img.shape[1], img.shape[0]))
    print("BEV %dx%d, x_per_pix=%.4f m/px, y_per_pix=%.4f m/px" % (W_BEV, H_BEV, X_PER_PIX, Y_PER_PIX))
    print("H:\n", H_BEV_MAT)
    print("ok=%s reason=%s e=%s psi_deg=%s" % (
        res["ok"], res["reason"],
        None if res["e"] is None else "%.4f m" % res["e"],
        None if res["psi_deg"] is None else "%.3f deg" % res["psi_deg"]))
    if res["search"]["seed"] is not None:
        vs, sL, sR = res["search"]["seed"]
        inner = sR[0] - sL[1] - 1
        print("seed row %d: left seg %s right seg %s inner width %d px = %.4f m" % (
            vs, sL, sR, inner, inner * X_PER_PIX))
    if res["fit"] is not None:
        print("rows common=%d longest ok; rmse L/R/C = %.3f/%.3f/%.3f px; curvature=%.2e px/row^2" % (
            res["fit"]["n_common"], res["fit"]["fitL"]["rmse"], res["fit"]["fitR"]["rmse"],
            res["fit"]["fitC"]["rmse"], res["metric"]["curvature_px"]))
    odir = os.path.dirname(args.out)
    os.makedirs(odir, exist_ok=True)
    if args.stage == "all":
        plot_four_panel(res, args.out)
        print("saved", args.out)
    elif args.stage == "bev":
        p = os.path.join(odir, "stage_bev.png"); imwrite_unicode(p, res["bev"]); print("saved", p)
    elif args.stage == "mask":
        p = os.path.join(odir, "stage_mask.png")
        imwrite_unicode(p, np.dstack([res["mask"] * 255] * 3)); print("saved", p)
    elif args.stage == "search":
        vis = res["bev"].copy()
        for v, x, seg in res["search"]["left"]:
            cv2.circle(vis, (int(round(x)), int(v)), 1, (255, 255, 0), -1)
        for v, x, seg in res["search"]["right"]:
            cv2.circle(vis, (int(round(x)), int(v)), 1, (255, 0, 255), -1)
        p = os.path.join(odir, "stage_search.png"); imwrite_unicode(p, vis); print("saved", p)
    elif args.stage == "fit":
        vis = res["bev"].copy()
        if res["fit"] is not None:
            vv = np.arange(0, H_BEV)
            for name, col in [("fitL", (255, 255, 0)), ("fitR", (255, 0, 255)), ("fitC", (0, 255, 255))]:
                xx = np.polyval(res["fit"][name]["coef"], vv).astype(int)
                for v in range(0, H_BEV, 2):
                    if 0 <= xx[v] < W_BEV:
                        cv2.circle(vis, (int(xx[v]), int(v)), 1, col, -1)
        p = os.path.join(odir, "stage_fit.png"); imwrite_unicode(p, vis); print("saved", p)
    elif args.stage == "quality":
        print("quality: ok=%s reason=%s" % (res["ok"], res["reason"]))
    elif args.stage == "metric":
        print("metric: e=%.5f m psi=%.4f rad (%.3f deg)" % (
            res["e"] if res["e"] is not None else float("nan"),
            res["psi"] if res["psi"] is not None else float("nan"),
            res["psi_deg"] if res["psi_deg"] is not None else float("nan")))
    elif args.stage == "track":
        import glob
        files = sorted(glob.glob(os.path.join(root, "images", "input", "seq30", "frame_*.png")))
        tr = LaneTracker(fc=1.0, dt=0.1)
        es, tes = [], []
        for i, f in enumerate(files):
            rr = detect_image(imread_unicode(f))
            tok, te, tp = tr.update(rr["ok"], rr["e"], rr["psi"])
            es.append(rr["e"]); tes.append(te)
        fig, ax = plt.subplots(figsize=(7, 3.8))
        ax.plot(np.array(es) * 100, "o-", label="raw e")
        ax.plot(np.array(tes) * 100, "s--", label="tracked e")
        ax.set_xlabel("frame"); ax.set_ylabel("e (cm)"); ax.grid(alpha=.3); ax.legend()
        ax.set_title("Stage 7 tracking (EMA fc=1Hz, dt=0.1s) on stopped 30 frames")
        p = os.path.join(odir, "stage_track.png"); fig.tight_layout(); fig.savefig(p, dpi=130); plt.close(fig)
        print("saved", p)


if __name__ == "__main__":
    main()
