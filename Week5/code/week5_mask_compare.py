#!/usr/bin/env python3
"""Week5 任务 4：掩膜定量对比（绝对亮度阈值 vs 脊响应）与 d 扫描。

工况：正常光照(frame_00) / 强光(strong_light) / 树荫(shade_1, shade_2)。
白线参考真值 GT：在各工况 BEV 上，由管线拟合的左右线曲线取 ±15 px 带，
带内用局部亮度阈值 (road + 0.4*(peak-road)) 分割出的亮线像素（不直接用两种待测掩膜）。
指标：保留像素数、TP(落在白线上)、召回率 TP/GT、虚假像素数 = 保留 - TP。
d 扫描：d=4..20，固定 thr=15，绘制 召回率-虚假像素数 曲线并选定工作点。
"""
import os, sys, csv
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from week5_pipeline import (imread_unicode, to_bev, bevv_valid_mask, make_mask, detect_bev,
                            W_BEV, H_BEV, OPEN_K, CLOSE_K, D_DEFAULT)

ROOT = os.path.dirname(HERE)
IN = os.path.join(ROOT, "images", "input")
OUT = os.path.join(ROOT, "images")
CONDS = {
    "normal": (os.path.join(IN, "seq30", "frame_00_460165.png"), 12),
    "strong": (os.path.join(IN, "conditions", "strong_light.png"), 12),
    "shade1": (os.path.join(IN, "conditions", "shade_1.png"), 10),
    "shade2": (os.path.join(IN, "conditions", "shade_2.png"), 8),
}
T_ABS = 100          # 固定绝对亮度阈值（对正常/强光介于路面与白线之间）
RIDGE_THR = 15       # 脊响应阈值（各工况通用）
D_LIST = list(range(4, 21))


def morph(m):
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones(OPEN_K[::-1], np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones(CLOSE_K[::-1], np.uint8))
    return m


def build_gt(bev, valid, fit, half=15):
    L = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)[:, :, 1].astype(np.float32)
    Ls = cv2.GaussianBlur(L, (0, 0), 1.0)
    gt = np.zeros(L.shape, bool)
    vv = np.arange(H_BEV)
    xL = np.polyval(fit["fitL"]["coef"], vv)
    xR = np.polyval(fit["fitR"]["coef"], vv)
    for v in range(H_BEV):
        if not valid[v].any():
            continue
        for xc in (xL[v], xR[v]):
            a = max(0, int(round(xc)) - half); b = min(W_BEV, int(round(xc)) + half + 1)
            if a >= b:
                continue
            seg = Ls[v, a:b]
            # 路面对照：带外的有效像素中位数（优先右侧）
            outer = np.r_[Ls[v, max(0, a - 55):a], Ls[v, b:min(W_BEV, b + 55)]]
            outer = outer[valid[v, max(0, a - 55):a].tolist() + valid[v, b:min(W_BEV, b + 55)].tolist()] if len(outer) else outer
            road = float(np.median(outer)) if outer.size else 0.0
            peak = float(np.percentile(seg, 95))
            th = road + 0.4 * (peak - road)
            gt[v, a:b] |= (seg > th) & (seg > road + 8) & valid[v, a:b]
    return gt


def stats(mask, gt):
    m = mask.astype(bool)
    tp = int((m & gt).sum())
    ret = int(m.sum())
    return dict(retained=ret, tp=tp, recall=(tp / gt.sum() if gt.sum() else np.nan),
                false_px=ret - tp)


def main():
    data = {}
    stat_rows = []
    for name, (path, det_thr) in CONDS.items():
        img = imread_unicode(path)
        valid = bevv_valid_mask()
        bev = to_bev(img)
        L = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)[:, :, 1]
        r = detect_bev(bev, valid, d=D_DEFAULT, thr=det_thr)
        assert r["fit"] is not None, name
        gt = build_gt(bev, valid, r["fit"])
        m_abs = morph(((L > T_ABS) & valid).astype(np.uint8))
        m_abs[~valid] = 0
        m_ridge = make_mask(bev, valid, d=D_DEFAULT, thr=RIDGE_THR)
        s_abs = stats(m_abs, gt); s_ridge = stats(m_ridge, gt)
        data[name] = dict(bev=bev, valid=valid, L=L, gt=gt, m_abs=m_abs, m_ridge=m_ridge,
                          s_abs=s_abs, s_ridge=s_ridge)
        for kind, s in [("abs_L>%d" % T_ABS, s_abs), ("ridge_d%d_thr%d" % (D_DEFAULT, RIDGE_THR), s_ridge)]:
            row = dict(condition=name, mask=kind, gt_px=int(gt.sum()), **s)
            stat_rows.append(row)
            print("%-7s %-18s GT=%6d ret=%6d TP=%6d recall=%.3f false=%6d" % (
                name, kind, gt.sum(), s["retained"], s["tp"], s["recall"], s["false_px"]))
    with open(os.path.join(OUT, "task4_stats.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(stat_rows[0].keys()))
        w.writeheader(); w.writerows(stat_rows)

    # ---------------- 并排对比图 ----------------
    def overlay(mask, gt):
        mask = np.asarray(mask).astype(bool)
        rgb = np.zeros((H_BEV, W_BEV, 3), np.uint8)
        rgb[mask & ~gt] = (255, 60, 60)      # 虚假像素 红
        rgb[mask & gt] = (60, 220, 60)       # 命中白线 绿
        rgb[gt & ~mask] = (90, 90, 200)      # 漏检白线 蓝
        return rgb
    for name in ["normal", "shade1", "strong", "shade2"]:
        d = data[name]
        fig, axes = plt.subplots(1, 4, figsize=(17, 4.2))
        axes[0].imshow(cv2.cvtColor(d["bev"], cv2.COLOR_BGR2RGB))
        axes[0].set_title("%s BEV" % name)
        axes[1].imshow(d["gt"], cmap="gray"); axes[1].set_title("white-line GT (%d px)" % d["gt"].sum())
        for ax, key, s, title in [(axes[2], "m_abs", d["s_abs"], "abs L>%d" % T_ABS),
                                  (axes[3], "m_ridge", d["s_ridge"], "ridge d=%d thr=%d" % (D_DEFAULT, RIDGE_THR))]:
            ax.imshow(overlay(d[key], d["gt"]))
            ax.set_title("%s\nret=%d TP=%d recall=%.2f false=%d" % (
                title, s["retained"], s["tp"], s["recall"], s["false_px"]), fontsize=9)
        for ax in axes:
            ax.set_xticks([]); ax.set_yticks([])
        fig.suptitle("%s  (green=TP on white line, red=false, blue=missed)" % name, fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "task4_compare_%s.png" % name), dpi=120)
        plt.close(fig)

    # ---------------- d 扫描 ----------------
    d_rows = []
    curves = {name: [] for name in CONDS}
    for d in D_LIST:
        for name in CONDS:
            dc = data[name]
            m = make_mask(dc["bev"], dc["valid"], d=d, thr=RIDGE_THR)
            s = stats(m, dc["gt"])
            # 参数曲线只需 (retained / false / recall)
            rec = dict(d=d, condition=name, **s)
            d_rows.append(rec)
            curves[name].append((s["false_px"], s["recall"], d))
    with open(os.path.join(OUT, "task4_d_scan.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(d_rows[0].keys()))
        w.writeheader(); w.writerows(d_rows)
    print("\n=== d 扫描（thr=%d） ===" % RIDGE_THR)
    for d in D_LIST:
        line = "d=%2d " % d
        for name in ["normal", "strong", "shade1", "shade2"]:
            rec = next(r for r in curves[name] if r[2] == d)
            line += "| %s rec=%.3f false=%5d " % (name, rec[1], rec[0])
        print(line)
    # 画图：召回率 vs 虚假像素数（每工况一条曲线，标 d）
    fig, ax = plt.subplots(figsize=(8, 5.5))
    colors = {"normal": "C0", "strong": "C1", "shade1": "C2", "shade2": "C4"}
    for name in CONDS:
        xs = [c[0] for c in curves[name]]; ys = [c[1] for c in curves[name]]; ds = [c[2] for c in curves[name]]
        ax.plot(xs, ys, "o-", color=colors[name], label=name, ms=4)
        for x, y, d in zip(xs, ys, ds):
            if d in (4, 8, 12, 14, 16, 20):
                ax.annotate(str(d), (x, y), textcoords="offset points", xytext=(3, 4), fontsize=7,
                            color=colors[name])
        sel = curves[name][D_DEFAULT - D_LIST[0]]
        ax.plot([sel[0]], [sel[1]], "*", ms=14, color=colors[name], mec="k")
    ax.set_xscale("log")
    ax.set_xlabel("false pixels (retained - TP, log scale)")
    ax.set_ylabel("white-line recall (TP / GT)")
    ax.set_title("Mask d-scan (thr=%d): recall vs false pixels; star = chosen d=%d" % (RIDGE_THR, D_DEFAULT))
    ax.grid(alpha=.3, which="both"); ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "task4_d_curve.png"), dpi=130)
    plt.close(fig)
    # 选出依据输出
    for name in CONDS:
        sel = curves[name][D_DEFAULT - D_LIST[0]]
        prev = curves[name][D_DEFAULT - 1 - D_LIST[0]]
        nxt = curves[name][D_DEFAULT + 1 - D_LIST[0]]
        print("%s d=%d: recall %.3f false %d (d-1 recall %.3f, d+1 recall %.3f)" % (
            name, D_DEFAULT, sel[1], sel[0], prev[1], nxt[1]))


if __name__ == "__main__":
    main()
