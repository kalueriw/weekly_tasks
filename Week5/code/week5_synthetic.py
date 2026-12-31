#!/usr/bin/env python3
"""Week5 任务 3：合成场景精度自检与量程扫描。

给定横向偏移 e_true (车左偏为正) 与航向角 psi_true (左偏为正)，直接在 BEV
坐标中绘制直线(kappa=0)或圆弧，带真值送入 week5_pipeline.detect_bev()。
- 21 组：e ∈ {0,±0.08,±0.20,±0.35} × psi ∈ {0,±8°}；判据 |Δe|≤3cm, |Δpsi|≤1.5°
- 量程扫描：e = 0.55,0.70,0.85,1.00,1.20,1.30 m (psi=0)
"""
import os, sys, csv, itertools
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from week5_pipeline import (detect_bev, W_BEV, H_BEV, X_PER_PIX, Y_PER_PIX, V_REF, Y_BOT,
                            LANE_WIDTH_M, D_DEFAULT, THR_DEFAULT, bevv_valid_mask)

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "images")

HALF_INNER = LANE_WIDTH_M / 2.0          # 0.425 m 内边半宽
LINE_W_M = 0.11                          # 白线物理宽度（由实测 BEV 线宽 ~22 px 得）
HALF_CENTER = HALF_INNER + LINE_W_M / 2  # 0.48 m 线中心半距
LINE_W_PX = int(round(LINE_W_M / X_PER_PIX))   # 22 px
BG_VAL = 70
LINE_VAL = 200


def synth_bev(e_true, psi_true, kappa=0.0, seed=0, add_noise=True):
    """按真值生成合成 BEV 灰度图(BGR)。s 为从车辆参考行向前的地面距离(m)。"""
    img = np.full((H_BEV, W_BEV), BG_VAL, np.float32)
    # 地面弧长采样（每像素 0.005 m）并用弧长积分得中心线 X(s) 与切向 phi(s)
    s = np.arange(0.0, (H_BEV - 1) * Y_PER_PIX + 1e-9, 0.001)
    if abs(kappa) < 1e-9:
        X = e_true + np.tan(np.radians(psi_true)) * s
        phi = np.full_like(s, np.radians(psi_true))
    else:
        phi = np.radians(psi_true) + kappa * s
        X = e_true + np.concatenate([[0.0], np.cumsum(0.5 * (np.tan(phi[1:]) + np.tan(phi[:-1])) * np.diff(s))])
    # 逐行（v=479 -> s=0）
    vv = np.arange(H_BEV - 1, -1, -1)
    s_row = (V_REF - vv) * Y_PER_PIX
    Xc = np.interp(s_row, s, X)
    ph = np.interp(s_row, s, phi)
    h = HALF_CENTER
    # 右法向 (cos phi, -sin phi) => 右线相对中心 +h*cos, s - h*sin
    Xr = Xc + h * np.cos(ph); sr = s_row - h * np.sin(ph)
    Xl = Xc - h * np.cos(ph); sl = s_row + h * np.sin(ph)
    ur = W_BEV / 2 + Xr / X_PER_PIX; vr = V_REF - sr / Y_PER_PIX
    ul = W_BEV / 2 + Xl / X_PER_PIX; vl = V_REF - sl / Y_PER_PIX
    canvas = np.full((H_BEV, W_BEV), BG_VAL, np.float32)
    for uu, vv_ in [(ul, vl), (ur, vr)]:
        pts = np.stack([uu, vv_], 1)
        # 只画在画幅内/附近
        ok = (pts[:, 0] > -50) & (pts[:, 0] < W_BEV + 50) & (pts[:, 1] > -50) & (pts[:, 1] < H_BEV + 50)
        pts = pts[ok]
        if len(pts) >= 2:
            tmp = np.zeros((H_BEV, W_BEV), np.uint8)
            cv2.polylines(tmp, [np.round(pts).astype(np.int32)], False, 255, LINE_W_PX, cv2.LINE_AA)
            m = tmp.astype(np.float32) / 255.0
            canvas = canvas * (1 - m) + LINE_VAL * m
    canvas = cv2.GaussianBlur(canvas, (0, 0), 0.8)
    if add_noise:
        rng = np.random.default_rng(seed)
        canvas = canvas + rng.normal(0, 3.0, canvas.shape)
    out = np.clip(canvas, 0, 255).astype(np.uint8)
    return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)


def run_case(e_true, psi_true, kappa=0.0, seed=0):
    bev = synth_bev(e_true, psi_true, kappa, seed)
    valid = np.ones((H_BEV, W_BEV), bool)   # 合成图整幅有效（不经过原图透视梯形）
    r = detect_bev(bev, valid, d=D_DEFAULT, thr=THR_DEFAULT)
    ok = r["ok"]
    de_cm = (r["e"] - e_true) * 100 if r["e"] is not None else np.nan
    dpsi = (r["psi_deg"] - psi_true) if r["psi_deg"] is not None else np.nan
    passed = bool(ok and abs(de_cm) <= 3.0 and abs(dpsi) <= 1.5)
    return dict(ok=ok, reason=r["reason"], e_est=(r["e"] if r["e"] is not None else np.nan),
                psi_est=(r["psi_deg"] if r["psi_deg"] is not None else np.nan),
                de_cm=de_cm, dpsi=dpsi, passed=passed, res=r)


def main():
    # ---------------- 21 组 ----------------
    es = [0.0, 0.08, -0.08, 0.20, -0.20, 0.35, -0.35]
    psis = [0.0, 8.0, -8.0]
    rows = []
    worst_e = (0, None); worst_psi = (0, None)
    for idx, (e, ps) in enumerate(itertools.product(es, psis)):
        rr = run_case(e, ps, seed=idx)
        rows.append(dict(idx=idx, e_true=e, psi_true=ps, e_est=rr["e_est"], psi_est=rr["psi_est"],
                         de_cm=rr["de_cm"], dpsi_deg=rr["dpsi"], ok=rr["ok"], reason=rr["reason"],
                         passed=rr["passed"]))
        if abs(rr["de_cm"]) > abs(worst_e[0]) or worst_e[1] is None:
            worst_e = (rr["de_cm"], (e, ps))
        if abs(rr["dpsi"]) > abs(worst_psi[0]) or worst_psi[1] is None:
            worst_psi = (rr["dpsi"], (e, ps))
    with open(os.path.join(OUT, "task3_grid21.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    print("=== 任务3：21 组 PASS/FAIL ===")
    for r in rows:
        print("%2d e=%+.2f psi=%+3.0f -> e_est=%s psi_est=%s de=%+.2fcm dpsi=%+.2fdeg %s %s" % (
            r["idx"], r["e_true"], r["psi_true"],
            "None" if np.isnan(r["e_est"]) else "%+.4f" % r["e_est"],
            "None" if np.isnan(r["psi_est"]) else "%+.2f" % r["psi_est"],
            r["de_cm"], r["dpsi_deg"], "PASS" if r["passed"] else "FAIL", r["reason"]))
    npass = sum(r["passed"] for r in rows)
    print("PASS %d / %d ; max|de|=%.2f cm at e=%+.2f,psi=%+.0f ; max|dpsi|=%.2f deg at e=%+.2f,psi=%+.0f" % (
        npass, len(rows), abs(worst_e[0]), worst_e[1][0], worst_e[1][1],
        abs(worst_psi[0]), worst_psi[1][0], worst_psi[1][1]))
    # 圆弧补充（恒曲率 demo）
    arc_rows = []
    for kappa in [0.05, -0.05, 0.10, -0.10]:
        rr = run_case(0.0, 0.0, kappa=kappa, seed=100 + int(abs(kappa) * 100))
        arc_rows.append(dict(kappa=kappa, ok=rr["ok"], reason=rr["reason"], e_est=rr["e_est"],
                             de_cm=rr["de_cm"], dpsi=rr["dpsi"]))
    print("\n=== 圆弧补充（e=0, psi=0） ===")
    for a in arc_rows:
        print("kappa=%+.2f 1/m -> ok=%s reason=%s e_est=%s de=%+.2fcm" % (
            a["kappa"], a["ok"], a["reason"],
            "None" if np.isnan(a["e_est"]) else "%+.4f" % a["e_est"], a["de_cm"]))
    with open(os.path.join(OUT, "task3_arcs.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(arc_rows[0].keys()))
        w.writeheader(); w.writerows(arc_rows)

    # ---------------- 量程扫描 ----------------
    scan_es = [0.55, 0.70, 0.85, 1.00, 1.20, 1.30]
    srows = []
    for i, e in enumerate(scan_es):
        rr = run_case(e, 0.0, seed=200 + i)
        srows.append(dict(e_true=e, ok=rr["ok"], reason=rr["reason"],
                          e_est=rr["e_est"], de_cm=rr["de_cm"], passed=rr["passed"]))
    with open(os.path.join(OUT, "task3_range_scan.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(srows[0].keys()))
        w.writeheader(); w.writerows(srows)
    print("\n=== 任务3：量程扫描 (psi=0) ===")
    for s in srows:
        print("e=%.2f -> ok=%s reason=%-14s e_est=%s de=%s cm" % (
            s["e_true"], s["ok"], s["reason"],
            "None" if np.isnan(s["e_est"]) else "%+.4f" % s["e_est"],
            "None" if np.isnan(s["de_cm"]) else "%+.2f" % s["de_cm"]))
    # 理论 FOV 上限：右线内边离开画幅右边界
    fov_limit = (W_BEV / 2) * X_PER_PIX - HALF_INNER
    print("FOV 上限: 半宽 %.3f m - 车道内边半宽 %.3f m = %.3f m" % (
        (W_BEV / 2) * X_PER_PIX, HALF_INNER, fov_limit))

    # ---------------- 图 ----------------
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    xs = [r["e_true"] for r in rows]; ys = [r["psi_true"] for r in rows]
    okm = np.array([r["passed"] for r in rows])
    ax[0].scatter(np.array(xs)[okm], np.array(ys)[okm], c="g", marker="o", s=70, label="PASS")
    if (~okm).any():
        ax[0].scatter(np.array(xs)[~okm], np.array(ys)[~okm], c="r", marker="x", s=90, label="FAIL")
    ax[0].set_xlabel("e_true (m)"); ax[0].set_ylabel("psi_true (deg)")
    ax[0].set_title("21-case self check: PASS %d/%d\nmax|Δe|=%.2f cm, max|Δpsi|=%.2f deg" % (
        npass, len(rows), abs(worst_e[0]), abs(worst_psi[0])))
    ax[0].grid(alpha=.3); ax[0].legend()
    se = [s["e_true"] for s in srows]
    de = [abs(s["de_cm"]) if s["ok"] else np.nan for s in srows]
    okv = [s["ok"] for s in srows]
    ax[1].plot(se, [d if np.isfinite(d) else 0 for d in de], "o-")
    for i, s in enumerate(srows):
        if not s["ok"]:
            ax[1].annotate(s["reason"], (s["e_true"], 0), textcoords="offset points", xytext=(0, 8),
                           ha="center", fontsize=8, color="red")
            ax[1].plot(s["e_true"], 0, "rx", ms=10)
    ax[1].axvline(fov_limit, color="gray", ls="--", label="FOV limit %.3f m" % fov_limit)
    ax[1].axhline(3.0, color="orange", ls="--", label="|Δe| = 3 cm")
    ax[1].set_xlabel("e_true (m)"); ax[1].set_ylabel("|Δe| (cm)")
    ax[1].set_title("Range scan (psi=0)")
    ax[1].grid(alpha=.3); ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "task3_accuracy_range.png"), dpi=130)
    plt.close(fig)
    # 保存两张合成示意图
    cv2.imwrite(os.path.join(OUT, "task3_synth_straight.png"), synth_bev(0.20, 8.0, 0.0, seed=1))
    cv2.imwrite(os.path.join(OUT, "task3_synth_arc.png"), synth_bev(0.0, 0.0, 0.05, seed=101))


if __name__ == "__main__":
    main()
