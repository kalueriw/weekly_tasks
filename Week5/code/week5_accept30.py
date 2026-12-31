#!/usr/bin/env python3
"""停正连抓 30 帧验收：逐帧运行 Week5 管线，统计 e 的均值/标准差（标准差 ≤ 1 cm）。
同时统计质量判据各指标的 30 帧分位，用于确定门限。"""
import glob, os, json, csv, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from week5_pipeline import (imread_unicode, detect_image, LaneTracker, V_REF,
                            X_PER_PIX, QUALITY_DEFAULT)

ROOT = os.path.dirname(HERE)
SEQ_DIR = os.path.join(ROOT, "images", "input", "seq30")
OUT_DIR = os.path.join(ROOT, "images")

def main():
    files = sorted(glob.glob(os.path.join(SEQ_DIR, "frame_*.png")))
    rows = []
    tracker = LaneTracker(fc=1.0, dt=0.1)
    for i, f in enumerate(files):
        img = imread_unicode(f)
        r = detect_image(img)
        fit = r["fit"]; sr = r["search"]
        dc = fit["v_common"] if fit is not None else np.array([])
        longest = 0
        if len(dc):
            runs = np.split(dc, np.where(np.diff(dc) > 1)[0] + 1)
            longest = max(len(x) for x in runs)
        rmse = max(fit[k]["rmse"] for k in ("fitL", "fitR", "fitC")) if fit is not None else np.nan
        curv = abs(r["metric"]["curvature_px"]) if r["metric"] else np.nan
        support = (len(dc) / max(sr["searched"], 1)) if fit is not None else 0.0
        tok, te, tpsi = tracker.update(r["ok"], r["e"], r["psi"])
        rows.append(dict(frame=i, file=os.path.basename(f), ok=int(r["ok"]), reason=r["reason"],
                         e_cm=(r["e"] * 100 if r["e"] is not None else np.nan),
                         psi_deg=(r["psi_deg"] if r["psi_deg"] is not None else np.nan),
                         tracked_e_cm=(te * 100 if te is not None else np.nan),
                         n_common=len(dc), longest_run=longest, support=support,
                         rmse_px=rmse, curvature_px=curv))
    with open(os.path.join(OUT_DIR, "task1_accept30.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    e = np.array([r["e_cm"] for r in rows if r["ok"]])
    te = np.array([r["tracked_e_cm"] for r in rows if not np.isnan(r["tracked_e_cm"])])
    print("frames ok: %d / %d" % (len(e), len(rows)))
    print("e raw: mean=%.3f cm  std(ddof=1)=%.4f cm  max-min=%.3f cm" % (e.mean(), e.std(ddof=1), np.ptp(e)))
    print("e tracked (EMA fc=1Hz,dt=0.1s): mean=%.3f cm std=%.4f cm" % (te.mean(), te.std(ddof=1)))
    print("psi: mean=%.3f deg std=%.4f deg" % (np.mean([r["psi_deg"] for r in rows]), np.std([r["psi_deg"] for r in rows], ddof=1)))
    print("std <= 1 cm :", bool(e.std(ddof=1) <= 1.0))
    for k in ["n_common", "longest_run", "support", "rmse_px", "curvature_px"]:
        v = np.array([r[k] for r in rows], float)
        print("%-12s min=%.4g p5=%.4g p20=%.4g med=%.4g max=%.4g" % (
            k, v.min(), np.percentile(v, 5), np.percentile(v, 20), np.median(v), v.max()))
    # plot
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot([r["frame"] for r in rows], [r["e_cm"] for r in rows], "o-", label="raw e")
    ax[0].plot([r["frame"] for r in rows], [r["tracked_e_cm"] for r in rows], "s--", label="tracked e")
    ax[0].set_xlabel("frame index"); ax[0].set_ylabel("e (cm)")
    ax[0].set_title("Stopped 30 frames: e mean=%.2f cm, std=%.3f cm" % (e.mean(), e.std(ddof=1)))
    ax[0].grid(alpha=.3); ax[0].legend()
    ax[1].hist(e, bins=10, color="steelblue", edgecolor="k")
    ax[1].set_xlabel("e (cm)"); ax[1].set_ylabel("count")
    ax[1].set_title("e distribution (std=%.3f cm)" % e.std(ddof=1))
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "task1_accept30_plot.png"), dpi=130)
    plt.close(fig)

if __name__ == "__main__":
    main()
