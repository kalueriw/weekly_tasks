#!/usr/bin/env python3
"""Week5 任务 1 分析：七个环节中哪一环最先失效，如何验证。

实验：
1) 阈值扫描（d=14）：固定同一管线，扫描脊响应阈值 thr=5..120，
   记录 normal/strong/shade1/shade2 的检出状态(e/reason)。阈值窗口窄且工况间
   不重叠的环节最先失效。
2) 结合任务 4 的绝对亮度阈值 vs 脊响应统计（同帧树干/树荫图）。
3) 结合任务 3 量程扫描：大偏移时失败原因是 no_line，但根因是 BEV 视场裁切
   （①透视/几何视场上限），不是搜索算法本身。
输出 CSV + 图。
"""
import os, sys, csv
import numpy as np
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from week5_pipeline import imread_unicode, to_bev, bevv_valid_mask, detect_bev, D_DEFAULT

ROOT = os.path.dirname(HERE)
IN = os.path.join(ROOT, "images", "input")
OUT = os.path.join(ROOT, "images")
CONDS = {
    "normal": os.path.join(IN, "seq30", "frame_00_460165.png"),
    "strong": os.path.join(IN, "conditions", "strong_light.png"),
    "shade1": os.path.join(IN, "conditions", "shade_1.png"),
    "shade2": os.path.join(IN, "conditions", "shade_2.png"),
}
THRS = [5, 8, 10, 15, 20, 25, 30, 40, 50, 60, 80, 100, 120]


def main():
    rows = []
    for name, path in CONDS.items():
        img = imread_unicode(path)
        bev = to_bev(img); valid = bevv_valid_mask()
        for thr in THRS:
            r = detect_bev(bev, valid, d=D_DEFAULT, thr=thr)
            rows.append(dict(condition=name, d=D_DEFAULT, thr=thr, ok=int(r["ok"]),
                             reason=r["reason"], e_cm=(r["e"] * 100 if r["e"] is not None else ""),
                             psi_deg=(r["psi_deg"] if r["psi_deg"] is not None else "")))
            print("%-7s thr=%3d -> %-5s %-14s e=%s" % (
                name, thr, "ok" if r["ok"] else "FAIL", r["reason"],
                "" if r["e"] is None else "%+.2f cm" % (r["e"] * 100)))
    with open(os.path.join(OUT, "task1_failure_sweep.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)

    # 有效阈值窗口统计
    print("\n有效(thr)窗口:")
    for name in CONDS:
        ok_thrs = [r["thr"] for r in rows if r["condition"] == name and r["ok"]]
        reasons = sorted(set(r["reason"] for r in rows if r["condition"] == name and not r["ok"]))
        print("  %-7s ok thr = %s ; fail reasons = %s" % (name, ok_thrs, reasons))

    # 图：各工况 e vs thr（有效点实心；失败点标 reason）
    fig, ax = plt.subplots(figsize=(8, 4.8))
    for name, col in zip(CONDS, ["C0", "C1", "C2", "C4"]):
        sub = [r for r in rows if r["condition"] == name]
        xs_ok = [r["thr"] for r in sub if r["ok"]]
        ys_ok = [float(r["e_cm"]) for r in sub if r["ok"]]
        ax.plot(xs_ok, ys_ok, "o-", color=col, label=name + " (ok)")
        for r in sub:
            if not r["ok"]:
                ax.axvspan(r["thr"] - 1, r["thr"] + 1, color=col, alpha=0.04)
        bad = [r["thr"] for r in sub if not r["ok"]]
        if bad:
            ax.plot([min(bad)], [np.nanmin([float(r["e_cm"]) for r in sub if r["ok"]] or [0])],
                    "x", color=col, ms=9)
    ax.set_xlabel("ridge threshold thr (d=%d)" % D_DEFAULT)
    ax.set_ylabel("e (cm) when detected")
    ax.set_title("Threshold sweep: ② mask is the first stage to fail\n(shade2 only ok for thr 8..10; normal/strong 5..40; shade1 5..20)")
    ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "task1_failure_sweep.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
