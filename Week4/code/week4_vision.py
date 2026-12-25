#!/usr/bin/env python3
"""Week4 任务 2：图像、光照与脊响应。

用法:
    python code/week4_vision.py --normal imgs/input/clear.png \
        --shade imgs/input/shade.png --out-dir imgs --docs-dir /tmp/week4_stats --width 640 --roi-top-frac 0.80 --ref-l-thr 95 --ridge-thr 40 --d 50

产出（out-dir）:
    task2_quad_<label>.png          四联图：原图 / 通道错序 / HLS-L / 脊响应
    task2_dsweep_normal.png         d=10/30/50 脊响应扫描
    task2_uint8_vs_int16_<label>.png  uint8 直接相减 vs int16 相减
    task2_masks_<label>.png         绝对阈值掩膜 vs 脊响应掩膜
产出（doc-dir）:
    task2_stats.md                  掩膜像素统计表与 d 扫描数据
"""
import argparse
import os

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        raise RuntimeError("encode failed: " + path)
    buf.tofile(path)


def ridge_response(L, d, mode="int16"):
    """ridge(x) = min(L(x)-L(x-d), L(x)-L(x+d))，逐行水平搜索。

    mode="int16": 先转 int16 再相减，结果裁到 [0,255] 显示。
    mode="uint8": 保持 uint8 直接相减（按模 256 回绕，用于对照演示）。
    """
    H, W = L.shape
    P = np.pad(L, ((0, 0), (d, d)), mode="edge")
    if mode == "int16":
        P = P.astype(np.int16)
    else:
        P = P.astype(np.uint8)
    c = P[:, d:d + W]
    l = P[:, 0:W]
    r = P[:, 2 * d:2 * d + W]
    res = np.minimum(c - l, c - r)
    if mode == "int16":
        return np.clip(res, 0, 255).astype(np.uint8)
    return res  # uint8 回绕结果


def load_image(path, width):
    img = imread_unicode(path)
    if img is None:
        raise SystemExit("无法读取图像: " + path)
    h, w = img.shape[:2]
    if width and w != width:
        new_h = int(round(h * width / w))
        img = cv2.resize(img, (width, new_h), interpolation=cv2.INTER_AREA)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--normal", required=True, help="正常光照清晰车道线图")
    ap.add_argument("--shade", default=None, help="树荫/强光对比图（可选）")
    ap.add_argument("--out-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "imgs"))
    ap.add_argument("--docs-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "doc"))
    ap.add_argument("--width", type=int, default=1280, help="统一处理宽度(px)，原图按比例缩放")
    ap.add_argument("--abs-thr", type=int, default=200, help="L 通道绝对阈值")
    ap.add_argument("--ridge-thr", type=int, default=50, help="脊响应掩膜阈值(int16 结果)")
    ap.add_argument("--d", type=int, default=50, help="最终脊响应工作点 d")
    ap.add_argument("--d-sweep", type=int, nargs="+", default=[10, 30, 50])
    ap.add_argument("--roi-top-frac", type=float, default=0.34,
                    help="路面 ROI 上边界占图像高度比例（评估 d 保留率用）")
    ap.add_argument("--ref-l-thr", type=int, default=185,
                    help="d 扫描参考白线的 L 亮度下限（低照度车相机图可适当降低）")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.docs_dir, exist_ok=True)

    normal = load_image(args.normal, args.width)
    H, W = normal.shape[:2]
    print(f"[normal] 处理分辨率: {W}x{H}  dtype={normal.dtype}")
    hls = cv2.cvtColor(normal, cv2.COLOR_BGR2HLS)
    L = hls[:, :, 1]
    S = hls[:, :, 2]

    roi = np.zeros((H, W), bool)
    roi[int(H * args.roi_top_frac):, :] = True
    # 参考白线像素：仅用于比较不同 d 的保留率，不参与掩膜产出
    ref_white = (L > args.ref_l_thr) & (S < 70) & roi

    # ---------- (1) d 扫描 ----------
    sweep_stats = []
    sweep_imgs = {}
    for d in args.d_sweep:
        r = ridge_response(L, d, "int16")
        sweep_imgs[d] = r
        m = r > args.ridge_thr
        inter = int((m & ref_white).sum())
        sweep_stats.append({
            "d": d,
            "ridge_px": int(m.sum()),
            "ridge_px_roi": int((m & roi).sum()),
            "ref_total": int(ref_white.sum()),
            "ref_hit": inter,
            "retention_pct": inter / max(1, int(ref_white.sum())) * 100,
        })
    d_best = args.d
    if args.d not in sweep_imgs:
        sweep_imgs[args.d] = ridge_response(L, args.d, "int16")
    ridge16 = sweep_imgs[d_best]

    fig, axes = plt.subplots(1, len(args.d_sweep), figsize=(5 * len(args.d_sweep), 8))
    if len(args.d_sweep) == 1:
        axes = [axes]
    for ax, d in zip(axes, args.d_sweep):
        ax.imshow(sweep_imgs[d], cmap="gray", vmin=0, vmax=255)
        ax.set_title(f"ridge int16, d={d}")
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "task2_dsweep_normal.png"), dpi=120)
    plt.close(fig)

    # ---------- (2) 四联图 ----------
    fig, axes = plt.subplots(2, 2, figsize=(14, 16))
    rgb = cv2.cvtColor(normal, cv2.COLOR_BGR2RGB)
    axes[0, 0].imshow(rgb)
    axes[0, 0].set_title("Original (RGB shown)")
    axes[0, 1].imshow(rgb[:, :, ::-1])   # 真正的通道错序：把 RGB 图当作 BGR 显示
    axes[0, 1].set_title("Channel swapped (BGR shown as RGB)")
    axes[1, 0].imshow(L, cmap="gray", vmin=0, vmax=255)
    axes[1, 0].set_title("HLS L channel")
    axes[1, 1].imshow(ridge16, cmap="gray", vmin=0, vmax=255)
    axes[1, 1].set_title(f"Ridge response (int16, d={d_best})")
    for ax in axes.ravel():
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "task2_quad_normal.png"), dpi=120)
    plt.close(fig)

    # ---------- (3) uint8 直接相减 vs int16 ----------
    ridge_u8 = ridge_response(L, d_best, "uint8")
    diff = np.abs(ridge16.astype(np.int16) - ridge_u8.astype(np.int16))
    u8_mask = ridge_u8 > args.ridge_thr
    i16_mask = ridge16 > args.ridge_thr
    uv16_stats = {
        "d": d_best,
        "thr": args.ridge_thr,
        "int16_px": int(i16_mask.sum()),
        "uint8_px": int(u8_mask.sum()),
        "diff_px": int((ridge16 != ridge_u8).sum()),
        "diff_pct": float((ridge16 != ridge_u8).sum()) / (H * W) * 100,
        "mean_abs_diff": float(diff.mean()),
        "max_abs_diff": int(diff.max()),
        "uint8_false_ridge": int((u8_mask & ~i16_mask).sum()),
        "uint8_missed": int((~u8_mask & i16_mask).sum()),
    }

    fig, axes = plt.subplots(1, 2, figsize=(15, 9))
    axes[0].imshow(ridge_u8, cmap="gray", vmin=0, vmax=255)
    axes[0].set_title(f"uint8 direct subtract (mod 256 wrap), d={d_best}")
    axes[1].imshow(ridge16, cmap="gray", vmin=0, vmax=255)
    axes[1].set_title(f"int16 subtract then clip, d={d_best}")
    for ax in axes:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "task2_uint8_vs_int16_normal.png"), dpi=120)
    plt.close(fig)

    # ---------- (4) 掩膜对比 ----------
    def make_masks(img_bgr):
        hls_ = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HLS)
        L_ = hls_[:, :, 1]
        abs_mask = L_ > args.abs_thr
        ridge_mask = ridge_response(L_, d_best, "int16") > args.ridge_thr
        return abs_mask, ridge_mask

    cases = [("normal", normal)]
    if args.shade:
        shade = load_image(args.shade, args.width)
        cases.append(("shade", shade))
        print(f"[shade] 处理分辨率: {shade.shape[1]}x{shade.shape[0]}")

    mask_stats = []
    for label, img in cases:
        abs_m, ridge_m = make_masks(img)
        total = img.shape[0] * img.shape[1]
        st = {
            "case": label,
            "total_px": total,
            "abs_px": int(abs_m.sum()),
            "abs_pct": abs_m.sum() / total * 100,
            "ridge_px": int(ridge_m.sum()),
            "ridge_pct": ridge_m.sum() / total * 100,
            "both_px": int((abs_m & ridge_m).sum()),
            "abs_only_px": int((abs_m & ~ridge_m).sum()),
            "ridge_only_px": int((~abs_m & ridge_m).sum()),
        }
        mask_stats.append(st)

        comb = np.zeros((img.shape[0], img.shape[1], 3), np.uint8)
        comb[abs_m] = [255, 0, 0]       # 红: 仅绝对阈值 (RGB)
        comb[ridge_m] = [0, 200, 0]     # 绿: 仅脊响应
        comb[abs_m & ridge_m] = [255, 255, 0]  # 黄: 交集
        fig, axes = plt.subplots(1, 3, figsize=(18, 10))
        axes[0].imshow(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        axes[0].set_title(f"{label}: original")
        axes[1].imshow(abs_m, cmap="gray")
        axes[1].set_title(f"L > {args.abs_thr}  ({st['abs_px']} px)")
        axes[2].imshow(comb)
        axes[2].set_title(f"red=L>{args.abs_thr} only, green=ridge>{args.ridge_thr} only,\nyellow=both")
        for ax in axes:
            ax.axis("off")
        fig.tight_layout()
        fig.savefig(os.path.join(args.out_dir, f"task2_masks_{label}.png"), dpi=120)
        plt.close(fig)

    # ---------- 写入统计文档 ----------
    lines = []
    lines.append("# 任务 2 统计结果\n")
    lines.append(f"- 处理分辨率：{W}x{H}（原图按宽度 {args.width} 等比缩放，INTER_AREA）")
    lines.append(f"- 图像类型：uint8，BGR，(H, W, 3)；HLS 的 L 通道为 uint8")
    lines.append(f"- 脊响应掩膜阈值：ridge(int16) > {args.ridge_thr}；绝对阈值掩膜：L > {args.abs_thr}")
    lines.append(f"- d 扫描保留率参考白线：ROI(y >= {args.roi_top_frac:.2f}H) 内 L>{args.ref_l_thr} 且 S<70 的像素\n")
    lines.append("## d 扫描（normal）\n")
    lines.append("| d (px) | 脊掩膜像素数(全图) | ROI 内 | 参考白线像素 | 命中 | retention |")
    lines.append("|---:|---:|---:|---:|---:|---:|")
    for s in sweep_stats:
        lines.append(f"| {s['d']} | {s['ridge_px']} | {s['ridge_px_roi']} | {s['ref_total']} | "
                     f"{s['ref_hit']} | {s['retention_pct']:.2f}% |")
    lines.append(f"\n最终工作点：d = {d_best}\n")
    lines.append("## uint8 直接相减 vs int16 相减（normal）\n")
    lines.append("| 指标 | 数值 |")
    lines.append("|---|---:|")
    lines.append(f"| d | {uv16_stats['d']} |")
    lines.append(f"| 阈值 | {uv16_stats['thr']} |")
    lines.append(f"| uint8 脊像素数 | {uv16_stats['uint8_px']} |")
    lines.append(f"| int16 脊像素数 | {uv16_stats['int16_px']} |")
    lines.append(f"| 两图不同像素数 | {uv16_stats['diff_px']} ({uv16_stats['diff_pct']:.2f}%) |")
    lines.append(f"| 平均绝对差 | {uv16_stats['mean_abs_diff']:.3f} |")
    lines.append(f"| 最大绝对差 | {uv16_stats['max_abs_diff']} |")
    lines.append(f"| uint8 伪脊像素(int16 无响应) | {uv16_stats['uint8_false_ridge']} |")
    lines.append(f"| uint8 漏检像素(int16 有响应) | {uv16_stats['uint8_missed']} |")
    lines.append("\n## 两种掩膜像素统计\n")
    lines.append("| 工况 | 总像素 | L>200 像素数 | 占比 | 脊响应掩膜像素数 | 占比 | 交集 | 仅绝对阈值 | 仅脊响应 |")
    lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
    for s in mask_stats:
        lines.append(f"| {s['case']} | {s['total_px']} | {s['abs_px']} | {s['abs_pct']:.2f}% | "
                     f"{s['ridge_px']} | {s['ridge_pct']:.2f}% | {s['both_px']} | "
                     f"{s['abs_only_px']} | {s['ridge_only_px']} |")
    out_md = os.path.join(args.docs_dir, "task2_stats.md")
    with open(out_md, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("\n".join(lines))
    print("\n统计已保存:", out_md)
    print("图片已保存到:", os.path.abspath(args.out_dir))


if __name__ == "__main__":
    main()
