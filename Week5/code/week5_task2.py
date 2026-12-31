#!/usr/bin/env python3
"""Week5 任务 2：横向偏差的脚本计算与对照。

1) 从掩膜第 479 行自动切出左右线亮段，取中心列，算车道中心与 e；
2) 按 e_measured ≈ e_axle + L*tan(psi) 计算四个角度（±4°, ±8°）的耦合项与 e_axle；
3) 与管线程序输出对照；基线数据包未提供，本项对照跳过（未编造数字）。
   本脚本额外保留一项不经过掩膜/搜索/拟合的独立参考（原图相应行亮带内边
   + 地面几何模型）作补充自检。
所有中间量写入 CSV，并在 stdout 标注脚本出处变量。
"""
import os, sys, csv, json
import numpy as np
import cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from week5_pipeline import (imread_unicode, detect_image, to_bev, make_mask, bevv_valid_mask,
                            find_segments, detect_bev, V_REF, W_BEV, X_PER_PIX, Y_PER_PIX,
                            LANE_WIDTH_PX, L_AXLE_TO_MEAS, Y_BOT, H_CAM, THETA,
                            FX, FY, CX, CY, D_DEFAULT, THR_DEFAULT, H_BEV_MAT)

ROOT = os.path.dirname(HERE)
IMG = os.path.join(ROOT, "images", "input", "seq30", "frame_00_460165.png")
OUT_CSV = os.path.join(ROOT, "images", "task2_table.csv")
OUT_JSON = os.path.join(ROOT, "images", "task2_table.json")


def row479_segments(mask, row=V_REF, min_len=8):
    """掩膜第 479 行切亮段（脚本出处：find_segments(mask[479])）。"""
    segs = find_segments(mask[row], min_len=min_len)
    # 左右分离：以画面中心 W/2 为界（第 479 行两侧各只有一条真线）
    lefts = [s for s in segs if 0.5 * (s[0] + s[1]) < W_BEV / 2]
    rights = [s for s in segs if 0.5 * (s[0] + s[1]) > W_BEV / 2]
    segL = max(lefts, key=lambda s: s[1] - s[0]) if lefts else None
    segR = max(rights, key=lambda s: s[1] - s[0]) if rights else None
    return segs, segL, segR


def independent_ref_e(img):
    """独立参考（补充自检，非基线对照）：原图 BEV 底行对应对应行附近，亮带内边 + 地面几何模型。
    不经过掩膜、逐行搜索、拟合，只做行平均亮度剖面的半高交叉。"""
    hls = cv2.cvtColor(img, cv2.COLOR_BGR2HLS).astype(np.float32)
    L = hls[:, :, 1]
    # BEV 底行 v=479 对应原图行号（由 ground_to_img 反推：Y=Y_BOT）
    st, sn = np.sin(THETA), np.cos(THETA)
    s = -H_CAM * st + Y_BOT * sn
    P = H_CAM * sn + Y_BOT * st
    b = P / s
    y_row = CY + FY * b
    y0, y1 = int(round(y_row)) - 4, int(round(y_row)) + 4
    prof = cv2.GaussianBlur(L[y0:y1 + 1].mean(axis=0).reshape(1, -1), (0, 0), sigmaX=2.0).ravel()
    road = float(np.median(np.r_[prof[220:300], prof[340:420]]))

    def edge(u_lo, u_hi, side):
        seg = prof[u_lo:u_hi]
        pk_i = int(np.argmax(seg))
        peak = float(seg[pk_i])
        half = 0.5 * (peak + road)
        u = u_lo + pk_i
        if side == "L_inner":      # 左线内边：从峰值向右找降到半高
            while u < u_hi - 1 and prof[u] > half:
                u += 1
            # 线性插值
            t = (prof[u - 1] - half) / max(prof[u - 1] - prof[u], 1e-6)
            return (u - 1) + t, peak
        else:                      # 右线内边：从峰值向左找降到半高
            while u > u_lo + 1 and prof[u] > half:
                u -= 1
            t = (prof[u + 1] - half) / max(prof[u + 1] - prof[u], 1e-6)
            return (u + 1) - t, peak

    uL, pkL = edge(60, 220, "L_inner")
    uR, pkR = edge(430, 610, "R_inner")
    XL = (uL - CX) * s / FX
    XR = (uR - CX) * s / FX
    Xc = 0.5 * (XL + XR)
    e_ref = Xc                     # e = (x_c - W/2)*x_per_pix = X_c (m)
    return dict(y_row=y_row, y0=y0, y1=y1, road=road, uL=uL, uR=uR, XL=XL, XR=XR,
                Xc=Xc, e_ref=e_ref, width=(XR - XL))


def main():
    img = imread_unicode(IMG)
    # ---- 1. 掩膜第 479 行切段 ----
    valid = bevv_valid_mask(img.shape[:2])
    bev = to_bev(img)
    mask = make_mask(bev, valid, d=D_DEFAULT, thr=THR_DEFAULT)
    segs, segL, segR = row479_segments(mask, V_REF)
    assert segL is not None and segR is not None, "row 479 未切到左右线"
    x_left = 0.5 * (segL[0] + segL[1])
    x_right = 0.5 * (segR[0] + segR[1])
    x_center = 0.5 * (x_left + x_right)
    e_script = (x_center - W_BEV / 2.0) * X_PER_PIX
    inner_px = segR[0] - segL[1] - 1
    # ---- 管线程序输出 ----
    r = detect_bev(bev, valid, d=D_DEFAULT, thr=THR_DEFAULT)
    e_prog = r["e"]; psi_prog = r["psi"]; psi_deg_prog = r["psi_deg"]
    diff_prog = e_script - e_prog
    # ---- 独立参考（补充自检，非基线对照） ----
    ref = independent_ref_e(img)
    diff_ref = e_script - ref["e_ref"]

    # ---- 2. 耦合项（四个角度 ±4°, ±8°） ----
    angles_deg = [-8.0, -4.0, 4.0, 8.0]
    L = L_AXLE_TO_MEAS
    rows_couple = []
    for ang in angles_deg:
        psi = np.radians(ang)
        couple = L * np.tan(psi)
        e_axle = e_script - couple
        rows_couple.append(dict(angle_deg=ang, psi_rad=psi, coupling_m=couple,
                                e_axle_m=e_axle, e_axle_cm=e_axle * 100))
    # 本帧实际 psi 的补充行
    couple_actual = L * np.tan(psi_prog)
    e_axle_actual = e_script - couple_actual

    # ---- 输出 ----
    print("=== 任务2：row 479 mask segments ===")
    print("all segments:", segs)
    print("segL=%s -> x_left=%.2f   [出处: x_left=0.5*(segL[0]+segL[1])]" % (segL, x_left))
    print("segR=%s -> x_right=%.2f  [出处: x_right=0.5*(segR[0]+segR[1])]" % (segR, x_right))
    print("x_center=%.3f  [出处: x_center=0.5*(x_left+x_right)]" % x_center)
    print("x_per_pix=%.4f m/px  W/2=%d" % (X_PER_PIX, W_BEV // 2))
    print("e_script=(x_center-W/2)*x_per_pix=%.5f m = %.2f cm" % (e_script, e_script * 100))
    print("lane inner width @479 = %d px = %.4f m (nominal 0.85 m, diff %.2f%%)" % (
        inner_px, inner_px * X_PER_PIX, (inner_px * X_PER_PIX - 0.85) / 0.85 * 100))
    print("e_pipeline=%.5f m = %.2f cm  psi=%.3f deg  [出处: detect_bev()['e'],['psi_deg']]" % (
        e_prog, e_prog * 100, psi_deg_prog))
    print("diff(e_script - e_pipeline)=%.3f cm  (要求 <= 2 cm: %s)" % (
        diff_prog * 100, abs(diff_prog) * 100 <= 2.0))
    print("\n=== 独立参考（补充自检；基线数据包未提供） ===")
    print("source row y=%.2f (avg rows %d..%d), road L=%.1f, peaks=(%.1f, %.1f)" % (
        ref["y_row"], ref["y0"], ref["y1"], ref["road"], ref["uL"], ref["uR"]))
    print("inner edges uL=%.2f uR=%.2f -> XL=%.4f m XR=%.4f m width=%.4f m" % (
        ref["uL"], ref["uR"], ref["XL"], ref["XR"], ref["width"]))
    print("X_center=e_ref=%.5f m = %.2f cm; diff(e_script - e_ref)=%.3f cm" % (
        ref["e_ref"], ref["e_ref"] * 100, diff_ref * 100))
    print("\n=== 耦合项 (L=%.1f m) ===" % L)
    for rc in rows_couple:
        print("psi=%+5.1f deg  L*tan(psi)=%+.4f m  e_axle=%+.4f m (%+.2f cm)" % (
            rc["angle_deg"], rc["coupling_m"], rc["e_axle_m"], rc["e_axle_cm"]))
    print("(本帧实际 psi=%+.2f deg: coupling=%+.4f m, e_axle=%+.4f m)" % (
        psi_deg_prog, couple_actual, e_axle_actual))

    # CSV 表（每个中间量标注脚本出处）
    with open(OUT_CSV, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["quantity", "value", "unit", "source_in_script"])
        w.writerow(["segL", segL, "px(seg)", "task2.row479_segments: segL"])
        w.writerow(["segR", segR, "px(seg)", "task2.row479_segments: segR"])
        w.writerow(["x_left", "%.2f" % x_left, "px", "x_left = 0.5*(segL[0]+segL[1])"])
        w.writerow(["x_right", "%.2f" % x_right, "px", "x_right = 0.5*(segR[0]+segR[1])"])
        w.writerow(["x_center", "%.3f" % x_center, "px", "x_center = (x_left+x_right)/2"])
        w.writerow(["x_per_pix", X_PER_PIX, "m/px", "week5_pipeline.X_PER_PIX"])
        w.writerow(["e_script", "%.5f" % e_script, "m", "e_script = (x_center - W_BEV/2)*X_PER_PIX"])
        w.writerow(["e_pipeline", "%.5f" % e_prog, "m", "detect_bev(bev)['e']"])
        w.writerow(["diff_script_pipeline", "%.5f" % diff_prog, "m", "e_script - e_prog"])
        w.writerow(["psi_pipeline", "%.4f" % psi_deg_prog, "deg", "detect_bev(bev)['psi_deg']"])
        w.writerow(["e_ref_independent", "%.5f" % ref["e_ref"], "m", "independent_ref_e(): 0.5*(XL+XR)"])
        w.writerow(["diff_script_ref", "%.5f" % diff_ref, "m", "e_script - ref['e_ref']"])
        w.writerow(["lane_inner_width_row479", inner_px, "px", "segR[0]-segL[1]-1"])
        w.writerow(["lane_inner_width_row479_m", "%.4f" % (inner_px * X_PER_PIX), "m", "inner_px*X_PER_PIX"])
        w.writerow(["L_axle_to_meas", L, "m", "L_AXLE_TO_MEAS (任务书给定 L≈1.8m)"])
        w.writerow(["baseline_status", "未提供", "-", "任务2基线对照跳过（未编造数字）"])
        for rc in rows_couple:
            w.writerow(["coupling_%+gdeg" % rc["angle_deg"], "%.5f" % rc["coupling_m"], "m",
                        "L*np.tan(np.radians(%g))" % rc["angle_deg"]])
            w.writerow(["e_axle_%+gdeg" % rc["angle_deg"], "%.5f" % rc["e_axle_m"], "m",
                        "e_script - coupling_%+gdeg" % rc["angle_deg"]])
        w.writerow(["coupling_actual_psi", "%.5f" % couple_actual, "m", "L*np.tan(psi_prog)"])
        w.writerow(["e_axle_actual_psi", "%.5f" % e_axle_actual, "m", "e_script - coupling_actual_psi"])

    json.dump(dict(segL=segL, segR=segR, x_left=x_left, x_right=x_right, x_center=x_center,
                   e_script=e_script, e_pipeline=e_prog, diff_prog=diff_prog,
                   psi_deg=psi_deg_prog, ref=ref, diff_ref=diff_ref, inner_px=inner_px,
                   angles=rows_couple, couple_actual=couple_actual, e_axle_actual=e_axle_actual),
              open(OUT_JSON, "w", encoding="utf-8"), ensure_ascii=False, indent=2, default=float)
    print("saved", OUT_CSV, OUT_JSON)


if __name__ == "__main__":
    main()
