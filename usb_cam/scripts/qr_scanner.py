#!/usr/bin/env python
# -*- coding: utf-8 -*-
# 合并版 (2026-10-08):
#   - 识别管线: 黑框锚点 + 网格布局拟合定位、连拍选最清晰帧、逐格 ROI 放大 + 多预处理解码
#   - 调光器: 沿用 2026-10-06 现场标定版 (ROI 测光 / p99 判欠曝 / 账本热启动 / 闲置还原自动档)
#   - 发布条件: 四个格子全部确认（二维码或空格）后立即发布

import rospy
import cv2
import numpy as np
import json
import subprocess
import threading
import time
from itertools import combinations, permutations
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pyzbar import pyzbar as _pyzbar

DECODER = "pyzbar"

# ===================== 板一载荷白名单（干扰样本判据）=====================
# 规则 P21/P23：体检区只有 A/B/C 三个窗口，二维码内容只能是
#   单窗口 A/B/C、双窗口 AB/AC/BC、三窗口 ABC —— 共七种。
# 逐字精确比对，不排序、不归一化。QR 带 Reed-Solomon 纠错，pyzbar
# 要么给原文要么什么都不给。实测裁判软件的干扰码解出来是 'ACD'，
# 肉眼与 'AC'/'ABC' 完全分不出，只有这一行比对能拦住。
LEGAL_PAYLOADS = ("A", "B", "C", "AB", "AC", "BC", "ABC")

# ===================== 逐格投票的幽灵票剔除 =====================
# 某格只在第一批解出过、之后一直 UNKNOWN 时，剔除旧的未确认票，
# 让后续清晰帧重新计票。已确认的格保留到整板发布。
VOTE_STALE_BATCHES = 3

# ===================== 调光器（2026-10-06 现场标定版）=====================
# 板子是一台自发光屏幕：整帧平均亮度被大片暗背景压低，用它判"欠曝"会把
#   镜头从合适的暗档一路顶回亮档。欠曝判据看 ROI 内高光——99 分位 < 150 才算真没光。
# 走档下限 200：再暗一档到 100 时屏内均值只剩 85.1，黑方块会被整屏吞掉。
# 单位：v4l2 exposure_absolute = 100us；档位取 10ms 整数倍，正好一个 50Hz
#   工频周期，能消屏幕 PWM/灯管的横条纹。
GOV_LADDER = [200, 250, 300, 350, 400]
GOV_SAT_OVER = 0.05    # ROI 内纯白(>=250)像素占比 >=5% 判过曝，往暗走
GOV_HI_UNDER = 150     # ROI 内 99 分位 <150 判欠曝，往亮走
GOV_MIN_EXP = 200
GOV_MAX_STEPS = 4
GOV_METER_TIMEOUT = 1.5
GOV_IDLE_RESTORE = 15.0
GOV_LEDGER = "/home/wheeltec/.qr_exposure_ledger"
GOV_DEV = "/dev/video0"


def normalize_exposure(gray, lo_pct=1.0, hi_pct=99.0):
    lo = float(np.percentile(gray, lo_pct))
    hi = float(np.percentile(gray, hi_pct))
    if hi - lo < 24.0:
        return gray.copy(), lo, hi
    out = (gray.astype(np.float32) - lo) * (255.0 / (hi - lo))
    return np.clip(out, 0, 255).astype(np.uint8), lo, hi


def binarize_variants(gray):
    blurred = cv2.bilateralFilter(gray, 5, 40, 40)
    level, otsu = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    out = [('otsu', otsu, int(level))]
    for bs, c in ((45, 12), (31, 10)):
        out.append(('adapt%d_%d' % (bs, c),
                    cv2.adaptiveThreshold(blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                          cv2.THRESH_BINARY_INV, bs, c),
                    int(level)))
    return out


DEFAULTS = {
    "grid_ratio_min": 1.10, "grid_ratio_max": 3.50,
    "white_ring_min": 0.65, "frame_thickness_min": 0.012,
    "blank_black_max": 0.025, "frame_inset": 0.08,
    "allow_full_fallback": True, "screen_min_frac": 0.15,
    "max_axis_skew": 0.30, "max_fit_error": 0.20,
}


def validate_config(cfg):
    if not (1.0 < cfg["grid_ratio_min"] < cfg["grid_ratio_max"]):
        raise ValueError("grid ratio must satisfy 1 < min < max")
    for key in ("white_ring_min", "blank_black_max", "screen_min_frac"):
        if not 0 < cfg[key] < 1:
            raise ValueError(key + " must be between 0 and 1")
    if not 0.04 <= cfg["frame_inset"] <= 0.25:
        raise ValueError("frame_inset must be in [0.04,0.25]")
    if not 0 < cfg["frame_thickness_min"] < 0.12:
        raise ValueError("frame_thickness_min must be in (0,0.12)")


def _contours(mask, mode):
    result = cv2.findContours(mask.copy(), mode, cv2.CHAIN_APPROX_SIMPLE)
    return result[-2], result[-1]


def clip_rect(rect, shape):
    h, w = shape[:2]
    x, y, rw, rh = rect[:4]
    x0, y0 = max(0, int(round(x))), max(0, int(round(y)))
    x1, y1 = min(w, int(round(x+rw))), min(h, int(round(y+rh)))
    return x0, y0, max(0, x1-x0), max(0, y1-y0)


def screen_candidates(bgr, cfg):
    """仅产生搜索范围，不把屏幕中心当网格中心；返回多个候选交由粗框验证。"""
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    regions = []
    for floor in (190, 140):
        threshold = max(floor, float(np.percentile(hsv[:, :, 2], 65)) - 35)
        mask = ((hsv[:, :, 1] < 65) & (hsv[:, :, 2] >= threshold)).astype(np.uint8)*255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        k = max(5, int(min(h, w)*0.025) | 1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
        cnts, _ = _contours(mask, cv2.RETR_EXTERNAL)
        for cnt in cnts:
            x, y, rw, rh = cv2.boundingRect(cnt)
            if rw*rh < cfg["screen_min_frac"]*w*h or not 1.05 < rw/float(rh) < 4.8:
                continue
            fill = cv2.contourArea(cnt)/max(1.0, rw*rh)
            if fill < 0.50:
                continue
            pad = max(4, int(0.035*min(rw, rh)))
            rect = clip_rect((x-pad, y-pad, rw+2*pad, rh+2*pad), bgr.shape)
            if any(sum(abs(a-b) for a, b in zip(rect, old[1])) < 0.08*(rw+rh)
                   for old in regions):
                continue
            regions.append((rw*rh*fill, rect))
    return [r for _, r in sorted(regions, reverse=True)[:3]]


def find_anchor_frames(bgr, region, cfg):
    """空心矩形 + 边厚 + 外环白背景。跨阈值合并，不预先截断到4个框。"""
    ox, oy, rw, rh = region
    roi = bgr[oy:oy+rh, ox:ox+rw]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    norm, _, _ = normalize_exposure(gray)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    candidates = []
    for mask_name, mask, level in binarize_variants(norm):
        cnts, hierarchy = _contours(mask, cv2.RETR_CCOMP)
        if hierarchy is None:
            continue
        for i, cnt in enumerate(cnts):
            if hierarchy[0][i][3] != -1:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if min(w, h) < max(16, min(rw, rh)*0.055) or max(w, h) > max(rw, rh)*0.70:
                continue
            if not 0.60 < w/float(h) < 1.75:
                continue
            rect = cv2.minAreaRect(cnt)
            area = float(cv2.contourArea(cnt))
            boxarea = rect[1][0]*rect[1][1]
            if boxarea <= 0 or area/boxarea < 0.84:
                continue
            perimeter = cv2.arcLength(cnt, True)
            if not 4 <= len(cv2.approxPolyDP(cnt, 0.035*perimeter, True)) <= 8:
                continue
            child = hierarchy[0][i][2]
            hole_area = 0.0
            while child != -1:
                hole_area = max(hole_area, float(cv2.contourArea(cnts[child])))
                child = hierarchy[0][child][0]
            hole_ratio = hole_area/max(area, 1)
            if not 0.72 < hole_ratio < 0.985:
                continue
            thickness = (1.0-np.sqrt(min(1.0, hole_ratio)))/2.0
            if thickness < cfg["frame_thickness_min"]:
                continue
            gx, gy = x+ox, y+oy
            pad = max(3, int(0.16*min(w, h)))
            rx, ry, ww, hh = clip_rect((gx-pad, gy-pad, w+2*pad, h+2*pad), bgr.shape)
            if ww < w+pad or hh < h+pad:
                continue
            ring = np.ones((hh, ww), dtype=bool)
            ring[max(0, gy-ry-1):min(hh, gy+h-ry+1),
                 max(0, gx-rx-1):min(ww, gx+w-rx+1)] = False
            pixels = hsv[ry:ry+hh, rx:rx+ww][ring]
            if len(pixels) < 20:
                continue
            white_ref = float(np.percentile(pixels[:, 2], 80))
            white_ratio = float(((pixels[:, 1] < 75) &
                                 (pixels[:, 2] >= max(65, white_ref-40))).mean())
            if white_ratio < cfg["white_ring_min"]:
                continue
            border = np.zeros(gray.shape, np.uint8)
            cv2.drawContours(border, [cnt], -1, 255, max(1, int(min(w,h)*0.02)))
            edge_dark = float(np.percentile(gray[border > 0], 25))
            if white_ref-edge_dark < 18:
                continue
            q = cv2.boxPoints(rect).astype(np.float32) + np.array([ox, oy], np.float32)
            candidates.append({"rect": (gx, gy, w, h), "center": (gx+w/2.0, gy+h/2.0),
                               "quad": q, "thickness": float(thickness),
                               "white": white_ratio, "mask": mask_name,
                               "quality": float(white_ratio+area/boxarea+thickness)})
    kept = []
    for c in sorted(candidates, key=lambda c: -c["quality"]):
        if any(np.linalg.norm(np.array(c["center"])-k["center"]) <
               0.3*min(c["rect"][2:]) for k in kept):
            continue
        kept.append(c)
    return kept[:12]


SLOTS = np.array([[0, 0], [1, 0], [0, 1], [1, 1]], dtype=np.float64)


def fit_layout(points, shape, cfg, qr_center=None):
    n = len(points)
    if n < 2 or (n == 2 and qr_center is None):
        return []
    widths = [p["rect"][2] for p in points]
    heights = [p["rect"][3] for p in points]
    fw, fh = float(np.median(widths)), float(np.median(heights))
    if max(widths)/float(min(widths)) > 1.60 or max(heights)/float(min(heights)) > 1.60:
        return []
    centers = np.array([p["center"] for p in points], np.float64)
    if qr_center is not None:
        if min(np.linalg.norm(centers-qr_center, axis=1)) < 0.60*max(fw, fh):
            return []  # 已有框内部的QR不是新增空间锚点
        centers = np.vstack([centers, qr_center])
    count = len(centers)
    solutions = []
    for ids in permutations(range(4), count):
        design = np.column_stack([np.ones(count), SLOTS[list(ids)]])
        if np.linalg.matrix_rank(design) < 3:
            continue
        fit = np.linalg.lstsq(design, centers, rcond=-1)[0]
        origin, horizontal, vertical = fit
        if horizontal[0] <= 0 or vertical[1] <= 0:
            continue
        if abs(horizontal[1]) > cfg["max_axis_skew"]*horizontal[0] or \
                abs(vertical[0]) > cfg["max_axis_skew"]*vertical[1]:
            continue
        dx, dy = float(np.linalg.norm(horizontal)), float(np.linalg.norm(vertical))
        ratio = dx/dy
        if not cfg["grid_ratio_min"] <= ratio <= cfg["grid_ratio_max"]:
            continue
        if not 1.05*fw <= dx <= 6*fw or not 1.05*fh <= dy <= 4*fh:
            continue
        residual = float(np.max(np.linalg.norm(np.dot(design, fit)-centers, axis=1)))
        if residual > cfg["max_fit_error"]*min(fw, fh):
            continue
        predicted = np.dot(np.column_stack([np.ones(4), SLOTS]), fit)
        h, w = shape[:2]
        if any(cx-fw/2 < 0 or cx+fw/2 >= w or cy-fh/2 < 0 or cy+fh/2 >= h
               for cx, cy in predicted):
            continue
        mapping = dict((ids[i]+1, p) for i, p in enumerate(points))
        solutions.append({"centers": predicted, "observed": mapping,
                          "width": fw, "height": fh, "ratio": ratio,
                          "residual": residual,
                          "score": n*10 + sum(p["quality"] for p in points)-residual/min(fw,fh),
                          "anchors": n})
    return solutions


def choose_layout(solutions):
    if not solutions:
        return None
    ranked = sorted(solutions, key=lambda x: -x["score"])
    best = ranked[0]
    for other in ranked[1:]:
        different = float(np.max(np.linalg.norm(best["centers"]-other["centers"], axis=1)))
        if different > 0.40*min(best["width"], best["height"]) and \
                best["score"]-other["score"] < 1.0:
            return None  # 两套几何近乎同分：等下一帧，不猜编号
    return best


def auxiliary_qr_centers(bgr, region):
    x, y, w, h = region
    g = cv2.cvtColor(bgr[y:y+h, x:x+w], cv2.COLOR_BGR2GRAY)
    g, _, _ = normalize_exposure(g)
    scale = min(2.0, 1400.0/max(w, h))
    found = _decode(cv2.resize(g, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC))
    return [(x+(qx+qw/2.0)/scale, y+(qy+qh/2.0)/scale)
            for raw, qx, qy, qw, qh in found if raw is not None][:8]


def locate_board(bgr, cfg, use_screen=True):
    regions = [(r, "screen") for r in screen_candidates(bgr, cfg)] if use_screen else []
    if cfg["allow_full_fallback"]:
        h, w = bgr.shape[:2]
        regions.append(((0, 0, w, h), "full"))
    best_count = 0
    for region, source in regions:
        candidates = find_anchor_frames(bgr, region, cfg)
        best_count = max(best_count, len(candidates))
        if len(candidates) < 2:
            continue
        solutions = []
        for n in (4, 3):
            for group in combinations(candidates, n):
                solutions.extend(fit_layout(group, bgr.shape, cfg))
            if solutions:
                break
        if not solutions:
            for qr_center in auxiliary_qr_centers(bgr, region):
                for group in combinations(candidates, 2):
                    solutions.extend(fit_layout(group, bgr.shape, cfg, qr_center))
        layout = choose_layout(solutions)
        if layout is not None:
            x, y, w, h = region
            if any(not (x <= cx < x+w and y <= cy < y+h) for cx, cy in layout["centers"]):
                continue
            layout["source"] = source
            layout["screen"] = list(region) if source == "screen" else None
            return layout, best_count
    return None, best_count


def rectify_frame(bgr, anchor):
    """实测框按 minAreaRect 四角转正，供去边框及逐格解码。"""
    pts = anchor["quad"]
    order = pts[np.argsort(pts[:, 1])]
    top = order[:2][np.argsort(order[:2, 0])]
    bottom = order[2:][np.argsort(order[2:, 0])]
    src = np.array([top[0], top[1], bottom[1], bottom[0]], np.float32)
    w = max(16, int(round(max(np.linalg.norm(src[1]-src[0]), np.linalg.norm(src[2]-src[3])))))
    h = max(16, int(round(max(np.linalg.norm(src[3]-src[0]), np.linalg.norm(src[2]-src[1])))))
    dst = np.array([[0, 0], [w-1, 0], [w-1, h-1], [0, h-1]], np.float32)
    return cv2.warpPerspective(bgr, cv2.getPerspectiveTransform(src, dst), (w, h),
                               flags=cv2.INTER_LINEAR, borderValue=(255, 255, 255))


def interior_stats(crop, cfg):
    """用框边暗度作参考；不对近乎纯白内区单独OTSU，避免把噪声分成一半黑。"""
    g = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    inset = cfg["frame_inset"]
    ix, iy = max(1, int(w*inset)), max(1, int(h*inset))
    inner = g[iy:h-iy, ix:w-ix]
    border = np.ones(g.shape, dtype=bool)
    border[iy:h-iy, ix:w-ix] = False
    dark = float(np.percentile(g[border], 15))
    white = float(np.percentile(inner, 90))
    contrast = white-dark
    if contrast < 18:
        return {"black_ratio": None, "contrast": round(contrast, 2), "blank": False}
    threshold = dark + 0.55*contrast
    black = float((inner < threshold).mean())
    return {"black_ratio": round(black, 4), "contrast": round(contrast, 2),
            "blank": black < cfg["blank_black_max"]}


def cell_interiors(bw, lo_frac=0.06, hi_frac=0.55):
    H, W = bw.shape[:2]
    cnts, hier = _contours(bw, cv2.RETR_CCOMP)
    if hier is None:
        return []
    hier = hier[0]
    side_lo, side_hi = lo_frac * min(H, W), hi_frac * min(H, W)
    out = []
    for i, cnt in enumerate(cnts):
        if hier[i][3] == -1:                      # 只要 level-1 的孔，外轮廓不是格子
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        if not (side_lo <= min(w, h) <= side_hi):
            continue
        if not (0.5 <= w / float(h) <= 2.5):
            continue
        peri = cv2.arcLength(cnt, True)
        if peri <= 0:
            continue
        approx = cv2.approxPolyDP(cnt, 0.03 * peri, True)
        if not (4 <= len(approx) <= 9):
            continue
        rw, rh = cv2.minAreaRect(cnt)[1]
        if rw <= 0 or rh <= 0 or cv2.contourArea(cnt) / (rw * rh) < 0.60:
            continue
        out.append((x, y, w, h))
    out.sort(key=lambda c: -(c[2] * c[3]))
    if not out:
        return []
    big = out[0][2] * out[0][3]
    return [c for c in out if c[2] * c[3] >= 0.35 * big][:8]


def _score_grid(q, ratio_min=1.10, ratio_max=3.50):
    x0 = min(c[0] for c in q)
    y0 = min(c[1] for c in q)
    x1 = max(c[0] + c[2] for c in q)
    y1 = max(c[1] + c[3] for c in q)
    U = float((x1 - x0) * (y1 - y0))
    if U <= 0 or (x1 - x0) < 20 or (y1 - y0) < 20:
        return None
    areas = [c[2] * c[3] for c in q]
    if max(areas) > 3.5 * min(areas):
        return None
    if sum(areas) / U < (0.62 if len(q) == 3 else 0.80):
        return None

    xm, ym = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    slots = set((0 if c[0] + c[2] / 2.0 <= xm else 1,
                 0 if c[1] + c[3] / 2.0 <= ym else 1) for c in q)
    if len(slots) != len(q) or len(set(s[0] for s in slots)) < 2 \
            or len(set(s[1] for s in slots)) < 2:
        return None

    L = [c for c in q if c[0] + c[2] / 2.0 <= xm]
    R = [c for c in q if c[0] + c[2] / 2.0 > xm]
    T = [c for c in q if c[1] + c[3] / 2.0 <= ym]
    B = [c for c in q if c[1] + c[3] / 2.0 > ym]
    dx = np.mean([c[0] + c[2]/2.0 for c in R]) - np.mean([c[0] + c[2]/2.0 for c in L])
    dy = np.mean([c[1] + c[3]/2.0 for c in B]) - np.mean([c[1] + c[3]/2.0 for c in T])
    if dy <= 0 or not ratio_min <= dx/dy <= ratio_max:
        return None
    vx = (max(c[0] + c[2] for c in L) + min(c[0] for c in R)) / 2.0
    vy = (max(c[1] + c[3] for c in T) + min(c[1] for c in B)) / 2.0
    if not (0.30 <= (vx - x0) / float(x1 - x0) <= 0.70):
        return None
    if not (0.30 <= (vy - y0) / float(y1 - y0) <= 0.70):
        return None
    return U, (x0, y0, x1 - x0, y1 - y0), vx, vy, len(q)


def locate_grid(gray, ratio_min=1.10, ratio_max=3.50):
    norm, lo, hi = normalize_exposure(gray)
    best = None
    for name, bw, level in binarize_variants(norm):
        cands = cell_interiors(bw)
        got = None
        for k in (4, 3):
            if len(cands) < k:
                continue
            for q in combinations(cands, k):
                r = _score_grid(list(q), ratio_min, ratio_max)
                if r and (got is None or r[0] > got[0]):
                    got = r
            if got:
                break
        if got is None:
            continue
        key = (got[4], got[1][2] * got[1][3])
        if best is None or key > best[0]:
            best = (key, (got[1], got[2], got[3], got[4], level, name))
        if got[4] >= 4:
            break
    return best[1] if best else None


def quadrant_rects(frame, vx, vy):
    """外框 + 十字线 -> {1:左上 2:右上 3:左下 4:右下}，编号方向和板上印的一致。"""
    x, y, w, h = frame
    vx, vy = int(vx), int(vy)
    return {1: (x, y, vx - x, vy - y),
            2: (vx, y, x + w - vx, vy - y),
            3: (x, vy, vx - x, y + h - vy),
            4: (vx, vy, x + w - vx, y + h - vy)}


def screen_region(bgr, s_max=45, v_min=190, open_k=5, close_k=15):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = ((hsv[:, :, 1] < s_max) & (hsv[:, :, 2] > v_min)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((open_k, open_k), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((close_k, close_k), np.uint8))
    cnts, _ = _contours(mask, cv2.RETR_EXTERNAL)
    if not cnts:
        return None
    x, y, w, h = cv2.boundingRect(max(cnts, key=cv2.contourArea))
    if w < 20 or h < 20:
        return None
    return (x, y, w, h)


def _decode(img):
    """仅使用pyzbar解码QR，返回载荷和矩形位置。"""
    try:
        found = _pyzbar.decode(img, symbols=[_pyzbar.ZBarSymbol.QRCODE])
    except Exception:
        return []
    out = []
    for barcode in found:
        x, y, w, h = barcode.rect
        out.append((barcode.data, int(x), int(y), int(w), int(h)))
    return out


def decode_region(bgr, rect, targets=(420,), log_tries=False, inset=0.07):
    """ROI内缩、多预处理、多尺度扫码，放大后补白色静默边。"""
    x, y, w, h = rect[:4]
    H, W = bgr.shape[:2]
    x0 = max(0, int(x + w * inset))
    x1 = min(W, int(x + w * (1.0 - inset)))
    y0 = max(0, int(y + h * inset))
    y1 = min(H, int(y + h * (1.0 - inset)))
    cw, ch = x1 - x0, y1 - y0
    if cw < 14 or ch < 14:
        return None, {"tries": [], "scale": 0.0, "rect": (x, y, w, h)}

    crop = bgr[y0:y1, x0:x1]
    cg = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    ns, lo, hi = normalize_exposure(cg)
    cs = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(4, 4)).apply(ns)
    _, ob = cv2.threshold(ns, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    ab = cv2.adaptiveThreshold(ns, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                               cv2.THRESH_BINARY, 25, 8)
    variants = [("otsu", ob, cv2.INTER_NEAREST), ("adapt", ab, cv2.INTER_NEAREST),
                ("clahe", cs, cv2.INTER_CUBIC), ("gray", cg, cv2.INTER_CUBIC)]

    tries = []
    for target in targets:
        scale = float(target) / max(1, min(cw, ch))
        for nm, img, interp in variants:
            big = cv2.resize(img, None, fx=scale, fy=scale, interpolation=interp)
            big = cv2.copyMakeBorder(big, 16, 16, 16, 16, cv2.BORDER_CONSTANT, value=255)
            found = _decode(big)
            if log_tries:
                tries.append((int(target), nm, len(found)))
            if found:
                if len(found) > 1:
                    return None, {"tries": tries, "rect": (x, y, w, h),
                                  "ambiguous": True}
                payload, bx, by, bw, bh = max(found, key=lambda t: t[3] * t[4])
                return payload, {
                    "tries": tries, "scale": round(scale, 2), "rect": (x, y, w, h),
                    "p_lo": int(lo), "p_hi": int(hi), "variant": nm, "target": int(target),
                    "qr_rect": (x0 + int((bx - 16) / scale), y0 + int((by - 16) / scale),
                                int(bw / scale), int(bh / scale))}

    return None, {"tries": tries, "scale": 0.0, "rect": (x, y, w, h),
                  "p_lo": int(lo), "p_hi": int(hi)}


try:
    _TEXT = unicode  # noqa: F821  (py2, 车上的解释器)
except NameError:
    _TEXT = str      # Python 3


def payload_to_text(raw):
    """把解码器的字节载荷归一成文本；非 UTF-8 不抛异常（那会把整个图像回调炸掉）。"""
    if raw is None:
        return u""
    if isinstance(raw, _TEXT):
        return raw
    try:
        return raw.decode("utf-8")
    except Exception:
        return raw.decode("utf-8", "replace")


def is_valid(qr_data):
    """True = 合法任务载荷；False = 干扰样本（越界字母/数字/乱码/重复/超长/空）。"""
    return qr_data in LEGAL_PAYLOADS


class VisionProcessor:

    def __init__(self):
        rospy.init_node('qr_scanner_node', anonymous=True)
        self.bridge = CvBridge()

        self.scanning_in_progress = False

        namespace = rospy.get_namespace().strip("/")
        rospy.loginfo("qr_scanner 命名空间: [{}]  解码器: {}".format(namespace, DECODER))
        self.image_pub = rospy.Publisher("qr_result_image", Image, queue_size=10)
        self.qr_pub = rospy.Publisher("erweima_shibie/result", String, queue_size=10)
        self.status_pub = rospy.Publisher("qr_status", String, queue_size=5)

        self.screen_split = bool(rospy.get_param("~screen_split", True))
        self.screen_min_frac = float(rospy.get_param("~screen_min_frac", 0.15))
        self.grid_split = bool(rospy.get_param("~grid_split", True))
        self.vision_cfg = dict(DEFAULTS)
        for key, default in DEFAULTS.items():
            self.vision_cfg[key] = rospy.get_param("~" + key, default)
        validate_config(self.vision_cfg)
        self.last_layout = {}
        self.scan_generation = 0
        targets = rospy.get_param("~decode_targets", [240, 420, 720])
        self.decode_targets = tuple(int(t) for t in targets)
        self.settle_delay = float(rospy.get_param("~settle_delay", 1.0))
        self.burst_frames = int(rospy.get_param("~burst_frames", 8))
        # 投票按"批"计：一批 = burst_frames 帧里最清晰的一帧的解码结果。
        # 码数可变，但四格都确认后才发布。
        self.required_confirmations = int(rospy.get_param("~required_confirmations", 3))
        self.min_expected_codes = int(rospy.get_param("~min_expected_codes", 1))
        self.min_expected_tasks = int(rospy.get_param("~min_expected_tasks", 0))
        # 要盖过完整一轮投票(settle+调光+若干批)，否则投到一半自己关闸
        self.scan_timeout = float(rospy.get_param("~scan_timeout", 15.0))
        # 逐格投票：pos -> [payload, 连续一致批数, 最近投票的批号]；单批漏解一格不清整轮
        self.pos_votes = {}
        self.empty_votes = {}
        self.batch_seq = 0

        self.result_history = {}
        self.burst_n = 0
        self.best_frame = None
        self.best_sharp = 0.0
        self.settle_until = 0.0

        self.last_frames = {}
        self.last_grid = None
        self.last_screen = None
        self.last_published = None
        self.last_publish_ts = 0.0
        self.interf_this_window = []
        self.frame_detail = []
        self.frame_detail_ts = 0.0
        self.gate_open_ts = 0.0
        self.last_otsu = None
        self.last_mask = None
        self.last_sharpness = None
        self.last_sat = None
        self.last_decode_s = None

        # 调光器参数（launch 既有参数名不变）
        self.gov_enable = bool(rospy.get_param("~exposure_governor", True))
        ladder = rospy.get_param("~exposure_ladder", GOV_LADDER)
        try:
            self.gov_ladder = sorted(set([int(v) for v in ladder]))
        except Exception:
            self.gov_ladder = list(GOV_LADDER)
        self.gov_min_exp = int(rospy.get_param("~exposure_min", GOV_MIN_EXP))
        self.gov_base_exp = int(rospy.get_param("~exposure_base", 300))
        self.gov_sat_over = float(rospy.get_param("~saturation_threshold", GOV_SAT_OVER))
        self.gov_hi_under = float(rospy.get_param("~highlight_threshold", GOV_HI_UNDER))
        self.gov_max_steps = int(rospy.get_param("~max_meter_steps", GOV_MAX_STEPS))
        self.gov_meter_timeout = float(rospy.get_param("~meter_timeout", GOV_METER_TIMEOUT))
        self.gov_accept_frames = int(rospy.get_param("~meter_accept_frames", 3))
        self.gov_accept_codes = int(rospy.get_param("~meter_accept_codes", 1))
        self.gov_roi_margin = float(rospy.get_param("~meter_roi_margin", 0.12))
        self.gov_settle_time = float(rospy.get_param("~exposure_settle_time", 0.15))
        self.gov_metering = False
        self.gov_steps = 0
        self.gov_exp = None
        self.gov_started = 0.0
        self.gov_last_open = 0.0
        self.gov_good_frames = 0
        self.gov_settle_until = 0.0

        self.image_sub = rospy.Subscriber("camera/image_raw", Image, self.callback,
                                          queue_size=1, buff_size=2**24)
        rospy.Subscriber("scan_state", String, self.scan_state_callback)
        rospy.Timer(rospy.Duration(0.2), self._status_tick)
        rospy.loginfo("板一识别节点已启动（锚框定位 + 四区域分割），等待导航触发... 调光=%s"
                      % ("开" if self.gov_enable else "关"))

    def scan_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception as e:
            rospy.logerr("解析 scan_state 失败: {}".format(e))
            return
        try:
            if data.get("clear_cache", False):
                self.last_frames = {}
                self.result_history.clear()
                rospy.loginfo("已清空上一轮视觉缓存与防抖历史！")

            if data.get("scanning_in_progress", False):
                # 导航端每 12s 会重发触发；车没挪动(clear_cache=False)时不重置投票，
                # 否则每 3s 清一次桶，投票永远攒不够、车就开始黄金位修正了。
                if self.scanning_in_progress and not data.get("clear_cache", False):
                    rospy.loginfo("重复触发(未挪车)，保持当前投票继续")
                    return
                self.scan_generation += 1
                self.scanning_in_progress = True
                self.result_history.clear()
                self.pos_votes = {}
                self.empty_votes = {}
                self._reset_burst()
                self.gate_open_ts = time.time()
                self.settle_until = self.gate_open_ts + self.settle_delay
                self.interf_this_window = []
                self.frame_detail = []
                rospy.loginfo("收到导航节点指令，开启闸门：先等 %.1fs 停稳，再连拍 %d 帧取最清晰的一帧"
                              % (self.settle_delay, self.burst_frames))
                if self.gov_enable:
                    self.gov_start_metering()
            else:
                self.scan_generation += 1
                self.scanning_in_progress = False
                self.gate_open_ts = 0.0
                self.gov_metering = False
                self.pos_votes = {}
                self.empty_votes = {}
                self._reset_burst()
        except Exception as e:
            rospy.logerr("处理 scan_state 失败: {}".format(e))

    def _reset_burst(self):
        self.burst_n = 0
        self.best_frame = None
        self.best_sharp = 0.0

    def process_frame(self, cv_image):
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        self.last_grid = None
        self.last_screen = None
        self.last_otsu = None
        self.last_layout = {}
        numbered, observed = {}, {}
        cfg = dict(self.vision_cfg)
        board, anchor_count = locate_board(cv_image, cfg, self.screen_split)
        inset = 0.02
        board_cx, board_cy = w // 2, h // 2

        if board is not None:
            observed = board["observed"]
            for pos in range(1, 5):
                if pos in observed:
                    numbered[pos] = tuple(int(v) for v in observed[pos]["rect"])
                else:
                    cx, cy = board["centers"][pos-1]
                    fw, fh = board["width"], board["height"]
                    numbered[pos] = clip_rect((cx-fw*0.56, cy-fh*0.56,
                                               fw*1.12, fh*1.12), cv_image.shape)
            center = np.mean(board["centers"], axis=0)
            board_cx, board_cy = int(center[0]), int(center[1])
            self.last_screen = board["screen"]
            self.last_mask = "anchor_" + board["source"]
            self.last_layout = {"anchors": board["anchors"],
                                "ratio": round(board["ratio"], 3),
                                "path": self.last_mask}

        elif self.grid_split:
            region = screen_region(cv_image) if self.screen_split else None
            searches = []
            if region is not None and region[2]*region[3] >= self.screen_min_frac*w*h:
                searches.append(region)
            if cfg["allow_full_fallback"]:
                searches.append((0, 0, w, h))
            for x, y, rw, rh in searches:
                grid = locate_grid(gray[y:y+rh, x:x+rw],
                                   cfg["grid_ratio_min"], cfg["grid_ratio_max"])
                if grid is None:
                    continue
                frame, vx, vy, cells, level, mask_name = grid
                frame = (frame[0]+x, frame[1]+y, frame[2], frame[3])
                vx, vy = int(vx+x), int(vy+y)
                numbered = quadrant_rects(frame, vx, vy)
                self.last_grid = [frame, vx, vy, cells]
                self.last_otsu = level
                self.last_mask = "inner_" + mask_name
                self.last_layout = {"anchors": anchor_count, "cells": cells,
                                    "path": self.last_mask}
                board_cx, board_cy = vx, vy
                break

        if not numbered:
            self.last_frames = {}
            self.last_mask = "NO_LAYOUT"
            self.last_layout = {"anchors": anchor_count, "path": "NO_LAYOUT"}
            return [], [], board_cx, board_cy

        self.last_frames = numbered
        results, detail = [], []
        for num in sorted(numbered):
            rect = numbered[num]
            confirmed = self.pos_votes.get(str(num))
            if confirmed and confirmed[1] >= self.required_confirmations:
                # 已连续确认的格本轮不再做多尺度解码，把时间留给尚未识别的格。
                payload = confirmed[0]
                detail.append({"pos": num, "state": "CONFIRMED",
                               "utf8": True, "legal": payload in LEGAL_PAYLOADS,
                               "name": "%s%d" % (payload, num), "tries": [],
                               "rect": rect, "color": [0, 255, 0] if payload in LEGAL_PAYLOADS else [0, 0, 255],
                               "black_ratio": None})
                continue
            stats = {"black_ratio": None, "blank": False}
            if num in observed:
                crop = rectify_frame(cv_image, observed[num])
                local_cfg = dict(cfg)
                local_cfg["frame_inset"] = min(0.20, max(
                    cfg["frame_inset"], observed[num]["thickness"]+0.03))
                stats = interior_stats(crop, local_cfg)
                ch, cw = crop.shape[:2]
                decode_rect = (0, 0, cw, ch)
                decode_image = crop
                decode_inset = local_cfg["frame_inset"]
            else:
                decode_image, decode_rect = cv_image, rect
                decode_inset = 0.0 if board is not None else inset
                x, y, rw, rh = rect
                stats = interior_stats(cv_image[y:y+rh, x:x+rw], cfg)

            if stats["blank"]:
                detail.append({"pos": num, "state": "EMPTY", "utf8": True,
                               "legal": False, "name": "", "tries": [],
                               "rect": rect, "color": [160, 160, 160],
                               "black_ratio": stats["black_ratio"]})
                continue

            payload, meta = decode_region(decode_image, decode_rect,
                                          self.decode_targets, True, decode_inset)
            text = payload_to_text(payload)
            if payload is None:
                detail.append({"pos": num, "state": "UNKNOWN", "utf8": True,
                               "legal": False, "name": "", "tries": meta["tries"],
                               "rect": rect, "color": [0, 180, 255],
                               "black_ratio": stats["black_ratio"]})
                continue

            legal = is_valid(text)
            if not legal:
                # 判干扰必须留原文：白名单是逐字精确比对，多个空格/小写/换行都会把
                # 真任务打成干扰。日志里只有 GANRAO 的话，这种误杀永远查不出来。
                rospy.logwarn((u"[板一] 方框%d 载荷 %r 不在白名单，判为干扰样本"
                               % (num, text)).encode("utf-8"))
            name = "%s%d" % (text if legal else "GANRAO", num)
            color = [0, 255, 0] if legal else [0, 0, 255]
            if not legal and num not in self.interf_this_window:
                self.interf_this_window.append(num)
            results.append(name)
            detail.append({"pos": num, "state": "NORMAL" if legal else "GANRAO",
                           "utf8": True, "legal": legal, "name": name,
                           "tries": meta["tries"], "rect": rect, "color": color,
                           "black_ratio": stats["black_ratio"]})

        rospy.loginfo("[板一] path=%s layout=%s states=%s" % (
            self.last_mask, self.last_layout, [(d["pos"], d["state"]) for d in detail]))
        return results, detail, board_cx, board_cy

    def callback(self, data):
        if not self.scanning_in_progress:
            return
        generation = self.scan_generation
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError:
            return

        if self.gov_enable and self.gov_metering:
            self.gov_meter_frame(cv_image)
            return

        now = time.time()
        if now < self.settle_until:
            return

        sharp = float(cv2.Laplacian(cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY),
                                    cv2.CV_64F).var())
        self.last_sharpness = round(sharp, 1)
        self.burst_n += 1
        if self.best_frame is None or sharp > self.best_sharp:
            self.best_sharp, self.best_frame = sharp, cv_image.copy()
        if self.burst_n < self.burst_frames:
            return
        frame = self.best_frame
        self._reset_burst()

        if frame is None or generation != self.scan_generation:
            return
        t0 = time.time()
        fgray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.last_sat = round(100.0 * float((fgray >= 250).mean()), 2)
        frame_results, frame_detail, board_cx, board_cy = self.process_frame(frame)
        took = time.time() - t0
        self.last_decode_s = round(took, 2)
        if self.last_sat >= GOV_SAT_OVER * 100.0:
            rospy.logwarn("[板一] 选中的帧过曝 sat=%.2f%%(>=250)！软件能救对比度救不回顶白，"
                          "考虑降 exposure_absolute 或打开 governor" % self.last_sat)
        rospy.loginfo("[板一] burst=%d 最清晰帧 sharp=%.0f sat=%.2f%% 解码耗时 %.2fs 框=%d 结果=%s"
                      % (self.burst_frames, self.best_sharp, self.last_sat, took,
                         len(self.last_frames), frame_results))

        # 所有标注在解码后画，避免污染二维码。
        dbg = frame.copy()
        cv2.line(dbg, (board_cx, 0), (board_cx, dbg.shape[0]), (255, 0, 0), 1)
        cv2.line(dbg, (0, board_cy), (dbg.shape[1], board_cy), (255, 0, 0), 1)
        for d in frame_detail:
            x, y, w, h = d["rect"]
            col = tuple(d.get("color") or (128, 128, 0))
            cv2.rectangle(dbg, (x, y), (x + w, y + h), col, 2)
            cv2.putText(dbg, "%d:%s" % (d["pos"], d["state"]), (x + 4, y + 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
            if d["name"]:
                cv2.putText(dbg, d["name"], (x, max(20, y - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        cv2.putText(dbg, "boxes=%d %s/%s sharp=%.0f sat=%.2f%% %.2fs"
                    % (len(self.last_frames), self.last_mask, self.last_otsu,
                       self.best_sharp,
                       self.last_sat if self.last_sat is not None else -1, took),
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        self.frame_detail = frame_detail
        self.frame_detail_ts = time.time()
        try:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(dbg, "bgr8"))
        except CvBridgeError:
            pass

        if generation != self.scan_generation or not self.scanning_in_progress:
            return

        # 逐格投票：同格载荷一致才累加，翻票清零重来。
        # 某一批漏读一格只影响那一格，已有票保留——整批一致才计数的老逻辑
        # 会因为一格偶尔解不出而永远凑不齐一致批次，是"遗漏"的主要来源。
        self.batch_seq += 1
        states = dict((d["pos"], d["state"]) for d in frame_detail)
        for pos in range(1, 5):
            if states.get(pos) == "EMPTY":
                self.empty_votes[pos] = self.empty_votes.get(pos, 0) + 1
            else:
                self.empty_votes[pos] = 0
        for name in frame_results:
            pos = name[-1]
            payload = name[:-1]
            cur = self.pos_votes.get(pos)
            if cur is None:
                self.pos_votes[pos] = [payload, 1, self.batch_seq]
            elif cur[0] == payload:
                cur[1] += 1
                cur[2] = self.batch_seq
            else:
                # py2 坑：中文 str % unicode 会按 ASCII 隐式解码整条模板并抛
                # UnicodeDecodeError。这里抛出去会中断 callback 剩下的部分——
                # 本批的票和紧随其后的发布一起没了。必须在 unicode 域格式化再 encode。
                rospy.logwarn((u"[板一] 方框%s 翻票 %s -> %s，该格重新计票"
                               % (pos, cur[0], payload)).encode("utf-8"))
                self.pos_votes[pos] = [payload, 1, self.batch_seq]

        # 剔幽灵票：尚未确认且连续漏读的格才剔除；已确认的格留到整板发布。
        for pos in [p for p, pv in self.pos_votes.items()
                    if pv[1] < self.required_confirmations and
                    self.batch_seq - pv[2] >= VOTE_STALE_BATCHES]:
            rospy.logwarn((u"[板一] 方框%s 连续%d批没再解出，剔除其 %d 张票"
                           % (pos, VOTE_STALE_BATCHES, self.pos_votes[pos][1])).encode("utf-8"))
            del self.pos_votes[pos]

        ready = dict((pos, pv[0]) for pos, pv in self.pos_votes.items()
                     if pv[1] >= self.required_confirmations)
        ready_tasks = sum(1 for payload in ready.values()
                          if payload in ("AB", "AC", "BC", "ABC"))
        # 四格逐一确认：码需连续两批一致；空格也需连续两批确认。
        # 两项任务先扫到时仍继续扫剩余格；全部确认后当批立即发布。
        all_cells_ready = all(str(pos) in ready or
                              self.empty_votes.get(pos, 0) >= self.required_confirmations
                              for pos in range(1, 5))
        if (len(ready) < self.min_expected_codes or
                ready_tasks < self.min_expected_tasks or
                not all_cells_ready):
            if self.pos_votes:
                rospy.loginfo("[板一] 逐格票况 %s，继续" %
                              dict((p, pv[1]) for p, pv in self.pos_votes.items()))
            return

        final = ["%s%s" % (ready[pos], pos) for pos in sorted(ready)]
        rospy.loginfo("[板一] %d 批逐格一致，发布: %s" % (self.required_confirmations, final))
        self.qr_pub.publish(String(data=json.dumps(final)))
        self.last_published = final
        self.last_publish_ts = time.time()
        self.scanning_in_progress = False
        self.pos_votes = {}
        self.empty_votes = {}
        self.result_history.clear()

    # ---------------- 状态话题（供 qr_viewer.py 画 HUD，只发不改） ----------------
    def _status_tick(self, ev):
        try:
            now = time.time()
            if (self.scanning_in_progress and self.gate_open_ts and
                    now - self.gate_open_ts >= self.scan_timeout):
                # 超时只重开扫码，不发布不完整板面，避免漏掉尚未解出的任务。
                self.scanning_in_progress = False
                self.gate_open_ts = 0.0
                self.gov_metering = False
                self._reset_burst()
                self.result_history.clear()
                self.pos_votes = {}
                self.empty_votes = {}
                rospy.logwarn("[板一] 扫码窗口超过 %.1fs，视觉节点已自行关闸" % self.scan_timeout)
            top = sorted(self.result_history.items(), key=lambda kv: -kv[1])[:2]
            msg = {
                "ts": now,
                "gate": bool(self.scanning_in_progress),
                "gate_age": round(now - self.gate_open_ts, 1) if self.gate_open_ts else 0.0,
                "metering": bool(self.gov_metering),
                "gov_exp": self.gov_exp,
                "gov_steps": self.gov_steps,
                "otsu": self.last_otsu,
                "mask": self.last_mask,
                "frames": sorted(self.last_frames.keys()),
                "grid": self.last_grid,
                "layout": self.last_layout,
                "screen": self.last_screen,
                "sharpness": self.last_sharpness,
                "sat": self.last_sat,
                "decode_s": self.last_decode_s,
                "burst_n": self.burst_n,
                "detail": self.frame_detail if (now - self.frame_detail_ts) < 0.5 else [],
                "vote": [[k, v] for k, v in top],
                "last_pub": self.last_published,
                "last_pub_age": round(now - self.last_publish_ts, 1) if self.last_publish_ts else None,
                "interf": list(self.interf_this_window),
                "decoder": DECODER,
            }
            self.status_pub.publish(String(data=json.dumps(msg)))
        except Exception as e:
            rospy.logwarn("qr_status 发布失败: %s" % e)

    # ---------------- 调光器（2026-10-06 现场标定版） ----------------
    def decode_multi_variant(self, cv_image, target_count=None):
        """整幅图多对比度版本解码，调光器验收用；正式解码走逐格 decode_region。"""
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        gamma_dark = np.uint8(np.clip((gray.astype(np.float32) / 255.0) ** 1.35 * 255.0, 0, 255))
        gamma_bright = np.uint8(np.clip((gray.astype(np.float32) / 255.0) ** 0.70 * 255.0, 0, 255))
        variants = (cv_image, gray, clahe, gamma_dark, gamma_bright)

        merged = []
        for variant in variants:
            try:
                decoded = _pyzbar.decode(variant, symbols=[_pyzbar.ZBarSymbol.QRCODE])
            except Exception:
                decoded = []
            for barcode in decoded:
                x, y, w, h = barcode.rect
                cx = x + w / 2.0
                cy = y + h / 2.0
                duplicate = False
                for old in merged:
                    ox, oy, ow, oh = old.rect
                    ocx = ox + ow / 2.0
                    ocy = oy + oh / 2.0
                    if abs(ocx - cx) < 35 and abs(ocy - cy) < 35:
                        duplicate = True
                        break
                if not duplicate:
                    merged.append(barcode)
            if target_count and len(merged) >= target_count:
                break
        return merged

    def meter_roi(self, cv_image):
        """取画面中央区域测光，降低大片暗背景对发光屏测光的干扰。"""
        h, w = cv_image.shape[:2]
        margin = max(0.0, min(0.40, self.gov_roi_margin))
        x0, x1 = int(w * margin), int(w * (1.0 - margin))
        y0, y1 = int(h * margin), int(h * (1.0 - margin))
        if x1 <= x0 or y1 <= y0:
            return cv_image
        return cv_image[y0:y1, x0:x1]

    def _v4l_set(self, argstr):
        subprocess.call(["v4l2-ctl", "-d", GOV_DEV, "-c", argstr])

    def _v4l_get(self, name):
        try:
            out = subprocess.check_output(["v4l2-ctl", "-d", GOV_DEV, "-C", name])
            return int(out.strip())
        except Exception:
            return None

    def _set_exposure(self, val):
        # 本机 exposure_auto 菜单只有 1=Manual / 3=Aperture Priority
        self._v4l_set("exposure_auto=1,exposure_absolute=%d" % val)
        self.gov_exp = val
        self.gov_settle_until = time.time() + self.gov_settle_time

    def _set_auto(self):
        self._v4l_set("exposure_auto=3")
        self.gov_exp = None

    def _ledger_read(self):
        try:
            with open(GOV_LEDGER) as f:
                return int(f.read().strip())
        except Exception:
            return None

    def _ledger_write(self, val):
        try:
            with open(GOV_LEDGER, "w") as f:
                f.write("%d\n" % val)
        except Exception:
            pass

    def gov_start_metering(self):
        self.gov_last_open = time.time()
        self.gov_started = time.time()
        warm = self._ledger_read()
        usable = [v for v in self.gov_ladder if v >= self.gov_min_exp]
        if not usable:
            usable = list(GOV_LADDER)
        if warm in usable:
            self._set_exposure(warm)
        else:
            # 账本为空时从人工标定的基础曝光起步，避免被板二/自动档的遗留值带偏。
            self._set_exposure(min(usable, key=lambda v: abs(v - self.gov_base_exp)))
        self.gov_metering = True
        self.gov_steps = 0
        self.gov_good_frames = 0
        self.result_history.clear()
        rospy.loginfo("[调光] 开窗测光开始，起点曝光=%s（账本=%s）" % (self.gov_exp, warm))
        t = threading.Thread(target=self._gov_idle_watch)
        t.setDaemon(True)
        t.start()

    def _gov_idle_watch(self):
        rospy.sleep(GOV_IDLE_RESTORE)
        # 15 秒没再开窗 = 去送样本/去板二了 → 还原自动档，板二的绝对亮度阈值不受影响
        if time.time() - self.gov_last_open >= GOV_IDLE_RESTORE - 0.5:
            self._set_auto()
            rospy.loginfo("[调光] 闲置 %.0fs，曝光已还原自动档" % GOV_IDLE_RESTORE)

    def gov_meter_frame(self, cv_image):
        now = time.time()
        if now < self.gov_settle_until:
            return
        if now - self.gov_started > self.gov_meter_timeout:
            rospy.logwarn("[调光] 测光超时 %.1fs，按当前档 %s 收尾" % (self.gov_meter_timeout, self.gov_exp))
            self.gov_finish(self.gov_exp)
            return
        roi = self.meter_roi(cv_image)
        g = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        sat = float((g >= 250).sum()) / g.size
        hi = float(np.percentile(g, 99))
        mean = float(g.mean())
        usable = [v for v in self.gov_ladder if v >= self.gov_min_exp]
        if not usable:
            usable = list(GOV_LADDER)
        idx = usable.index(self.gov_exp) if self.gov_exp in usable else 0

        if sat >= self.gov_sat_over:
            self.gov_good_frames = 0
            if idx <= 0:
                rospy.logwarn("[调光] 已到走档下限 %d 仍过曝(sat=%.1f%%)：软件到头，需降屏亮度/加遮光" % (self.gov_exp, sat * 100))
                self.gov_finish(self.gov_exp)
                return
            old = self.gov_exp
            self.gov_steps += 1
            self._set_exposure(usable[idx - 1])
            rospy.loginfo("[调光] 过曝 sat=%.1f%% mean=%.0f：%d → %d" % (sat * 100, mean, old, self.gov_exp))
            return

        if hi < self.gov_hi_under:
            self.gov_good_frames = 0
            if idx == len(usable) - 1:
                rospy.logwarn("[调光] 最高档仍没光(p99=%.0f mean=%.0f)：曝光到顶，考虑加 brightness" % (hi, mean))
                self.gov_finish(self.gov_exp)
                return
            old = self.gov_exp
            self.gov_steps += 1
            self._set_exposure(usable[idx + 1])
            rospy.loginfo("[调光] 没光 p99=%.0f mean=%.0f：%d → %d" % (hi, mean, old, self.gov_exp))
            return

        n = len(self.decode_multi_variant(cv_image, self.gov_accept_codes))
        if n >= self.gov_accept_codes:
            self.gov_good_frames += 1
            if self.gov_good_frames >= self.gov_accept_frames:
                rospy.loginfo("[调光] 连续%d帧验收通过 sat=%.1f%% p99=%.0f mean=%.0f decode=%d → 锁定 %s" % (
                    self.gov_good_frames, sat * 100, hi, mean, n, self.gov_exp))
                self.gov_finish(self.gov_exp)
        elif self.gov_steps >= self.gov_max_steps:
            rospy.logwarn("[调光] 步数用尽(%d)，按当前档 %s 收尾(decode=%d)" % (self.gov_steps, self.gov_exp, n))
            self.gov_finish(self.gov_exp)
        elif idx > 0:
            # 不糊不黑却解不出：最常见是屏太亮把黑块抬白，往暗一档试
            self.gov_good_frames = 0
            old = self.gov_exp
            self.gov_steps += 1
            self._set_exposure(usable[idx - 1])
            rospy.loginfo("[调光] 亮度合格但 decode=%d：往暗试 %d → %d" % (n, old, self.gov_exp))
        else:
            rospy.logwarn("[调光] 走档下限 %d 仍解不出(decode=%d)：可能不是曝光问题，查对焦/距离/反光" % (
                self.gov_exp, n))
            self.gov_finish(self.gov_exp)

    def gov_finish(self, val):
        self.gov_metering = False
        self._ledger_write(val)
        self._reset_burst()
        self.result_history.clear()  # 调光前后的票不能混，清桶再进正常投票
        rospy.loginfo("[调光] 测光结束，锁定曝光=%s，清桶进入正常投票" % val)


if __name__ == '__main__':
    try:
        VisionProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
