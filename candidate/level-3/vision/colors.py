"""
Named-colour recognition in HSV (OpenCV convention: H 0-179, S 0-255, V 0-255).

Design
  * COLOUR_RULES is an ORDERED, configurable table. Each pixel gets exactly ONE label: the first
    rule it satisfies. Achromatic colours (black / white / grey) are decided first from S and V
    only, because hue is meaningless at low saturation or low brightness. Chromatic colours then
    split by hue band AND by shade (V/S), e.g. dark blue vs blue vs light blue.
  * Red wraps around the hue circle: its rules use two hue intervals ([0,h1] and [h2,179]).
  * Brightness normalization: the frame's V channel is rescaled so its median sits at a target
    level (gain clamped to [0.6, 1.8]) before classification, so a global lighting change does
    not turn "orange" into "brown" or "white" into "grey". Shade thresholds act on normalized V.
  * PROMPT_COLOURS maps words in a prompt to a primary label set and a fallback set
    ("blue" prefers pure blue, falls back to dark/light blue only if no pure blue is present).

Thresholds were set from the HSV definitions of the colour names and checked with
test_colours.py (precision/recall on synthetic shades under several lighting conditions).
"""
from __future__ import annotations

import json
import os
import re
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

# --------------------------------------------------------------------------- configuration
# Each rule: name, hue intervals (inclusive, OpenCV 0-179; None = any hue), S range, V range.
COLOUR_RULES: list[dict] = [
    # achromatic first (hue is meaningless at low S or low V)
    {"name": "black", "h": None, "s": (0, 255), "v": (0, 45)},
    {"name": "black", "h": None, "s": (0, 90), "v": (0, 65)},
    {"name": "white", "h": None, "s": (0, 45), "v": (190, 255)},
    {"name": "grey", "h": None, "s": (0, 45), "v": (66, 189)},
    {"name": "grey", "h": None, "s": (0, 30), "v": (46, 65)},
    # reds (hue wraps around 0/179): pink = desaturated bright red, dark red = low V
    {"name": "pink", "h": [(0, 10), (160, 179)], "s": (46, 169), "v": (150, 255)},
    {"name": "dark red", "h": [(0, 7), (165, 179)], "s": (90, 255), "v": (46, 150)},
    {"name": "red", "h": [(0, 7), (165, 179)], "s": (170, 255), "v": (151, 255)},
    # browns / oranges / yellows (brown = dark orange)
    {"name": "brown", "h": [(8, 22)], "s": (80, 255), "v": (46, 184)},
    {"name": "orange", "h": [(8, 20)], "s": (120, 255), "v": (185, 255)},
    {"name": "yellow", "h": [(21, 35)], "s": (90, 255), "v": (170, 255)},
    {"name": "brown", "h": [(23, 32)], "s": (80, 255), "v": (46, 169)},      # olive/khaki
    # greens
    {"name": "green", "h": [(36, 85)], "s": (70, 255), "v": (46, 255)},
    # blues: light (cyan/sky/pale), blue (saturated, bright), dark (navy)
    {"name": "light blue", "h": [(86, 99)], "s": (60, 255), "v": (130, 255)},
    {"name": "light blue", "h": [(100, 125)], "s": (46, 179), "v": (150, 255)},
    {"name": "blue", "h": [(100, 125)], "s": (180, 255), "v": (165, 255)},
    {"name": "dark blue", "h": [(100, 130)], "s": (90, 255), "v": (46, 164)},
    {"name": "dark blue", "h": [(86, 99)], "s": (90, 255), "v": (46, 129)},
    # purples / pinks
    {"name": "purple", "h": [(126, 152)], "s": (60, 255), "v": (46, 255)},
    {"name": "pink", "h": [(153, 169)], "s": (60, 255), "v": (110, 255)},
    {"name": "purple", "h": [(153, 169)], "s": (60, 255), "v": (46, 109)},
]

COLOUR_NAMES = ["red", "dark red", "orange", "yellow", "green", "light blue", "blue", "dark blue",
                "purple", "pink", "white", "black", "grey", "brown"]
LABEL_ID = {n: i + 1 for i, n in enumerate(COLOUR_NAMES)}     # 0 = unclassified

# prompt phrase -> (primary labels, fallback labels). Longest phrases are matched first.
PROMPT_COLOURS: dict[str, tuple[list[str], list[str]]] = {
    "dark red": (["dark red"], ["red"]), "maroon": (["dark red"], ["red"]), "burgundy": (["dark red"], ["red"]),
    "crimson": (["red", "dark red"], []),
    "red": (["red"], ["dark red", "pink"]),
    "orange": (["orange"], ["brown"]),
    "yellow": (["yellow"], ["orange"]), "gold": (["yellow"], ["orange", "brown"]),
    "green": (["green"], []), "lime": (["green"], []),
    "light blue": (["light blue"], ["blue"]), "sky blue": (["light blue"], ["blue"]),
    "cyan": (["light blue"], []), "turquoise": (["light blue"], ["green"]), "teal": (["light blue", "dark blue"], ["green"]),
    "dark blue": (["dark blue"], []), "navy": (["dark blue"], []),
    "blue": (["blue"], ["dark blue", "light blue"]),
    "purple": (["purple"], ["pink"]), "violet": (["purple"], []), "magenta": (["pink", "purple"], []),
    "pink": (["pink"], ["purple"]),
    "white": (["white"], ["grey"]),
    "black": (["black"], []),
    "grey": (["grey"], ["white", "black"]), "gray": (["grey"], ["white", "black"]), "silver": (["grey", "white"], []),
    "brown": (["brown"], ["dark red", "orange"]), "tan": (["brown"], ["orange"]),
}
_PHRASES = sorted(PROMPT_COLOURS, key=len, reverse=True)

V_TARGET = 120.0
GAIN_LIMITS = (0.9, 1.6)   # darkening limited: bright scenes clip anyway, and strong darkening turns orange into brown
GAIN_STRENGTH = 0.75     # partial correction: full correction would also turn a grey object on a dark
                         # background into "white"; a partial (power 0.75) gain is a compromise between both cases


# --------------------------------------------------------------------------- core
def parse_colour(prompt: str) -> Optional[tuple[str, list[str], list[str]]]:
    """Return (phrase, primary labels, fallback labels) for the first colour phrase in the prompt."""
    text = " " + re.sub(r"[^a-z ]", " ", prompt.lower()) + " "
    text = text.replace(" navy blue ", " navy ").replace(" grey ", " grey ")
    best = None
    for ph in _PHRASES:                        # longest phrase wins ("dark blue" before "blue")
        m = re.search(rf"\b{re.escape(ph)}\b", text)
        if m and (best is None or len(ph) > len(best[0])):
            best = (ph, m.start())
    if best is None:
        return None
    prim, fb = PROMPT_COLOURS[best[0]]
    return best[0], list(prim), list(fb)


# Shade siblings: a shadowed / highlighted part of an object can fall into a neighbouring shade.
# Sibling pixels CONNECTED to a target-colour region are merged into the object mask, and the
# object's colour is then decided by majority (so a navy object with a bright highlight is not "blue").
SHADE_SIBLINGS = {
    "red": ["dark red"], "dark red": ["red"], "pink": [],
    "orange": ["brown"], "brown": ["orange"], "yellow": [],
    "green": [], "purple": [],
    "light blue": ["blue"], "blue": ["dark blue", "light blue"], "dark blue": ["blue"],
    "white": ["grey"], "grey": ["white"], "black": [],
}

# Lighting-correction configuration (deliberately mild: never repaint the object's colour)
LIGHTING = {
    "blur_ksize": 3,            # Gaussian denoise before HSV conversion (sensor noise flips hue at low S)
    "wb_strength": 0.5,         # partial white balance (50 % of the full correction) ...
    "wb_limits": (0.88, 1.12),  # ... clamped to +-12 % per channel (camera WB casts only)
    "clahe_blend": 0.5,         # 50 % CLAHE(V) blended into V (local contrast for shadows); A/B-tested:
                                # wb 0.5 + clahe 0.5 gave the best precision/recall on test_colours.py
    "clahe_clip": 2.0,
    "wb_method": "grey_world",  # white-balance reference: "grey_world" | "white_patch" (A/B: grey_world
                                # scored higher overall; white_patch keeps coloured backgrounds unchanged)
    "v_norm": "white_patch",    # brightness normalization method: "white_patch" | "median"
    "wp_limits": (0.85, 1.25),  # capped: with no white object in view, a larger boost turns a pale wall "white"
}
_CLAHE = cv2.createCLAHE(clipLimit=LIGHTING["clahe_clip"], tileGridSize=(8, 8))

MIN_OBJECT_CONFIDENCE = 0.55    # below this a candidate is reported as uncertain -> not found


def brightness_gain(hsv: np.ndarray) -> float:
    """Global V gain (clamped).
    'white_patch' (default): scale so the 97th-percentile brightness maps to 240 - independent of how
        bright the background is, and a no-op for a well-exposed scene (webcam auto-exposure).
    'median': partial correction of the median towards V_TARGET (previous method)."""
    v = hsv[::4, ::4, 2]
    if LIGHTING.get("v_norm", "white_patch") == "white_patch":
        ref = float(np.percentile(v, 97))
        return float(np.clip(240.0 / max(ref, 1.0), *LIGHTING["wp_limits"]))
    med = float(np.median(v))
    return float(np.clip((V_TARGET / max(med, 1.0)) ** GAIN_STRENGTH, *GAIN_LIMITS))


def white_balance_gains(bgr: np.ndarray) -> np.ndarray:
    """Mild per-channel BGR gains (clamped).
    'white_patch': reference = the brightest 5 % of pixels that are near-neutral (S < 90);
        a white/grey surface under a colour cast is pulled back to neutral, while a coloured
        background (beige wall, green table) is NOT treated as grey. No reference -> no correction.
    'grey_world' (default): partial grey-world on mid-tones (pulls the dominant scene colour to grey)."""
    sub = bgr[::8, ::8].reshape(-1, 3).astype(np.float32)
    if LIGHTING.get("wb_method", "grey_world") == "white_patch":
        mx, mn = sub.max(axis=1), sub.min(axis=1)
        sat = (mx - mn) / np.maximum(mx, 1.0) * 255.0
        cand = (sat < 90) & (mx > 60)
        if cand.sum() < 30:
            return np.ones(3, np.float32)
        thr = np.percentile(mx[cand], 95)
        sel = sub[cand & (mx >= thr)]
        if len(sel) < 10:
            return np.ones(3, np.float32)
        means = sel.mean(axis=0) + 1e-3
    else:
        lum = sub.mean(axis=1)
        sel = sub[(lum > 40) & (lum < 220)]
        if len(sel) < 50:
            return np.ones(3, np.float32)
        means = sel.mean(axis=0) + 1e-3
    g = (means.mean() / means) ** LIGHTING["wb_strength"]
    return np.clip(g, *LIGHTING["wb_limits"]).astype(np.float32)


def lighting_params(bgr: np.ndarray) -> dict:
    """Frame-level correction parameters (cheap; computed on a subsample). Reuse for sub-windows."""
    wb = white_balance_gains(bgr)
    small = cv2.cvtColor(np.ascontiguousarray(bgr[::8, ::8]), cv2.COLOR_BGR2HSV)
    return {"wb": wb, "v_gain": brightness_gain(small)}


def preprocess(bgr: np.ndarray, params: Optional[dict] = None, clahe: Optional[float] = None) -> tuple[np.ndarray, dict]:
    """Denoise -> mild white balance -> HSV -> brightness normalization (-> optional CLAHE on V)."""
    p = params or lighting_params(bgr)
    k = LIGHTING["blur_ksize"]
    img = cv2.GaussianBlur(bgr, (k, k), 0) if k and k > 1 else bgr
    wb = p["wb"]
    if np.any(np.abs(wb - 1.0) > 0.01):
        luts = [np.clip(np.arange(256) * wb[c], 0, 255).astype(np.uint8) for c in range(3)]
        img = cv2.merge([cv2.LUT(img[..., c], luts[c]) for c in range(3)])
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    g = p["v_gain"]
    if abs(g - 1.0) > 0.02:
        hsv[..., 2] = np.clip(np.arange(256) * g, 0, 255).astype(np.uint8)[hsv[..., 2]]
    blend = LIGHTING["clahe_blend"] if clahe is None else clahe
    if blend > 0:
        v = hsv[..., 2]
        hsv[..., 2] = cv2.addWeighted(v, 1.0 - blend, _CLAHE.apply(np.ascontiguousarray(v)), blend, 0)
    return hsv, p


def to_hsv(bgr: np.ndarray, gain: Optional[float] = None) -> tuple[np.ndarray, float]:
    """Backward-compatible: BGR -> corrected HSV. Returns (hsv, brightness gain used)."""
    params = None
    if gain is not None:
        params = {"wb": white_balance_gains(bgr), "v_gain": gain}
    hsv, p = preprocess(bgr, params)
    return hsv, p["v_gain"]


def _rule_mask(h, s, v, rule) -> np.ndarray:
    m = (s >= rule["s"][0]) & (s <= rule["s"][1]) & (v >= rule["v"][0]) & (v <= rule["v"][1])
    if rule["h"] is not None:
        hm = np.zeros_like(m)
        for lo, hi in rule["h"]:
            hm |= (h >= lo) & (h <= hi)
        m &= hm
    return m


def classify(hsv: np.ndarray) -> np.ndarray:
    """Per-pixel colour label map (uint8; 0 = unclassified, else LABEL_ID[name]). First rule wins."""
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    labels = np.zeros(h.shape, np.uint8)
    free = np.ones(h.shape, bool)
    for rule in COLOUR_RULES:
        m = _rule_mask(h, s, v, rule) & free
        labels[m] = LABEL_ID[rule["name"]]
        free &= ~m
    return labels


def label_mask(labels: np.ndarray, names: list[str]) -> np.ndarray:
    m = np.zeros(labels.shape, bool)
    for n in names:
        if n.startswith("profile:"):
            continue
        m |= labels == LABEL_ID[n]
    return np.where(m, 255, 0).astype(np.uint8)


# --------------------------------------------------------------------------- calibration profiles
PROFILE_PATH = Path(os.environ.get("VISION_COLOUR_PROFILES", Path(__file__).with_name("colour_profiles.json")))
PROFILES: dict[str, dict] = {}


def make_profile(hsv_roi: np.ndarray, name: str) -> dict:
    """Thresholds from a sampled object region: median HSV +- robust spread (10-90 percentiles)."""
    px = hsv_roi.reshape(-1, 3).astype(np.float32)
    s_med, v_med = float(np.median(px[:, 1])), float(np.median(px[:, 2]))
    prof = {"name": name, "median_hsv": None, "s": None, "v": None, "h": None,
            "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "samples": int(len(px))}
    s_lo, s_hi = np.percentile(px[:, 1], [10, 90])
    v_lo, v_hi = np.percentile(px[:, 2], [10, 90])
    if s_med < 45 or v_med < 50:                       # achromatic sample: hue is meaningless
        h_rng, h_med = None, None
    else:
        # circular median of hue (handles red wrap-around): rotate so the median sits at 90
        hue = px[:, 0]
        ang = hue * (2 * np.pi / 180.0)
        h_mean = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180
        rot = (hue - h_mean + 90) % 180
        r_lo, r_med, r_hi = np.percentile(rot, [10, 50, 90])
        h_med = float((r_med + h_mean - 90) % 180)
        half = float(np.clip(max(r_med - r_lo, r_hi - r_med) * 1.5, 5, 18))
        lo, hi = h_med - half, h_med + half
        if lo < 0:
            h_rng = [[0, int(hi)], [int(180 + lo), 179]]
        elif hi > 179:
            h_rng = [[int(lo), 179], [0, int(hi - 180)]]
        else:
            h_rng = [[int(lo), int(hi)]]
    prof["median_hsv"] = [None if h_med is None else round(h_med, 1), round(s_med, 1), round(v_med, 1)]
    prof["h"] = h_rng
    prof["s"] = [int(max(0, s_lo - 30)), int(min(255, s_hi + 30)) if h_rng is None else 255]
    prof["v"] = [int(max(0, v_lo - 45)), int(min(255, v_hi + 45))]
    return prof


def _register_profiles() -> None:
    global _PHRASES
    for k in [k for k, v in PROMPT_COLOURS.items() if v[0] and v[0][0].startswith("profile:")]:
        del PROMPT_COLOURS[k]
    for name in PROFILES:
        PROMPT_COLOURS[name.lower()] = ([f"profile:{name}"], [])
    _PHRASES = sorted(PROMPT_COLOURS, key=len, reverse=True)


def load_profiles(path: Optional[Path] = None) -> dict:
    """Load saved calibrated profiles (if the file exists). Profile names become prompt words."""
    p = Path(path or PROFILE_PATH)
    PROFILES.clear()
    if p.exists():
        try:
            PROFILES.update(json.loads(p.read_text()))
        except (json.JSONDecodeError, OSError):
            pass
    _register_profiles()
    return PROFILES


def save_profile(profile: dict, path: Optional[Path] = None) -> Path:
    p = Path(path or PROFILE_PATH)
    data = json.loads(p.read_text()) if p.exists() else {}
    data[profile["name"]] = profile
    p.write_text(json.dumps(data, indent=2))
    load_profiles(p)
    return p


def target_mask(hsv: np.ndarray, names: list[str], labels: Optional[np.ndarray] = None) -> np.ndarray:
    """uint8 mask of pixels matching any of `names` (built-in labels and/or calibrated profiles)."""
    out = np.zeros(hsv.shape[:2], np.uint8)
    builtin = [n for n in names if not n.startswith("profile:")]
    if builtin:
        out |= label_mask(classify(hsv) if labels is None else labels, builtin)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    for n in names:
        if n.startswith("profile:") and n[8:] in PROFILES:
            out[_rule_mask(h, s, v, PROFILES[n[8:]])] = 255
    return out


# --------------------------------------------------------------------------- object search
_K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
_K7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


def split_touching(comp: np.ndarray, min_area: int) -> list[np.ndarray]:
    """Separate touching objects in one component (distance-transform markers + watershed)."""
    x, y, w, h = cv2.boundingRect(comp)
    roi = comp[y:y + h, x:x + w]
    dist = cv2.distanceTransform(roi, cv2.DIST_L2, 5)
    if dist.max() < 4:
        return [comp]
    _, cores = cv2.threshold(dist, 0.55 * dist.max(), 255, cv2.THRESH_BINARY)
    n, markers = cv2.connectedComponents(cores.astype(np.uint8))
    if n <= 2:
        return [comp]
    markers = markers + 1
    markers[roi == 0] = 0
    ws = cv2.watershed(cv2.merge([roi, roi, roi]), markers.astype(np.int32))
    parts = []
    for k in range(2, n + 1):
        part = np.zeros_like(comp)
        part[y:y + h, x:x + w][ws == k] = 255
        if cv2.countNonZero(part) >= min_area:
            parts.append(part)
    return parts if len(parts) >= 2 else [comp]


def find_colour_object(frame: np.ndarray, prompt: str, min_area_frac: float = 0.0015,
                       predicted_xy=None, ref_area=None, allow_fallback: bool = False,
                       max_area_frac: float = 0.2, min_confidence: float = MIN_OBJECT_CONFIDENCE,
                       return_all: bool = False) -> Optional[dict]:
    """
    Locate the best object of the prompt's colour.
      1. corrected HSV -> per-pixel labels -> target mask (+ connected shade-sibling pixels, e.g. the
         shadowed side of a blue object that reads "dark blue") -> open/close
      2. connected components; touching objects split by watershed; background regions rejected
         (> max_area_frac of the frame, spanning >= 90 % of width/height, or touching 3+ borders)
      3. per candidate: colour fraction (target pixels / object pixels, majority vote), solidity
         (area / convex hull), size, and distance to `predicted_xy` (previous track position)
      4. confidence = 0.5*colour_fraction + 0.3*solidity + 0.2*size; below `min_confidence` the
         candidate is UNCERTAIN and is not returned (never a guessed position).
    """
    parsed = parse_colour(prompt)
    if parsed is None:
        return None
    phrase, primary, fallback = parsed
    hsv, params = preprocess(frame)
    labels = classify(hsv)
    H, W = labels.shape
    min_area = max(30, int(min_area_frac * H * W))
    all_cands = []
    for names, tier in ((primary, "primary"), (fallback if allow_fallback else [], "fallback")):
        if not names:
            continue
        core = target_mask(hsv, names, labels)
        core_c = cv2.morphologyEx(cv2.morphologyEx(core, cv2.MORPH_OPEN, _K3), cv2.MORPH_CLOSE, _K7)
        sibs = sorted({s for n in names for s in SHADE_SIBLINGS.get(n, [])} - set(names))
        if sibs:
            sib = cv2.morphologyEx(target_mask(hsv, sibs, labels), cv2.MORPH_OPEN, _K3)
            sn, slab, sstats, _ = cv2.connectedComponentsWithStats(sib, connectivity=8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(core_c, connectivity=8)
        cands = []
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < min_area // 2:
                continue
            region = np.where(lab == i, 255, 0).astype(np.uint8)
            if sibs and sn > 1:
                # merge SMALL sibling-shade blobs that touch this core blob (shadowed / highlighted part
                # of the same object). Large or frame-edge sibling regions are background: never merged.
                x0, y0 = max(0, x - 4), max(0, y - 4)
                x1, y1 = min(W, x + w + 4), min(H, y + h + 4)
                ring = cv2.dilate(region[y0:y1, x0:x1], _K7) > 0
                for j in np.unique(slab[y0:y1, x0:x1][ring]):
                    if j == 0:
                        continue
                    sx, sy, sw, sh, sa = sstats[j]
                    edges = (sx <= 1) + (sy <= 1) + (sx + sw >= W - 1) + (sy + sh >= H - 1)
                    if sa <= 1.5 * area and edges < 2:
                        region[slab == j] = 255
                region = cv2.morphologyEx(region, cv2.MORPH_CLOSE, _K7)
            rx, ry, rw, rh = cv2.boundingRect(region)
            rarea = cv2.countNonZero(region)
            borders = (rx <= 1) + (ry <= 1) + (rx + rw >= W - 1) + (ry + rh >= H - 1)
            if rarea < min_area or rarea > max_area_frac * H * W or rw >= 0.9 * W or rh >= 0.9 * H or borders >= 3:
                continue                                   # background region, not an object
            for part in (split_touching(region, min_area) if rarea > 4 * min_area else [region]):
                px, py, pw, ph = cv2.boundingRect(part)
                parea = cv2.countNonZero(part)
                colour_frac = cv2.countNonZero(cv2.bitwise_and(part, core)) / float(parea)
                if colour_frac < 0.5:
                    continue                               # majority is another shade
                cnts, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                hull = cv2.contourArea(cv2.convexHull(max(cnts, key=cv2.contourArea)))
                solidity = parea / hull if hull > 0 else 0.0
                size = min(1.0, parea / (0.01 * H * W))
                conf = 0.5 * colour_frac + 0.3 * min(1.0, solidity) + 0.2 * size
                if tier == "fallback":
                    conf *= 0.85
                m = cv2.moments(part, binaryImage=True)
                cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
                score = conf
                if predicted_xy is not None:
                    score -= 1.5 * np.hypot(cx - predicted_xy[0], cy - predicted_xy[1]) / np.hypot(W, H)
                if ref_area:
                    score -= 0.3 * abs(np.log(parea / ref_area))
                cands.append({"bbox": (int(px), int(py), int(pw), int(ph)), "mask": part, "area": int(parea),
                              "centroid": (round(cx, 2), round(cy, 2)), "colour": phrase, "labels": names,
                              "tier": tier, "confidence": round(float(conf), 3), "colour_fraction": round(colour_frac, 3),
                              "solidity": round(float(solidity), 3), "score": float(score),
                              "gain": round(params["v_gain"], 3), "wb": [round(float(g), 3) for g in params["wb"]]})
        all_cands += cands
        good = [c for c in cands if c["confidence"] >= min_confidence]
        if good:
            best = max(good, key=lambda c: c["score"])
            if return_all:
                best = dict(best, candidates=len(cands))
            return best
    return None


def describe_region(hsv_roi: np.ndarray) -> dict:
    """Majority colour label of a region (used by calibration / live sample evaluation)."""
    lab = classify(hsv_roi).ravel()
    counts = np.bincount(lab, minlength=len(COLOUR_NAMES) + 1)
    order = np.argsort(counts[1:])[::-1]
    total = max(1, lab.size)
    return {"label": COLOUR_NAMES[order[0]] if counts[1 + order[0]] > 0 else None,
            "fraction": round(counts[1 + order[0]] / total, 3),
            "top3": [(COLOUR_NAMES[i], round(counts[1 + i] / total, 3)) for i in order[:3] if counts[1 + i] > 0],
            "median_hsv": [int(v) for v in np.median(hsv_roi.reshape(-1, 3), axis=0)]}


load_profiles()
