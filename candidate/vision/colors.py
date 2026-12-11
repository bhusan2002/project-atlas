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

import re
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
    {"name": "light blue", "h": [(100, 125)], "s": (46, 149), "v": (150, 255)},
    {"name": "blue", "h": [(100, 125)], "s": (150, 255), "v": (165, 255)},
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


def brightness_gain(hsv: np.ndarray) -> float:
    """Global V gain that brings the frame's median brightness to V_TARGET (clamped)."""
    med = float(np.median(hsv[::4, ::4, 2]))
    return float(np.clip((V_TARGET / max(med, 1.0)) ** GAIN_STRENGTH, *GAIN_LIMITS))


def to_hsv(bgr: np.ndarray, gain: Optional[float] = None) -> tuple[np.ndarray, float]:
    """BGR -> HSV with brightness-normalized V. Returns (hsv, gain used)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    g = brightness_gain(hsv) if gain is None else gain
    if abs(g - 1.0) > 0.02:
        lut = np.clip(np.arange(256) * g, 0, 255).astype(np.uint8)
        hsv[..., 2] = lut[hsv[..., 2]]
    return hsv, g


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
        m |= labels == LABEL_ID[n]
    return np.where(m, 255, 0).astype(np.uint8)


# --------------------------------------------------------------------------- object search
def find_colour_object(frame: np.ndarray, prompt: str, min_area_frac: float = 0.0015,
                       predicted_xy=None, ref_area=None, allow_fallback: bool = False,
                       max_area_frac: float = 0.2) -> Optional[dict]:
    """
    Locate the best object of the prompt's colour. Candidates = connected components of the
    cleaned colour mask; score = colour purity (fraction of the component's bbox that is the
    target colour) + size + proximity to `predicted_xy`. Components larger than `max_area_frac`
    of the frame or spanning >= 90% of its width/height are treated as background, not objects.
    Strict by default: only the prompt's own shade matches ("blue" does not return a navy object);
    allow_fallback=True also accepts neighbouring shades when the exact one is absent.
    Returns None if nothing qualifies (never a guessed position).
    """
    parsed = parse_colour(prompt)
    if parsed is None:
        return None
    phrase, primary, fallback = parsed
    hsv, gain = to_hsv(frame)
    labels = classify(hsv)
    H, W = labels.shape
    min_area = max(30, int(min_area_frac * H * W))
    for names, tier in ((primary, "primary"), (fallback if allow_fallback else [], "fallback")):
        if not names:
            continue
        mask = cv2.morphologyEx(label_mask(labels, names), cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
        n, lab, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best, best_score = None, -1e9
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < min_area or area > max_area_frac * H * W or w >= 0.9 * W or h >= 0.9 * H:
                continue                                   # noise, or background region
            purity = area / float(w * h)                       # solid objects ~0.6-1, scattered texture low
            if purity < 0.25:
                continue
            size_term = min(1.0, area / (0.02 * H * W))
            score = 1.0 * purity + 0.6 * size_term
            if predicted_xy is not None:
                d = np.hypot(cents[i][0] - predicted_xy[0], cents[i][1] - predicted_xy[1]) / np.hypot(W, H)
                score -= 2.0 * d
            if ref_area:
                score -= 0.5 * abs(np.log(area / ref_area))
            if score > best_score:
                best, best_score = i, score
        if best is not None:
            x, y, w, h, area = stats[best]
            comp = np.where(lab == best, 255, 0).astype(np.uint8)
            conf = float(np.clip(0.5 + 0.5 * area / float(w * h), 0, 1)) * (1.0 if tier == "primary" else 0.75)
            return {"bbox": (int(x), int(y), int(w), int(h)), "mask": comp, "area": int(area), "colour": phrase,
                    "labels": names, "tier": tier, "confidence": round(conf, 3), "gain": round(gain, 3)}
    return None
