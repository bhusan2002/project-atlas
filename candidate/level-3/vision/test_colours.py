#!/usr/bin/env python3
"""
Colour-recognition and robustness tests (offline, synthetic, exact ground truth).

  A. Confusable pairs        dark blue vs blue, orange vs yellow, white vs grey, black vs dark blue,
                             red vs dark red vs pink, brown vs orange, light blue vs blue
  B. Palette scenes          all 14 colours (random shades) in one frame, every colour queried
  C. Absence                 query a colour that is NOT in the scene -> must return nothing
  D. Similar backgrounds     target on a background of a neighbouring shade
  E. Multiple objects        two same-colour objects + look-alike distractor -> one of the targets
  F. Lighting                every scene repeated at 1.0x, 0.6x (dim), 1.25x (bright), uneven gradient
  G. Tracking                orange target with a yellow distractor passing close by, partial
                             occlusion, full disappearance and recovery (pipeline + mock grounder)

Object-level metrics per colour:  TP = returned box IoU >= 0.5 with a true object of that colour,
FP = returned something else (wrong object, or anything when the colour is absent),
FN = target present but missed. precision = TP/(TP+FP), recall = TP/(TP+FN).
Pixel metrics (on TPs): mask precision/recall vs the rendered object mask.
"""
from __future__ import annotations

import json
import math
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from colors import COLOUR_NAMES, describe_region, find_colour_object, preprocess  # noqa: E402
from grounder import MockGrounder  # noqa: E402
from pipeline import VisionPipeline  # noqa: E402

W, H = 640, 480
OUT = HERE / "out"

# Representative shades per colour name (BGR). Several per class, chosen from common colour charts.
SHADES = {
    "red": [(30, 30, 220), (40, 40, 200), (0, 0, 255), (60, 20, 230)],
    "dark red": [(20, 20, 120), (30, 20, 140), (10, 10, 100), (40, 30, 130)],
    "orange": [(0, 140, 255), (30, 120, 240), (0, 165, 255), (20, 130, 250)],
    "yellow": [(0, 230, 255), (60, 220, 240), (0, 215, 230), (40, 240, 250)],
    "green": [(40, 180, 40), (0, 120, 0), (80, 200, 120), (50, 160, 90)],
    "light blue": [(250, 200, 120), (235, 206, 135), (240, 190, 100), (230, 220, 150)],
    "blue": [(255, 60, 0), (230, 90, 20), (220, 100, 30), (255, 80, 40)],
    "dark blue": [(128, 0, 0), (110, 30, 10), (90, 40, 20), (130, 50, 25)],
    "purple": [(128, 0, 128), (200, 60, 140), (140, 40, 100), (180, 80, 150)],
    "pink": [(180, 105, 255), (203, 192, 255), (147, 20, 255), (190, 150, 250)],
    "white": [(245, 245, 245), (235, 238, 238), (250, 250, 255), (240, 245, 240)],
    "grey": [(128, 128, 128), (160, 160, 160), (100, 100, 105), (140, 135, 135)],
    "black": [(15, 15, 15), (30, 30, 30), (25, 20, 20), (10, 15, 12)],
    "brown": [(19, 69, 139), (30, 80, 140), (45, 82, 160), (20, 60, 110)],
}
PAIRS = [("dark blue", "blue"), ("orange", "yellow"), ("white", "grey"), ("black", "dark blue"),
         ("red", "orange"), ("purple", "blue"), ("red", "dark red"), ("red", "pink"), ("brown", "orange"),
         ("light blue", "blue"), ("purple", "pink")]
# lighting / camera conditions: global gain, gradient, cast shadow, white-balance casts, indoor
LIGHTING = {"normal": 1.0, "dim 0.6x": 0.6, "bright 1.25x": 1.25, "uneven": "gradient", "shadow": "shadow",
            "warm WB": "warm", "cool WB": "cool", "indoor": "indoor"}


def background(rng, tint=None) -> np.ndarray:
    """Default: beige wall tone (S~62) that stays outside all 14 named colours after correction."""
    base = np.full((H, W, 3), tint if tint is not None else (140, 170, 185), np.float32)
    tex = cv2.GaussianBlur(rng.normal(0, 8, (H, W)).astype(np.float32), (0, 0), 4)[..., None]
    return np.clip(base + tex, 0, 255).astype(np.uint8)


def draw(img, gt, colour, bgr, rng, slot):
    """Draw a rotated rectangle or ellipse with mild texture; record its mask in gt."""
    cx, cy = slot
    w, h = int(rng.integers(50, 80)), int(rng.integers(35, 60))
    m = np.zeros((H, W), np.uint8)
    if rng.random() < 0.5:
        cv2.fillPoly(m, [cv2.boxPoints(((cx, cy), (w, h), float(rng.uniform(0, 180)))).astype(np.int32)], 255)
    else:
        cv2.ellipse(m, (int(cx), int(cy)), (w // 2, h // 2), float(rng.uniform(0, 180)), 0, 360, 255, -1)
    px = m > 0
    shade = np.array(bgr, np.float32) + rng.normal(0, 5, (int(px.sum()), 3))
    img[px] = np.clip(shade, 0, 255).astype(np.uint8)
    gt.append({"colour": colour, "mask": m, "bbox": cv2.boundingRect(m)})


_SHADOW = None


def light(img, mode) -> np.ndarray:
    global _SHADOW
    f = img.astype(np.float32)
    if mode == "gradient":
        f = f * np.linspace(0.65, 1.2, W, dtype=np.float32)[None, :, None]
    elif mode == "shadow":                     # soft diagonal cast shadow over ~45 % of the frame (x0.55)
        if _SHADOW is None:
            m = np.zeros((H, W), np.float32)
            cv2.fillPoly(m, [np.array([[0, 0], [330, 0], [230, H], [0, H]], np.int32)], 1.0)
            _SHADOW = (1.0 - 0.45 * cv2.GaussianBlur(m, (0, 0), 12))[..., None]
        f = f * _SHADOW
    elif mode == "warm":                       # tungsten-like camera cast (BGR gains)
        f = f * np.array([0.82, 1.0, 1.12], np.float32)
    elif mode == "cool":
        f = f * np.array([1.12, 1.0, 0.85], np.float32)
    elif mode == "indoor":                     # warm + dim
        f = f * np.array([0.85, 1.0, 1.08], np.float32) * 0.75
    else:
        f = f * mode
    return np.clip(f, 0, 255).astype(np.uint8)


def iou(a, b) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    return inter / float(aw * ah + bw * bh - inter + 1e-9)


SLOTS = [(x, y) for y in (80, 200, 320, 420) for x in (70, 190, 320, 450, 570)]


class Scorer:
    def __init__(self):
        self.c = defaultdict(lambda: defaultdict(int))
        self.pix_p, self.pix_r = defaultdict(list), defaultdict(list)
        self.errors = []

    def query(self, img, gt, colour, ctx):
        hit = find_colour_object(img, f"the {colour} object")
        targets = [g for g in gt if g["colour"] == colour]
        stats = self.c[colour]
        if not targets:
            stats["absent"] += 1
            if hit is None:
                stats["TN"] += 1
            else:
                stats["FP"] += 1
                stats["FP_absent"] += 1
                self.errors.append(f"{ctx}: '{colour}' absent but returned {hit['labels']} {hit['bbox']}")
            return
        stats["present"] += 1
        if hit is None:
            stats["FN"] += 1
            self.errors.append(f"{ctx}: '{colour}' missed")
            return
        best = max(targets, key=lambda g: iou(hit["bbox"], g["bbox"]))
        if iou(hit["bbox"], best["bbox"]) >= 0.5:
            stats["TP"] += 1
            pm, gm = hit["mask"] > 0, best["mask"] > 0
            self.pix_p[colour].append((pm & gm).sum() / max(pm.sum(), 1))
            self.pix_r[colour].append((pm & gm).sum() / max(gm.sum(), 1))
        else:
            stats["FP"] += 1
            stats["FN"] += 1
            wrong = max(gt, key=lambda g: iou(hit["bbox"], g["bbox"]))
            self.errors.append(f"{ctx}: '{colour}' returned the {wrong['colour']} object instead")

    def table(self):
        rows, T = [], defaultdict(int)
        for col in COLOUR_NAMES:
            s = self.c[col]
            for k in ("TP", "FP", "FN", "TN", "FP_absent", "absent", "present"):
                T[k] += s[k]
            rows.append(self._row(col, s, self.pix_p[col], self.pix_r[col]))
        allp = [v for l in self.pix_p.values() for v in l]
        allr = [v for l in self.pix_r.values() for v in l]
        rows.append(self._row("ALL", T, allp, allr))
        return rows

    @staticmethod
    def _row(name, s, pp, pr):
        tp, fp, fn = s["TP"], s["FP"], s["FN"]
        return {"colour": name, "TP": tp, "FP": fp, "FN": fn, "TN": s["TN"],
                "precision": round(tp / (tp + fp), 3) if tp + fp else None,
                "recall": round(tp / (tp + fn), 3) if tp + fn else None,
                "false_positive_rate_absent": round(s["FP_absent"] / s["absent"], 3) if s["absent"] else None,
                "pixel_precision": round(float(np.mean(pp)), 3) if pp else None,
                "pixel_recall": round(float(np.mean(pr)), 3) if pr else None}


def run_confusion() -> dict:
    """14x14 confusion matrix: true colour vs majority label of the object's pixels after lighting
    correction, over 4 shades x 8 lighting conditions x 2 placements (inner pixels, edges excluded)."""
    idx = {c: i for i, c in enumerate(COLOUR_NAMES)}
    mat = np.zeros((len(COLOUR_NAMES), len(COLOUR_NAMES) + 1), int)        # last column = unclassified
    per_light = defaultdict(lambda: [0, 0])
    rng = np.random.default_rng(11)
    for lname, lmode in LIGHTING.items():
        for place in range(2):
            img, gt = background(rng), []
            order = list(rng.permutation(len(SLOTS)))
            for shade_i in range(4):
                img, gt = background(rng), []
                for k, col in enumerate(COLOUR_NAMES):
                    draw(img, gt, col, SHADES[col][shade_i], rng, SLOTS[order[(k + place * 7) % len(SLOTS)]])
                lit = light(img, lmode)
                hsv, _ = preprocess(lit)
                for g in gt:
                    inner = cv2.erode(g["mask"], np.ones((5, 5), np.uint8)) > 0
                    d = describe_region(hsv[inner][None, ...])
                    pred = d["label"]
                    j = idx[pred] if pred in idx else len(COLOUR_NAMES)
                    mat[idx[g["colour"]], j] += 1
                    per_light[lname][0] += pred == g["colour"]
                    per_light[lname][1] += 1
    acc = {k: round(v[0] / v[1], 3) for k, v in per_light.items()}
    return {"labels": COLOUR_NAMES + ["(none)"], "matrix": mat.tolist(),
            "accuracy": round(float(np.trace(mat[:, :-1]) / mat.sum()), 3), "accuracy_by_lighting": acc}


def run_webcam_samples() -> dict | None:
    """Real camera samples saved by `colour_live.py sample` (samples/*.png + .json with roi & true colour)."""
    sdir = HERE / "samples"
    metas = sorted(sdir.glob("*.json")) if sdir.exists() else []
    if not metas:
        return None
    rows, ok = [], 0
    for mpath in metas:
        meta = json.loads(mpath.read_text())
        img = cv2.imread(str(mpath.with_suffix(".png")))
        if img is None:
            continue
        x, y, w, h = meta["roi"]
        hsv, _ = preprocess(img)
        d = describe_region(hsv[y:y + h, x:x + w])
        hit = find_colour_object(img, f"the {meta['colour']} object")
        found_ok = hit is not None and iou(hit["bbox"], (x, y, w, h)) >= 0.3
        ok += d["label"] == meta["colour"]
        rows.append({"file": mpath.stem, "true": meta["colour"], "pixel_majority": d["label"], "top3": d["top3"],
                     "detected": found_ok})
    return {"samples": len(rows), "majority_correct": ok, "detected": sum(r["detected"] for r in rows), "rows": rows}


def run_static(seeds: int = 3) -> dict:
    per_light = {}
    overall = Scorer()
    simbg_all = Scorer()          # same/near-shade backgrounds: reported separately (known-hard case)
    for lname, lmode in LIGHTING.items():
        sc = Scorer()
        simbg = Scorer()
        for seed in range(seeds):
            rng = np.random.default_rng(100 + seed)
            # A. confusable pairs (both present, each queried)
            for a, b in PAIRS:
                img, gt = background(rng), []
                draw(img, gt, a, SHADES[a][int(rng.integers(4))], rng, SLOTS[6])
                draw(img, gt, b, SHADES[b][int(rng.integers(4))], rng, SLOTS[8])
                img = light(img, lmode)
                for col in (a, b):
                    for s in (sc, overall):
                        s.query(img, gt, col, f"[{lname}] pair {a}/{b} seed{seed}")
            # B + C. palette with every colour; then palette without colour X, query X
            order = list(rng.permutation(len(SLOTS)))
            img, gt = background(rng), []
            for k, col in enumerate(COLOUR_NAMES):
                draw(img, gt, col, SHADES[col][int(rng.integers(4))], rng, SLOTS[order[k]])
            img = light(img, lmode)
            for col in COLOUR_NAMES:
                for s in (sc, overall):
                    s.query(img, gt, col, f"[{lname}] palette seed{seed}")
            for missing in COLOUR_NAMES[seed::seeds]:
                img, gt = background(rng), []
                for k, col in enumerate(c for c in COLOUR_NAMES if c != missing):
                    draw(img, gt, col, SHADES[col][int(rng.integers(4))], rng, SLOTS[order[k]])
                img = light(img, lmode)
                for s in (sc, overall):
                    s.query(img, gt, missing, f"[{lname}] absence seed{seed}")
            # D. similar-coloured backgrounds
            # neighbouring-shade backgrounds: brownish-orange, light grey, desaturated navy, dark red, grey
            for target, tint in (("orange", (40, 100, 170)), ("white", (180, 180, 180)), ("dark blue", (90, 70, 60)),
                                 ("red", (60, 60, 150)), ("green", (120, 125, 118)), ("black", (70, 60, 55)),
                                 ("yellow", (40, 150, 200))):
                img, gt = background(rng, tint), []
                draw(img, gt, target, SHADES[target][int(rng.integers(4))], rng, SLOTS[7])
                img = light(img, lmode)
                for s in (simbg, simbg_all):
                    s.query(img, gt, target, f"[{lname}] similar-bg {target} seed{seed}")
            # E. multiple objects: 2 targets + look-alike distractor
            for target, other in (("dark blue", "blue"), ("orange", "yellow"), ("grey", "white")):
                img, gt = background(rng), []
                draw(img, gt, target, SHADES[target][0], rng, SLOTS[5])
                draw(img, gt, target, SHADES[target][1], rng, SLOTS[9])
                draw(img, gt, other, SHADES[other][0], rng, SLOTS[7])
                img = light(img, lmode)
                for s in (sc, overall):
                    s.query(img, gt, target, f"[{lname}] multi {target}+{other} seed{seed}")
        per_light[lname] = sc
    return {"overall": overall, "per_light": per_light, "similar_bg": simbg_all}


# --------------------------------------------------------------------------- G. tracking
def run_tracking() -> dict:
    """Orange target, yellow distractor passing close, grey occluder, full disappearance, recovery."""
    rng = np.random.default_rng(3)
    bg = background(rng)
    N, FPS = 210, 30.0
    OCCL, ABSENT = range(70, 90), range(120, 150)
    pipe = VisionPipeline(MockGrounder(latency_s=0.3))
    recs, truth = [], []
    for i in range(N):
        t = i / FPS
        f = bg.copy()
        cx, cy = 320 + 180 * math.sin(0.8 * t), 240 + 60 * math.sin(1.6 * t)
        # yellow distractor runs alongside the target, ~70 px away (same size/shape)
        dx, dy = cx + 70 * math.cos(1.3 * t), cy + 75
        cv2.fillPoly(f, [cv2.boxPoints(((dx, dy), (70, 40), 20.0)).astype(np.int32)], (0, 220, 250))
        m = np.zeros((H, W), np.uint8)
        if i not in ABSENT:
            cv2.fillPoly(m, [cv2.boxPoints(((cx, cy), (80, 45), 30 + 40 * t)).astype(np.int32)], 255)
            f[m > 0] = (20, 130, 250)
        if i in OCCL:                                   # grey bar covers ~half of the target
            cv2.rectangle(f, (int(cx) - 60, int(cy) - 60), (int(cx) + 5, int(cy) + 60), (128, 128, 128), -1)
            m[:, : int(cx) + 6] = 0
        mm = cv2.moments(m, binaryImage=True)
        truth.append(None if mm["m00"] == 0 else (mm["m10"] / mm["m00"], mm["m01"] / mm["m00"]))
        recs.append(pipe.process_frame(f, i * 1000 / FPS, "the orange rectangular object"))
        time.sleep(1 / FPS)
    pipe.close()
    errs, on_distractor, halluc = [], 0, 0
    for r, tr in zip(recs, truth):
        if tr is None:
            halluc += r["area_px"] > 0
            continue
        if r["area_px"] > 0:
            e = math.hypot(r["centroid_px"][0] - tr[0], r["centroid_px"][1] - tr[1])
            errs.append(e)
            on_distractor += e > 40
    st = [r["status"] for r in recs]
    after = st[ABSENT.stop - 1:]
    seq = [s for k, s in enumerate(after) if k == 0 or after[k - 1] != s]
    occl_tracked = sum(recs[i]["area_px"] > 0 for i in OCCL)
    return {"frames": N, "first_tracking": st.index("TRACKING") if "TRACKING" in st else None,
            "centroid_err_mean_px": round(float(np.mean(errs)), 2) if errs else None,
            "centroid_err_p95_px": round(float(np.percentile(errs, 95)), 2) if errs else None,
            "frames_locked_on_distractor": int(on_distractor), "hallucinated_absent_frames": int(halluc),
            "occlusion_frames_with_mask": f"{occl_tracked}/{len(OCCL)}",
            "after_absence_sequence": seq[:4]}


def main(check=None) -> dict:
    own = check is None
    results = []
    if own:
        def check(name, ok, detail=""):
            results.append((name, bool(ok), detail))
            print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {detail}")
            return ok
    print("\n[colour] named-colour recognition: pairs, palettes, absence, similar backgrounds, multi-object, lighting")
    t0 = time.perf_counter()
    res = run_static()
    rows = res["overall"].table()
    print(f"    {'colour':11s} {'TP':>4s} {'FP':>4s} {'FN':>4s} {'prec':>6s} {'recall':>6s} {'FPabs':>6s} {'pixP':>6s} {'pixR':>6s}")
    for r in rows:
        f = lambda v: "  -   " if v is None else f"{v:6.3f}"
        print(f"    {r['colour']:11s} {r['TP']:4d} {r['FP']:4d} {r['FN']:4d} {f(r['precision'])} {f(r['recall'])} "
              f"{f(r['false_positive_rate_absent'])} {f(r['pixel_precision'])} {f(r['pixel_recall'])}")
    light_rows = {k: v.table()[-1] for k, v in res["per_light"].items()}
    for k, r in light_rows.items():
        print(f"    lighting {k:13s} precision={r['precision']} recall={r['recall']} FP-rate(absent)={r['false_positive_rate_absent']}")
    allr = rows[-1]
    sb = res["similar_bg"].table()[-1]
    print(f"    similar-shade backgrounds (separate, known-hard): precision={sb['precision']} recall={sb['recall']} "
          f"TP={sb['TP']} FP={sb['FP']} FN={sb['FN']}")
    check("colour: overall precision >= 0.90", allr["precision"] >= 0.90, f"{allr['precision']}")
    check("colour: overall recall >= 0.85", allr["recall"] >= 0.85, f"{allr['recall']}")
    check("colour: absent-colour false-positive rate <= 0.10", allr["false_positive_rate_absent"] <= 0.10,
          f"{allr['false_positive_rate_absent']}")
    check("colour: similar-shade backgrounds - precision >= 0.90 (misses allowed, wrong objects not)",
          (sb["precision"] or 0) >= 0.90, f"P={sb['precision']} R={sb['recall']}")
    check("colour: normal lighting precision & recall >= 0.95",
          light_rows["normal"]["precision"] >= 0.95 and light_rows["normal"]["recall"] >= 0.95,
          f"P={light_rows['normal']['precision']} R={light_rows['normal']['recall']}")
    print(f"    ({time.perf_counter() - t0:.1f}s; first errors: {res['overall'].errors[:6]})")

    conf = run_confusion()
    labs = [l[:6] for l in conf["labels"]]
    print(f"\n    confusion matrix (rows = true colour, cols = predicted majority label; {int(np.sum(conf['matrix']))} objects)")
    print("    " + " " * 11 + "".join(f"{l:>7s}" for l in labs))
    for name, row in zip(COLOUR_NAMES, conf["matrix"]):
        print(f"    {name:11s}" + "".join(f"{v:7d}" if v else "      ." for v in row))
    print(f"    object colour accuracy {conf['accuracy']}  by lighting {conf['accuracy_by_lighting']}")
    check("colour: confusion-matrix accuracy >= 0.90 (all lighting conditions)", conf["accuracy"] >= 0.90, f"{conf['accuracy']}")
    # calibration: sample a teal object (not one of the 14 names), save profile, reload, detect it
    import tempfile
    import colors as C
    rng = np.random.default_rng(5)
    img, gt = background(rng), []
    draw(img, gt, "teal", (150, 140, 20), rng, SLOTS[6])          # teal-ish BGR
    draw(img, gt, "green", SHADES["green"][1], rng, SLOTS[8])
    x, y, w, h = gt[0]["bbox"]
    hsv, _ = preprocess(img)
    prof = C.make_profile(hsv[y + h // 3:y + 2 * h // 3, x + w // 3:x + 2 * w // 3], "my teal cup")
    tmp = Path(tempfile.mkdtemp()) / "profiles.json"
    C.save_profile(prof, tmp)
    C.load_profiles(tmp)
    hit = C.find_colour_object(light(img, 0.75), "find my teal cup")
    check("calibration: profile saved, reloaded and used to detect the sampled object (dimmed 0.75x)",
          "my teal cup" in C.PROFILES and hit is not None and iou(hit["bbox"], gt[0]["bbox"]) >= 0.5,
          f"median HSV {prof['median_hsv']} H {prof['h']} -> bbox {hit and hit['bbox']} vs {gt[0]['bbox']}")
    C.load_profiles()                                              # restore the default profile file
    cam = run_webcam_samples()
    if cam is None:
        print("    webcam samples: none in samples/ (capture with: python colour_live.py sample --colour <name>)")
    else:
        print(f"    webcam samples: {cam['majority_correct']}/{cam['samples']} majority-label correct, "
              f"{cam['detected']}/{cam['samples']} detected")
        for r in cam["rows"]:
            print(f"      {r['file']}: true={r['true']} majority={r['pixel_majority']} top3={r['top3']} detected={r['detected']}")

    print("\n[tracking] orange target + yellow distractor alongside, partial occlusion, disappearance, recovery")
    tr = run_tracking()
    print(f"    {tr}")
    check("tracking: never locks onto the look-alike distractor", tr["frames_locked_on_distractor"] == 0,
          f"{tr['frames_locked_on_distractor']} frames")
    check("tracking: no mask while target absent", tr["hallucinated_absent_frames"] == 0)
    check("tracking: centroid error mean < 3 px", tr["centroid_err_mean_px"] is not None and tr["centroid_err_mean_px"] < 3,
          f"mean {tr['centroid_err_mean_px']} px, p95 {tr['centroid_err_p95_px']} px")
    check("tracking: re-acquires after disappearance (LOST -> REACQUIRING -> TRACKING)",
          tr["after_absence_sequence"][:3] == ["LOST", "REACQUIRING", "TRACKING"], f"{tr['after_absence_sequence']}")
    report = {"colour_table": rows, "per_lighting": light_rows, "similar_background": sb, "confusion": conf, "webcam_samples": cam, "tracking": tr, "errors_sample": res["overall"].errors[:30]}
    OUT.mkdir(exist_ok=True)
    (OUT / "colour_report.json").write_text(json.dumps(report, indent=2))
    if own:
        passed = sum(ok for _, ok, _ in results)
        print(f"\nCOLOUR SUMMARY: {passed}/{len(results)} checks passed -> {OUT / 'colour_report.json'}")
        sys.exit(0 if passed == len(results) else 1)
    return report


if __name__ == "__main__":
    main()
