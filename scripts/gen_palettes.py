#!/usr/bin/env python3
"""Writes core/src/pet_palettes.inc: the roll's generated colour palettes (eye + pupil), on top of the
hand-made ones in pet_presets.cpp. Run it again after changing anything here (it's deterministic).

Eye colours come from a walk through OKLCH (lightness, chroma, hue: equal steps look equally different).
Each gets a few kinds of pupil: a deep shade of its own hue, a contrasting hue, ink, a glow on dark
eyes, and (legendary) a different pupil in each eye. A palette's only kept if it's clearly unlike every
one kept so far (the hand-made ones first), so there are no near-twins; the threshold's searched for
the count wanted. Rarity follows from how bold it is. Names come from the colours.

    python3 scripts/gen_palettes.py [count]
"""
import math
import os

import numpy as np
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PRESETS = os.path.join(HERE, "..", "core", "src", "pet_presets.cpp")
OUT = os.path.join(HERE, "..", "core", "src", "pet_palettes.inc")


# ---- colour: sRGB <-> OKLab (Björn Ottosson's)
def srgb_to_lin(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def lin_to_srgb(c):
    return 12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055


def hex_to_oklab(h):
    r, g, b = (srgb_to_lin(((h >> s) & 255) / 255) for s in (16, 8, 0))
    l = 0.4122214708 * r + 0.5363325363 * g + 0.0514459929 * b
    m = 0.2119034982 * r + 0.6806995451 * g + 0.1073969566 * b
    s = 0.0883024619 * r + 0.2817188376 * g + 0.6299787005 * b
    l, m, s = (x ** (1 / 3) for x in (l, m, s))
    return (0.2104542553 * l + 0.7936177850 * m - 0.0040720468 * s,
            1.9779984951 * l - 2.4285922050 * m + 0.4505937099 * s,
            0.0259040371 * l + 0.7827717662 * m - 0.8086757660 * s)


def oklch_to_rgb(L, C, H):
    a, b = C * math.cos(math.radians(H)), C * math.sin(math.radians(H))
    l = (L + 0.3963377774 * a + 0.2158037573 * b) ** 3
    m = (L - 0.1055613458 * a - 0.0638541728 * b) ** 3
    s = (L - 0.0894841775 * a - 1.2914855480 * b) ** 3
    return (4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s,
            -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s,
            -0.0041960863 * l - 0.7034186147 * m + 1.7076147010 * s)


def in_gamut(rgb):
    return all(-1e-4 <= c <= 1.0001 for c in rgb)


def oklch_hex(L, C, H):
    """The colour, its chroma pulled in until it fits sRGB."""
    L = min(max(L, 0.0), 1.0)
    while C > 0 and not in_gamut(oklch_to_rgb(L, C, H)):
        C -= 0.004
    r, g, b = (round(min(max(lin_to_srgb(max(c, 0.0)), 0.0), 1.0) * 255) for c in oklch_to_rgb(L, max(C, 0), H))
    return (r << 16) | (g << 8) | b


def lab(h):
    return hex_to_oklab(h)


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def lch(h):
    L, a, b = lab(h)
    return L, math.hypot(a, b), (math.degrees(math.atan2(b, a)) + 360) % 360


# ---- names
HUES = [  # (from hue in degrees, name) in OKLCH hue
    (0, "Rose"), (12, "Red"), (24, "Coral"), (36, "Salmon"), (48, "Orange"), (60, "Apricot"), (70, "Amber"),
    (82, "Gold"), (95, "Lemon"), (108, "Olive"), (120, "Lime"), (134, "Moss"), (146, "Green"), (158, "Jade"),
    (170, "Mint"), (184, "Teal"), (198, "Aqua"), (212, "Cyan"), (226, "Sky"), (240, "Azure"), (254, "Blue"),
    (268, "Cobalt"), (280, "Indigo"), (292, "Violet"), (304, "Iris"), (316, "Grape"), (328, "Orchid"),
    (340, "Magenta"), (350, "Pink"),
]
NEUTRAL = ["Ash", "Stone", "Fog", "Pearl", "Smoke", "Slate", "Bone", "Silver"]
# other words for each, tried in turn when a name's taken
SYN = {"Rose": ["Blush", "Petal"], "Red": ["Cherry", "Ruby"], "Coral": ["Flamingo", "Reef"], "Salmon": ["Melon", "Guava"],
       "Orange": ["Tangerine", "Ember"], "Apricot": ["Peach", "Copper"], "Amber": ["Honey", "Toffee"],
       "Gold": ["Mustard", "Saffron"], "Lemon": ["Butter", "Canary"], "Olive": ["Pickle", "Khaki"], "Lime": ["Kiwi", "Pear"],
       "Moss": ["Fern", "Basil"], "Green": ["Leaf", "Clover"], "Jade": ["Emerald", "Pine"], "Mint": ["Spearmint", "Sprout"],
       "Teal": ["Lagoon", "Spruce"], "Aqua": ["Pool", "Glacier"], "Cyan": ["Ice", "Frost"], "Sky": ["Cloud", "Rain"],
       "Azure": ["Denim", "Harbor"], "Blue": ["Ocean", "Marine"], "Cobalt": ["Sapphire", "Royal"], "Indigo": ["Navy", "Dusk"],
       "Violet": ["Plum", "Amethyst"], "Iris": ["Lilac", "Wisteria"], "Grape": ["Berry", "Jam"], "Orchid": ["Fuchsia", "Peony"],
       "Magenta": ["Cerise", "Punch"], "Pink": ["Candy", "Taffy"], "Ink": ["Soot", "Night"], "Coal": ["Iron", "Raven"],
       "Smoke": ["Steel", "Pewter"], "Pearl": ["Cream", "Linen"], "Snow": ["Frost", "Chalk"], "Shade": ["Depth", "Shadow"],
       "Glint": ["Gleam", "Spark"]}


def words(w):
    return [w] + SYN.get(w, [])


def hue_name(h):
    L, C, H = lch(h)
    if C < 0.035:
        return NEUTRAL[min(int(L * len(NEUTRAL)), len(NEUTRAL) - 1)]
    name = HUES[0][1]
    for at, n in HUES:
        if H >= at:
            name = n
    return name


MODS = [  # by lightness (dark .. light), then chroma (muted .. vivid)
    ["Smoky", "Dusky", "Deep", "Velvet"],
    ["Dusty", "Muted", "True", "Vivid"],
    ["Hazy", "Soft", "Bright", "Neon"],
    ["Pale", "Pastel", "Sunny", "Glow"],
]


def modifier(h):
    L, C, _ = lch(h)
    li = 0 if L < 0.48 else 1 if L < 0.64 else 2 if L < 0.8 else 3
    ci = 0 if C < 0.06 else 1 if C < 0.12 else 2 if C < 0.2 else 3
    return MODS[li][ci]


INKS = ["Ink", "Coal", "Smoke", "Pearl", "Snow"]


def pupil_word(eye, pupil):
    L, C, _ = lch(pupil)
    if C < 0.04:
        return INKS[min(int(L * len(INKS)), len(INKS) - 1)]
    w = hue_name(pupil)
    if w == hue_name(eye):  # (its own hue, darker or paler)
        return "Shade" if L < lch(eye)[0] else "Glint"
    return w


# ---- the hand-made palettes (kept as they are, first)
def hand_made():
    src = open(PRESETS).read()
    a = src.index("static const Palette kPalettes[]")
    b = src.index("};", a)
    out = []
    for m in re.finditer(r'\{"([^"]+)",\s*(\d),\s*0x([0-9A-Fa-f]{6}),\s*0x([0-9A-Fa-f]{6})(?:,\s*0x([0-9A-Fa-f]{6}))?', src[a:b]):
        out.append((m.group(1), int(m.group(2)), int(m.group(3), 16), int(m.group(4), 16),
                    int(m.group(5), 16) if m.group(5) else -1))
    return out


# ---- candidates
def candidates():
    out = []
    Ls = [0.42, 0.52, 0.6, 0.68, 0.76, 0.84, 0.91]
    Cs = [0.05, 0.1, 0.15, 0.22, 0.3]
    for hi in range(72):
        H = hi * 5.0
        for L in Ls:
            for C in Cs:
                eye = oklch_hex(L, C, H)
                eL, eC, eH = lch(eye)
                if C > 0.12 and eC < C * 0.6:
                    continue  # (out of gamut there: it would only repeat a duller one)
                kinds = []
                far = 0.27 if eL > 0.58 else 0.92  # (the pupil at the other end of the light)
                farD = 0.2 if eL > 0.58 else 0.96
                # a deep shade of its own hue (or a pale one, on dark eyes)
                kinds.append(("deep", oklch_hex(eL - 0.42 if eL > 0.55 else eL + 0.4, min(eC * 1.2 + 0.03, 0.2), eH), -1))
                kinds.append(("deep", oklch_hex(farD, min(eC + 0.04, 0.16), eH), -1))
                # neighbouring hues, a third of the way round, and opposite
                for dh, kind in ((40, "near"), (-40, "near"), (120, "contrast"), (-120, "contrast"), (180, "contrast")):
                    kinds.append((kind, oklch_hex(far, 0.15, eH + dh), -1))
                # ink, on light eyes; a glow or cream, on dark ones
                if eL > 0.62:
                    kinds.append(("ink", oklch_hex(0.22, 0.02, eH + 20), -1))
                if eL < 0.6:
                    kinds.append(("glow", oklch_hex(0.94, 0.1, eH + 40), -1))
                    kinds.append(("glow", oklch_hex(0.97, 0.03, eH), -1))
                # each eye its own pupil (only the bolder middle eyes: they're the rarest)
                if 0.12 <= C <= 0.22 and 0.5 <= L <= 0.8 and hi % 3 == 0:
                    kinds.append(("odd", oklch_hex(far, 0.16, eH + 60), oklch_hex(far, 0.16, eH - 60)))
                for kind, pupil, pupil2 in kinds:
                    out.append((kind, eye, pupil, pupil2))
    return out


def visible(eye, pupil):  # (the pupil has to stand out from the eye)
    return dist(lab(eye), lab(pupil)) > 0.28


def key(eye, pupil, pupil2):
    e, p = lab(eye), lab(pupil)
    p2 = lab(pupil2) if pupil2 >= 0 else p
    return e + tuple(0.6 * x for x in p) + tuple(0.3 * x for x in p2)


def tier_of(kind, eye):
    L, C, _ = lch(eye)
    if kind == "odd":
        return 4
    if kind == "glow" or C > 0.24:
        return 3
    if kind == "contrast" or C > 0.18:
        return 2
    if C > 0.12 or kind in ("ink", "near"):
        return 1
    return 0


def pick(cands, ckeys, taken, thresh):
    kept = []
    keys = np.zeros((len(taken) + len(cands), 9))
    keys[:len(taken)] = taken
    nk = len(taken)
    for c, k in zip(cands, ckeys):
        if nk == 0 or np.min(np.sum((keys[:nk] - k) ** 2, axis=1)) >= thresh * thresh:
            keys[nk] = k
            nk += 1
            kept.append(c)
    return kept


def main():
    want = int(sys.argv[1]) if len(sys.argv) > 1 else 2650
    hand = hand_made()
    taken = [key(e, p, p2) for _, _, e, p, p2 in hand]
    names = {n for n, *_ in hand}
    cands = candidates()
    # (in an order that spreads the picks over every hue and lightness, not one corner first)
    cands.sort(key=lambda c: (hash((c[1], c[2])) & 0xFFFF))
    cands = [c for c in cands if visible(c[1], c[2]) and (c[3] < 0 or visible(c[1], c[3]))]
    ckeys = np.array([key(e, p, p2) for _, e, p, p2 in cands])
    taken = np.array(taken)
    lo, hi = 0.0, 0.3
    best = None
    for _ in range(16):
        mid = 0.5 * (lo + hi)
        kept = pick(cands, ckeys, taken, mid)
        if len(kept) >= want:
            best, lo = kept, mid
        else:
            hi = mid
    if best is None:
        sys.exit(f"only {len(pick(cands, ckeys, taken, 0.0))} distinct palettes to be had: ask for fewer")
    print(f"(each at least {lo:.3f} from every other)")
    kept = best[:want]
    rows = []
    for kind, eye, pupil, pupil2 in kept:
        mod = modifier(eye)
        name = None
        for ew in words(hue_name(eye)):  # (the plainest words first; others when it's taken)
            for pw in (words(pupil_word(eye, pupil)) if pupil2 < 0 else [f"{hue_name(pupil)}/{hue_name(pupil2)}"]):
                for cand in (f"{mod} {ew} {pw}", f"{ew} {pw}"):
                    if len(cand) <= 23 and cand not in names:
                        name = cand
                        break
                if name:
                    break
            if name:
                break
        if name is None:
            name = f"{mod} {hue_name(eye)} {pupil_word(eye, pupil)}"[:20]
        if name in names:  # (two alike-named: told apart by a number)
            n = 2
            while f"{name[:20]} {n}" in names:
                n += 1
            name = f"{name[:20]} {n}"
        names.add(name)
        rows.append((name, tier_of(kind, eye), eye, pupil, pupil2))
    with open(OUT, "w") as f:
        f.write("// Generated by scripts/gen_palettes.py: don't edit by hand. To change the palettes, change the\n")
        f.write("// script and run `python3 scripts/gen_palettes.py [count]` from the repo root (it needs numpy and\n")
        f.write(f"// always writes the same file for the same count; this one has {len(rows)} of them).\n")
        f.write("// Included into kPalettes in pet_presets.cpp. Each row: name, rarity tier (0 Common .. 4 Legendary),\n")
        f.write("// eye colour, pupil colour, and for odd pupils the other eye's pupil colour.\n")
        for name, tier, eye, pupil, pupil2 in rows:
            p2 = f", 0x{pupil2:06X}" if pupil2 >= 0 else ""
            f.write(f'{{"{name}", {tier}, 0x{eye:06X}, 0x{pupil:06X}{p2}}},\n')
    tiers = [0] * 5
    for r in rows:
        tiers[r[1]] += 1
    print(f"{len(rows)} palettes (+{len(hand)} hand-made), by tier {tiers} -> {os.path.normpath(OUT)}")


if __name__ == "__main__":
    main()
