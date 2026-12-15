"""Puts the labels of a scene on its picture, as STYLE.md sets out.

Usage: python label.py <picture.png>, reading <picture.png>.labels.json and <picture.png>.marks.png
that render.py wrote. It lays the marks over the picture at `THROUGH` opacity first, so those the map
hides show through it.

A label names a point (`title`) and lists the parameters of the call that fall there (`params`, pairs
of a name and its value) in the colour of its `role`: query, answer or direction. Each label takes, of
eight places round its point, near it or `REACHES` farther, the first in `PLACES` inside the picture
that keeps `CLEAR` pixels from the marks and from the labels placed before it, beside its point
before above or under it. The largest labels are placed first.
"""
import json
import math
import os
import sys

from PIL import Image, ImageDraw, ImageFont

COLOURS = {"query": (168, 120, 255), "answer": (255, 255, 255), "direction": (244, 114, 48), "refused": (255, 92, 122)}
TITLE = (230, 237, 243)
FONTS = "C:/Windows/Fonts/"
GAP = 22
COLUMN = 16
EDGE = 24
TITLE_LINE = 34
PARAM_LINE = 27
HALO = 3
SHADE = (13, 17, 23, 215)
OWN = 30
CLEAR = 24
PLACES = (0, 180, 45, 135, 315, 225, 90, 270)
REACHES = (GAP, GAP * 4)
THROUGH = 0.4

path = sys.argv[1]
with open(path + ".labels.json", encoding="utf-8") as handle:
    data = json.load(handle)
image = Image.open(path).convert("RGBA")
marks = Image.open(path + ".marks.png").convert("RGBA")
marks.putalpha(marks.getchannel("A").point(lambda a: int(a * THROUGH)))
image = Image.alpha_composite(image, marks)
layer = Image.new("RGBA", image.size, (0, 0, 0, 0))
draw = ImageDraw.Draw(layer)
title_font = ImageFont.truetype(FONTS + "seguisb.ttf", 26)
name_font = ImageFont.truetype(FONTS + "CascadiaMono.ttf", 21)
name_font.set_variation_by_name("SemiBold")
value_font = ImageFont.truetype(FONTS + "CascadiaMono.ttf", 21)


def clearance(box, points, anchor):
    """How far the nearest of the points lies outside a box, negative inside it, leaving out those
    round the point the label names, which every place round it is as near to."""
    left, top, right, bottom = box
    nearest = 1e9
    for x, y in points:
        if math.hypot(x - anchor[0], y - anchor[1]) < OWN:
            continue
        if left <= x <= right and top <= y <= bottom:
            return -1.0
        nearest = min(nearest, math.hypot(max(left - x, 0.0, x - right), max(top - y, 0.0, y - bottom)))
    return nearest


def overlap(a, b):
    return a[0] < b[2] + GAP and b[0] < a[2] + GAP and a[1] < b[3] + GAP and b[1] < a[3] + GAP


def size(label):
    params = label.get("params", [])
    names = max((draw.textlength(n, font=name_font) for n, _ in params), default=0.0)
    width = max([draw.textlength(label["title"], font=title_font)] + [names + COLUMN + draw.textlength(v, font=value_font) for _, v in params])
    return names, width, TITLE_LINE + PARAM_LINE * len(params)


placed = []
for label in sorted(data["labels"], key=lambda l: -size(l)[1] * size(l)[2]):
    tone = tuple(int(label["colour"][i:i + 2], 16) for i in (1, 3, 5)) if "colour" in label else COLOURS[label.get("role", "query")]
    params = label.get("params", [])
    names, width, height = size(label)
    x, y = label["at"]
    best, best_score = None, -1e18
    for reach, angle in [(r, a) for r in REACHES for a in PLACES]:
        dx, dy = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        left = x + dx * reach + (0.0 if dx > 0.3 else -width if dx < -0.3 else -width / 2.0)
        top = y + dy * reach + (0.0 if dy > 0.3 else -height if dy < -0.3 else -height / 2.0)
        box = (left, top, left + width, top + height)
        score = min(clearance(box, data["marks"], (x, y)), CLEAR)
        if left < EDGE or top < EDGE or box[2] > image.width - EDGE or box[3] > image.height - EDGE:
            score -= 10000.0
        score -= 5000.0 * sum(overlap(box, other) for other in placed)
        if score > best_score:
            best, best_score = box, score
    placed.append(best)
    left, top = best[0], best[1]
    draw.text((left, top), label["title"], font=title_font, fill=TITLE + (255,), stroke_width=HALO, stroke_fill=SHADE)
    row = top + TITLE_LINE
    for name, value in params:
        draw.text((left, row), name, font=name_font, fill=tone + (255,), stroke_width=HALO, stroke_fill=SHADE)
        draw.text((left + names + COLUMN, row), value, font=value_font, fill=tone + (205,), stroke_width=HALO, stroke_fill=SHADE)
        row += PARAM_LINE

Image.alpha_composite(image, layer).convert("RGB").save(path)
os.remove(path + ".labels.json")
os.remove(path + ".marks.png")
