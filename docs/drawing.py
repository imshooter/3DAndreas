"""The look every drawing of the README shares: the colours of each scheme, the text and the marks.

docs/bench/charts.py draws the measurements with it and docs/art/art.py the icons of the features.
Each drawing is a plain SVG that follows the colour scheme of the reader.
"""
from decimal import ROUND_HALF_UP, Decimal

WIDTH = 760
FONT = "system-ui,-apple-system,'Segoe UI',Helvetica,Arial,sans-serif"
CHAR = 6.4

STYLE = f"""
text{{font-family:{FONT};font-size:12px;fill:#191919}}
.title{{font-size:15px;font-weight:600}}
.soft{{fill:#666666}}
.strong{{font-weight:600}}
.small{{font-size:11px}}
.grid{{stroke:#e7e7e7;stroke-width:1}}
.axis{{stroke:#c2c2c2;stroke-width:1}}
.accent{{fill:#257de0}}
.context{{fill:#8c8c8c}}
.faint{{fill:#c7c7c7}}
.line{{fill:none;stroke-width:2;stroke-linecap:round;stroke-linejoin:round}}
.series1{{fill:#257de0}}.series2{{fill:#f47230}}.series3{{fill:#00b894}}
.series1-line{{stroke:#257de0}}.series2-line{{stroke:#f47230}}.series3-line{{stroke:#00b894}}
.ring{{stroke:#ffffff;stroke-width:2}}
.limit{{stroke:#666666;stroke-width:1}}
.step1{{fill:#84b9f3}}.step2{{fill:#338ced}}.step3{{fill:#1b64be}}.step4{{fill:#0e3d7e}}
.ink1{{fill:#0b0b0b}}.ink2,.ink3,.ink4{{fill:#ffffff}}
.sheet{{fill:#ffffff}}
.pen{{fill:none;stroke-width:2.5;stroke-linecap:round;stroke-linejoin:round}}
.pen-accent{{stroke:#257de0}}.pen-soft{{stroke:#8c8c8c}}.pen-faint{{stroke:#c7c7c7}}
.thin{{fill:none;stroke-width:1.5;stroke-linecap:round;stroke-linejoin:round}}
@media (prefers-color-scheme:dark){{
text{{fill:#efefef}}
.soft{{fill:#9c9c9c}}
.grid{{stroke:#303030}}
.axis{{stroke:#474747}}
.accent{{fill:#338ced}}
.context{{fill:#6e6e6e}}
.faint{{fill:#474747}}
.series1{{fill:#338ced}}.series2{{fill:#e76624}}.series3{{fill:#00a888}}
.series1-line{{stroke:#338ced}}.series2-line{{stroke:#e76624}}.series3-line{{stroke:#00a888}}
.ring{{stroke:#0d1117}}
.limit{{stroke:#9c9c9c}}
.step1{{fill:#cce3fd}}.step2{{fill:#84b9f3}}.step3{{fill:#338ced}}.step4{{fill:#1757ac}}
.ink2{{fill:#0b0b0b}}
.sheet{{fill:#0d1117}}
.pen-accent{{stroke:#338ced}}.pen-soft{{stroke:#6e6e6e}}.pen-faint{{stroke:#474747}}
}}
"""


def escape(text):
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def width_of(text, size=12):
    return len(text) * CHAR * size / 12


def number(value, digits=1):
    rounded = Decimal(str(value)).quantize(Decimal(1).scaleb(-digits), rounding=ROUND_HALF_UP)
    text = f'{rounded:,.{digits}f}'
    return text.rstrip('0').rstrip('.') if '.' in text else text


def points_of(points):
    return ' '.join(f'{x:.1f},{y:.1f}' for x, y in points)


class Drawing:
    """An SVG in the making. A subtitle puts the title and the subtitle on top of a sheet in the colour of
    the scheme, so the drawing stays readable on a page of the other scheme."""

    def __init__(self, file, title, height, subtitle=None, width=WIDTH):
        self.file = file
        self.title = title
        self.subtitle = subtitle
        self.width = width
        self.height = height
        self.parts = []

    def add(self, part):
        self.parts.append(part)

    def text(self, x, y, content, cls='', anchor='start'):
        attributes = f' class="{cls}"' if cls else ''
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}"{attributes}>{escape(content)}</text>')

    def line(self, x1, y1, x2, y2, cls):
        self.add(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" class="{cls}"/>')

    def bar(self, x, y, length, thickness, cls, radius=4):
        """A bar from a baseline at x, square there and rounded at its end."""
        if length <= 0:
            return

        r = min(radius, length, thickness / 2)
        end = x + length
        self.add(
            f'<path class="{cls}" d="M{x:.1f},{y:.1f}H{end - r:.1f}Q{end:.1f},{y:.1f} {end:.1f},{y + r:.1f}'
            f'V{y + thickness - r:.1f}Q{end:.1f},{y + thickness:.1f} {end - r:.1f},{y + thickness:.1f}H{x:.1f}Z"/>'
        )

    def block(self, x, y, length, thickness, cls, radius=4):
        self.add(f'<rect class="{cls}" x="{x:.1f}" y="{y:.1f}" width="{length:.1f}" height="{thickness:.1f}" rx="{radius}"/>')

    def circle(self, x, y, radius, cls):
        self.add(f'<circle class="{cls}" cx="{x:.1f}" cy="{y:.1f}" r="{radius:.1f}"/>')

    def dot(self, x, y, cls):
        self.add(f'<circle class="{cls} ring" cx="{x:.1f}" cy="{y:.1f}" r="4"/>')

    def path(self, points, cls):
        d = 'M' + 'L'.join(f'{x:.1f},{y:.1f}' for x, y in points)
        self.add(f'<path class="{cls}" d="{d}"/>')

    def curve(self, d, cls):
        self.add(f'<path class="{cls}" d="{d}"/>')

    def polygon(self, points, cls):
        self.add(f'<polygon class="{cls}" points="{points_of(points)}"/>')

    def write(self):
        head = (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" '
            f'viewBox="0 0 {self.width} {self.height}" role="img" aria-label="{escape(self.title)}">'
            f'<title>{escape(self.title)}</title><style>{STYLE}</style>'
        )

        if self.subtitle is not None:
            head += (
                f'<rect class="sheet" width="{self.width}" height="{self.height}" rx="6"/>'
            )
            head += (
                f'<text x="24" y="30" class="title">{escape(self.title)}</text>'
                f'<text x="24" y="50" class="soft">{escape(self.subtitle)}</text>'
            )

        with open(self.file, 'w', encoding='utf-8', newline='\n') as out:
            out.write(head + ''.join(self.parts) + '</svg>\n')
