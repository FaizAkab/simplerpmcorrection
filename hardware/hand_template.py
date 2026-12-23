"""A4 paper template for cutting the plate by hand (3 mm acrylic). Hole positions come from chassis.py."""
from pathlib import Path
import chassis as c

# Straight cuts only, apart from the two wheel notches. The tail is two diagonal cuts.
c.OUTLINE = [(-55, c.TOP), (55, c.TOP), (55, 36), (40, 36), (40, -36), (55, -36), (55, -108), (25, c.BOT),
             (-25, c.BOT), (-55, -108), (-55, -36), (-40, -36), (-40, 36), (-55, 36)]
# Zip-tie slots become 4 mm holes. Disk slots stay. Caster holes are marked from the part itself.
ties = [(x, y, 4, t) for x, y, w, h, t in c.SLOTS if t in ("motor", "xl4015", "battery")]
sensor = [(x, y + k, 3.2, t) for x, y, w, h, t in c.SLOTS if t == "sensor" for k in (-3.5, 3.5)]
c.HOLES = c.HOLES + ties + sensor
c.SLOTS = [s for s in c.SLOTS if s[4] == "disk"]

LINE = 'fill="none" stroke="#000" stroke-width="0.25"'
GUIDE = 'fill="none" stroke="#888" stroke-width="0.25" stroke-dasharray="2 1.5"'

def drill(x, y, d):
    """Hole outline plus a centre cross, in SVG coordinates."""
    return (f'<circle cx="{x}" cy="{y}" r="{d/2}" {LINE}/>'
            f'<path d="M {x-3},{y} h 6 M {x},{y-3} v 6" stroke="#000" stroke-width="0.15"/>')

def rect(x, y, w, h, stroke=LINE):
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" {stroke}/>'

def plate():
    out = ['<path d="M ' + " L ".join(f"{x},{-y}" for x, y in c.OUTLINE) + f' Z" {LINE}/>']
    for label, x, y, w, h, _ in c.PARTS:
        if label.startswith(("L298N", "ESP32", "XL4015", "Battery", "Ball")):
            out += [rect(x - w/2, -y - h/2, w, h, GUIDE), c.text(x, -y - h/2 + 5, label.split(" (")[0], 3, fill="#666")]
    out += [drill(x, -y, d) for x, y, d, _ in c.HOLES]
    for x, y, w, h, _ in c.SLOTS:                      # drill a row of holes, then file into a slot
        out.append(f'<rect x="{x-w/2}" y="{-y-h/2}" width="{w}" height="{h}" rx="{w/2}" {LINE}/>')
        out += [drill(x, -y + k, w) for k in (-8, -4, 0, 4, 8)]
    for x in (-41.6, 41.6):                            # relief holes inside the notch corners
        for y in (-34.4, 34.4):
            out.append(drill(x, -y, 3))
    out.append(c.text(0, 16, "disk slots", 3))
    return "\n".join(out)

def holder_parts():
    """6 covers (46 x 16) and 12 end blocks (8 x 16): all straight cuts."""
    out = [c.text(158, 16, "MAGNET HOLDERS", 4), c.text(158, 23, "6 covers: countersink underside", 3)]
    for i in range(6):
        y = 27 + i * 20
        out += [rect(135, y, c.HOLD_L, c.HOLD_W), drill(139, y + 8, 3.2), drill(177, y + 8, 3.2)]
    out.append(c.text(158, 153, "12 end blocks", 3))
    for i in range(12):
        x, y = 135 + (i % 4) * 12, 157 + (i // 4) * 20
        out += [rect(x, y, 8, c.HOLD_W), drill(x + 4, y + 8, 3.2)]
    return "\n".join(out)

def main():
    c.check()
    body = [rect(0, 0, 210, 297, 'fill="#fff"'),
            c.text(65, 12, "PLATE (seen from the top) - print at 100%", 4),
            f'<g transform="translate(65,125)">{plate()}</g>', holder_parts(),
            '<path d="M 55,280 h 100 M 55,277 v 6 M 155,277 v 6" stroke="#000" stroke-width="0.4"/>',
            c.text(105, 289, "This line must measure exactly 100 mm", 3.5)]
    for i, line in enumerate(["Holes: 4 mm = zip ties", "3.2 mm = screws",
                              "Dashed = where parts sit", "(do not cut)", "",
                              "Mark shield and caster", "holes from the parts."]):
        body.append(c.text(135, 232 + i * 5, line, 3, "start"))
    out = Path(__file__).parent / "hand-template.svg"
    out.write_text(c.svg(0, 0, 210, 297, "\n".join(body)))
    print("checks passed")

if __name__ == "__main__":
    main()
