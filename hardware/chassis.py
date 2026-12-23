"""Generate the wall-robot acrylic plate. Units: mm. Origin = axle centre, +y = up the wall."""
from pathlib import Path

W, TOP, BOT = 110, 105, -135
# outline with wheel notches (|x|>40, |y|<36) and a narrow tail below y=-108
OUTLINE = [(-55, TOP), (55, TOP), (55, 36), (40, 36), (40, -36), (55, -36), (55, -108), (25, -108),
           (25, BOT), (-25, BOT), (-25, -108), (-55, -108), (-55, -36), (-40, -36), (-40, 36), (-55, 36)]
HOLES, SLOTS = [], []   # (x, y, dia, tag) / (cx, cy, w, h, tag)

MAG_L, MAG_W = 30, 10                   # bar magnet, 3 thick: MEASURE before cutting
HOLD_L, HOLD_W, PITCH = 46, 16, 38      # holder outline and M3 screw spacing
# (x, y, vertical) for M1..M6
MAGNETS = [(-50, 70, True), (50, 70, True), (0, 18, False), (0, -58, False), (-50, -72, True), (50, -72, True)]
for x, y, v in MAGNETS:
    for k in (-PITCH / 2, PITCH / 2):
        HOLES.append((x, y + k, 3.2, "magnet") if v else (x + k, y, 3.2, "magnet"))
for s in (-1, 1):
    for y in (-40, -50):                       # zip ties around each TT motor
        SLOTS += [(s * 18, y, 3, 5, "motor"), (s * 42, y, 3, 5, "motor")]
    SLOTS.append((s * 13, 0, 4, 20, "disk"))   # encoder disk passes through plate
    SLOTS.append((s * 13, -30, 3.4, 10, "sensor"))
for x in (-45.5, -8.5):                            # L298N, 37 x 37 hole pitch
    for y in (41, 78):
        HOLES.append((x, y, 3.2, "l298n"))
# ESP32 shield: no holes yet, its size and hole pitch are not measured
for x in (-30.5, 30.5):                        # XL4015 buck: zip ties
    SLOTS.append((x, 23.5, 3, 6, "xl4015"))
for x in (-43, 43):                            # battery holder
    for y in (-72, -92):
        SLOTS.append((x, y, 3, 6, "battery"))
for x in (-10, 10):                            # tail ball caster, adjustable spacing
    SLOTS.append((x, -122, 8, 3.4, "caster"))

# (label, cx, cy, w, h, colour) footprints for the placement drawing
PARTS = [("XL4015 step-down", 0, 23.5, 54, 23, "#17a2b8"), ("L298N", -27, 59.5, 43, 43, "#d9534f"), ("ESP32 shield (assumed 54x68)", 22, 71, 54, 68, "#337ab7"),
         ("Motor L", -29.4, -21, 18.8, 65, "#f0ad4e"), ("Motor R", 29.4, -21, 18.8, 65, "#f0ad4e"),
         ("Wheel L", -54, 0, 26, 65, "#444"), ("Wheel R", 54, 0, 26, 65, "#444"),
         ("LM393 L", -13, -22, 14, 32, "#5cb85c"), ("LM393 R", 13, -22, 14, 32, "#5cb85c"),
         ("Battery (assumed 76x40)", 0, -82, 76, 40, "#8e6bbf"), ("Ball caster (under)", 0, -122, 30, 16, "#999")]

def cuts(stroke):
    d = "M " + " L ".join(f"{x},{-y}" for x, y in OUTLINE) + " Z"
    out = [f'<path d="{d}" {stroke}/>']
    out += [f'<circle cx="{x}" cy="{-y}" r="{d/2}" {stroke}/>' for x, y, d, _ in HOLES]
    out += [f'<rect x="{x-w/2}" y="{-y-h/2}" width="{w}" height="{h}" rx="{min(w,h)/2}" {stroke}/>'
            for x, y, w, h, _ in SLOTS]
    return "\n".join(out)

def holders(stroke):
    """6 frames (with magnet pocket) and 6 covers, in a column right of the plate."""
    out = []
    for i in range(12):
        x, y = 62, -87 + i * 18                  # svg coordinates
        out.append(f'<rect x="{x}" y="{y}" width="{HOLD_L}" height="{HOLD_W}" rx="2" {stroke}/>')
        cx, cy = x + HOLD_L / 2, y + HOLD_W / 2
        out += [f'<circle cx="{cx+k}" cy="{cy}" r="1.6" {stroke}/>' for k in (-PITCH/2, PITCH/2)]
        if i < 6:
            out.append(f'<rect x="{cx-(MAG_L+0.3)/2}" y="{cy-(MAG_W+0.3)/2}" width="{MAG_L+0.3}" '
                       f'height="{MAG_W+0.3}" {stroke}/>')
    return "\n".join(out)

def svg(vx, vy, vw, vh, body):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{vw}mm" height="{vh}mm" '
            f'viewBox="{vx} {vy} {vw} {vh}" font-family="Helvetica">\n{body}\n</svg>\n')

def text(x, y, s, size=4, anchor="middle", fill="#000"):
    return f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" fill="{fill}">{s}</text>'

def check():
    """Every cut stays inside the plate and no two cuts touch."""
    boxes = [(x-d/2, x+d/2, y-d/2, y+d/2, t) for x, y, d, t in HOLES]
    boxes += [(x-w/2, x+w/2, y-h/2, y+h/2, t) for x, y, w, h, t in SLOTS]
    def inside(x, y):
        hit = False
        for (ax, ay), (bx, by) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
            if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
                hit = not hit
        return hit
    for i, (a, b, c, d, t) in enumerate(boxes):
        assert all(inside(x, y) for x in (a-1, b+1) for y in (c-1, d+1)), f"{t} too near edge {a,c}"
        for e, f, g, h, u in boxes[i+1:]:
            assert b+1 <= e or f+1 <= a or d+1 <= g or h+1 <= c, f"{t} and {u} overlap at {a,c}"

def main():
    check()
    here = Path(__file__).parent
    cut = 'fill="none" stroke="#ff0000" stroke-width="0.2"'
    (here / "chassis-cut.svg").write_text(svg(-60, -110, 173, 250, cuts(cut) + "\n" + holders(cut)))

    plan = [text(0, -112, "TOP VIEW: side away from the wall (up = climbing direction)", 4.5),
            cuts('fill="none" stroke="#000" stroke-width="0.4"')]
    for label, x, y, w, h, col in PARTS:
        plan.append(f'<rect x="{x-w/2}" y="{-y-h/2}" width="{w}" height="{h}" fill="{col}" '
                    f'fill-opacity="0.22" stroke="{col}" stroke-width="0.5"/>')
        if label.startswith(("Motor", "Wheel", "LM393")):
            plan.append(f'<g transform="rotate(-90 {x} {-y})">{text(x, -y+1.3, label, 3.6)}</g>')
        else:
            plan.append(text(x, -y+1.3, label, 3.6))
    plan.append(f'<line x1="-75" y1="0" x2="75" y2="0" stroke="#000" stroke-width="0.3" stroke-dasharray="3 2"/>')
    plan.append(text(72, -2, "axle", 3.6))
    for i, (x, y, v) in enumerate(MAGNETS, 1):
        w, h = (HOLD_W, HOLD_L) if v else (HOLD_L, HOLD_W)
        mw, mh = (MAG_W, MAG_L) if v else (MAG_L, MAG_W)
        for ww, hh, dash in ((w, h, "2 1.5"), (mw, mh, "none")):
            plan.append(f'<rect x="{x-ww/2}" y="{-y-hh/2}" width="{ww}" height="{hh}" fill="none" '
                        f'stroke="#c00" stroke-width="0.6" stroke-dasharray="{dash}"/>')
        plan.append(text(x, -y+1.5, f"M{i}", 4, fill="#c00"))
    plan.append(text(0, 148, "Red = magnet holders M1-M6, UNDER the plate", 4, fill="#c00"))

    # side view: wall at the bottom, wheel radius 32.5, +y (top of robot) to the right
    g = 245                                           # wall line
    plan += [text(0, 164, "SIDE VIEW (axle 32.5 mm above the wall)", 4.5),
             f'<line x1="-150" y1="{g}" x2="100" y2="{g}" stroke="#000" stroke-width="1.2"/>',
             text(98, g-2, "wall", 4, "end"),
             f'<rect x="{BOT}" y="{g-21.25}" width="{TOP-BOT}" height="3" fill="#bde" stroke="#000" stroke-width="0.3"/>',
             f'<circle cx="0" cy="{g-32.5}" r="32.5" fill="none" stroke="#444" stroke-width="1"/>',
             f'<circle cx="0" cy="{g-32.5}" r="1.5"/>',
             f'<rect x="-53.5" y="{g-43.75}" width="65" height="22.5" fill="#f0ad4e" fill-opacity="0.35" stroke="#f0ad4e"/>',
             text(-38, g-30, "motor", 4),
             f'<rect x="43" y="{g-18.25}" width="5" height="10.25" fill="#ccc" stroke="#000" stroke-width="0.3"/>',
             f'<rect x="78" y="{g-18.25}" width="5" height="10.25" fill="#ccc" stroke="#000" stroke-width="0.3"/>',
             f'<rect x="40" y="{g-8}" width="46" height="6" fill="#bde" stroke="#000" stroke-width="0.3"/>',
             f'<rect x="48" y="{g-8}" width="30" height="3" fill="#c00"/>',
             text(63, g+6, "magnet holder, 2 mm gap", 4, fill="#c00"),
             f'<rect x="-127" y="{g-18.25}" width="10" height="10" fill="#ccc" stroke="#000" stroke-width="0.3"/>',
             f'<circle cx="-122" cy="{g-4.25}" r="4" fill="#999"/>', text(-122, g+6, "ball caster", 4),
             text(84, g-25, "plate underside 18 mm", 3.6, "end"),
             text(-20, g+16, "Left = bottom of robot, right = top", 4)]
    plan.insert(0, '<rect x="-160" y="-122" width="280" height="394" fill="#fff"/>')
    (here / "chassis-layout.svg").write_text(svg(-160, -122, 280, 394, "\n".join(plan)))
    print("checks passed")

if __name__ == "__main__":
    main()
