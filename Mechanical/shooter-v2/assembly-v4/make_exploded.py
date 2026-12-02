"""Schematic exploded views for booklet-v4.html -> img/exp-*.svg.
Not CAD renders and not to scale: positions follow V4.md and the shaft stack tables.
Run: py make_exploded.py"""
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'img')
COL = {'P': ('#fde3c8', '#c0661a'), 'B': ('#d6e6fb', '#2f62a8'), 'H': ('#e6e6e6', '#666'), 'S': ('#ffffff', '#333')}


class Svg:
    def __init__(self, w, h, title):
        self.w, self.h = w, h
        self.e = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="Segoe UI, Arial, sans-serif">',
                  '<defs><marker id="a" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,0 L8,4 L0,8 z" fill="#222"/></marker></defs>',
                  f'<rect width="{w}" height="{h}" fill="#fff"/>',
                  f'<text x="10" y="18" font-size="13" font-weight="700">{title}</text>']

    def box(self, kind, x, y, w, h, label, sub='', fs=10, dash=False):
        f, s = COL[kind]
        d = ' stroke-dasharray="4 3"' if dash else ''
        self.e.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="2" fill="{f}" stroke="{s}" stroke-width="1.4"{d}/>')
        if label:
            self.text(x + w / 2, y + h / 2 + (0 if not sub else -2), label, fs, 'middle', True)
        if sub:
            self.text(x + w / 2, y + h / 2 + 10, sub, fs - 1.5, 'middle')

    def text(self, x, y, t, fs=10, anchor='start', bold=False, rot=0, color='#111'):
        tr = f' transform="rotate({rot} {x} {y})"' if rot else ''
        self.e.append(f'<text x="{x}" y="{y}" font-size="{fs}" text-anchor="{anchor}" fill="{color}"'
                      f'{" font-weight=\"700\"" if bold else ""}{tr}>{t}</text>')

    def arrow(self, x1, y1, x2, y2, dash=True, color='#222'):
        d = ' stroke-dasharray="5 4"' if dash else ''
        self.e.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="1.3"{d} marker-end="url(#a)"/>')

    def line(self, x1, y1, x2, y2, color='#888', dash=True, w=1):
        d = ' stroke-dasharray="6 4"' if dash else ''
        self.e.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{w}"{d}/>')

    def axis(self, y, x0, x1, lab=True):
        self.line(x0, y, x1, y, '#999')
        if lab:
            self.text(x0, y - 4, '-x (motor side)', 9, 'start', color='#555')
            self.text(x1, y - 4, '+x (servo side)', 9, 'end', color='#555')

    def foot(self, t):
        self.text(10, self.h - 8, t, 9, color='#555')

    def save(self, name):
        with open(os.path.join(OUT, name), 'w', encoding='utf-8') as f:
            f.write('\n'.join(self.e) + '</svg>')


# ---------- A: -x assembly -------------------------------------------------
s = Svg(780, 330, 'Sub-assembly A: -x side (plate on the 240 channel, motor, tie rods)')
s.axis(300, 20, 760)
# row of parts along x: -x on the left
s.box('H', 20, 60, 70, 34, 'H3 M4x8', 'x4 (motor)')
s.box('H', 20, 130, 70, 34, 'H1 M5x12', 'x1 (rear rod)')
s.box('H', 20, 200, 70, 34, 'H2 M5x10+washer', 'x1 (front rod)', fs=9)
s.box('B', 150, 50, 26, 220, 'B1', '240 channel', fs=10)
s.text(163, 285, 'web', 9, 'middle', color='#555')
s.box('B', 196, 112, 70, 34, 'B6', 'feed bearing', fs=9)
s.box('P', 290, 50, 16, 220, 'P3', 'plate -x', fs=10)
s.box('B', 340, 52, 50, 28, 'B16', 'dowel', fs=9)
s.box('B', 410, 90, 200, 110, 'B5 motor', 'face on the channel web, body toward +x', fs=11)
s.box('B', 410, 215, 200, 24, 'B15 standoff rear + front (x2)', '', fs=9)
# assembly arrows
s.arrow(90, 77, 148, 77)           # motor screws -> web
s.arrow(90, 147, 148, 147)         # rear rod screw -> web / plate
s.arrow(90, 217, 288, 217)         # front rod screw -> plate (through plate only)
s.arrow(266, 129, 288, 129)
s.arrow(340, 66, 308, 66)          # dowel -> inner face of plate
s.arrow(410, 172, 180, 172)
s.arrow(410, 227, 308, 227)        # standoff to plate (screw side)
s.text(420, 84, 'passes through the 39 mm hole in the plate', 9, 'start', color='#444')
s.text(20, 22 + 14, '1 dowel, 2 bearing, 3 plate on channel (pegs), 4 motor, 5 standoffs and screws', 10, color='#333')
s.foot('Schematic, not to scale. Parts are listed in the parts table; numbers are the step order in stage A.')
s.save('exp-A-minus-x.svg')

# ---------- B: hood sub-assembly -------------------------------------------
s = Svg(780, 380, 'Sub-assembly B: hood with bearings, wheel stack, flywheel shaft and rollers')
s.axis(330, 20, 760)
# hood body: two walls
s.box('P', 250, 70, 18, 220, '', fs=9)
s.box('P', 520, 70, 18, 220, '', fs=9)
s.box('P', 268, 70, 252, 14, '', fs=9)
s.text(394, 62, 'P1 hood (one piece, open on this side)', 10, 'middle', True)
s.text(259, 300, '-x wall', 9, 'middle', color='#555')
s.text(529, 300, '+x wall', 9, 'middle', color='#555')
# flywheel shaft
s.line(130, 190, 650, 190, '#333', dash=False, w=3)
s.text(600, 182, 'B13 flywheel shaft 152 mm', 9, 'start')
# four bearings, exploded outward/inward
s.box('B', 190, 160, 22, 60, 'A', 'B6', fs=9)   # outside -x wall, flange outside
s.box('B', 290, 160, 22, 60, 'B', 'B6', fs=9)
s.box('B', 476, 160, 22, 60, 'C', 'B6', fs=9)
s.box('B', 576, 160, 22, 60, 'D', 'B6', fs=9)
for x0, x1 in ((212, 250), (290, 268), (498, 520), (576, 538)):
    s.arrow(x0 + (10 if x1 > x0 else -10) * 0, 190, x1, 190)
s.text(190, 238, 'flange out (-x)', 8, 'start', color='#555')
s.text(285, 238, 'flange toward lane', 8, 'start', color='#555')
s.text(455, 238, 'flange toward lane', 8, 'start', color='#555')
s.text(570, 238, 'flange out (+x)', 8, 'start', color='#555')
# wheel stack entering from open side (down)
s.box('P', 318, 262, 20, 40, 'P7', 'sleeve', fs=8)
s.box('B', 340, 262, 54, 40, 'B7 wheel A', '', fs=8)
s.box('B', 396, 262, 54, 40, 'B7 wheel B', '', fs=8)
s.box('B', 452, 262, 20, 40, 'B8', 'hub', fs=8)
s.box('P', 474, 262, 18, 40, 'P8', '1.5', fs=8)
s.arrow(394, 260, 394, 214)
s.text(394, 252, 'wheel stack slides in from the open side', 9, 'middle', color='#222')
# rollers from the +x side
s.box('B', 590, 100, 120, 14, 'B14 rod A', '', fs=8)
s.box('P', 330, 100, 190, 14, 'P2 roller A', '', fs=8)
s.box('B', 590, 130, 120, 14, 'B14 rod B', '', fs=8)
s.box('P', 330, 130, 190, 14, 'P2 roller B', '', fs=8)
s.arrow(590, 107, 546, 107)
s.arrow(590, 137, 546, 137)
s.box('H', 170, 100, 56, 14, 'H3 M4x8', '', fs=8)
s.box('H', 170, 130, 56, 14, 'H3 M4x8', '', fs=8)
s.arrow(226, 107, 246, 107)
s.arrow(226, 137, 246, 137)
s.foot('Schematic, not to scale. Rods go in from +x, screws from -x. Roller A at 66 deg, B at 73 deg.')
s.save('exp-B-hood.svg')

# ---------- C: +x assembly -------------------------------------------------
s = Svg(780, 340, 'Sub-assembly C: +x side (servo, block, channel 192, plate, pinion)')
s.box('B', 300, 140, 160, 60, 'B2 channel 192', 'upper flange takes the block', fs=11)
s.box('B', 60, 40, 90, 44, 'B4 servo', '', fs=11)
s.box('B', 200, 40, 110, 44, 'B3 servo block', '1805-0043-0001', fs=10)
s.box('B', 200, 130, 110, 24, 'B3 hub-shaft', '', fs=9)
s.box('H', 60, 106, 90, 22, 'H3 M4x8 x4', '(servo tabs)', fs=8)
s.box('H', 360, 40, 100, 24, 'H3 M4x8 x3', '(block, from inside the U)', fs=8)
s.box('P', 520, 140, 60, 60, 'P4', 'plate +x', fs=10)
s.box('B', 520, 40, 60, 36, 'B6', 'feed bearing +x', fs=9)
s.box('P', 520, 235, 60, 50, 'P6', 'pinion 27T', fs=10)
s.box('H', 620, 240, 100, 40, 'H3 M4x8 x4', '(pinion, 16 mm square)', fs=8)
s.arrow(150, 62, 198, 62)          # servo -> block
s.arrow(230, 128, 230, 86)
s.arrow(310, 62, 358, 160)         # block -> channel flange (indicative)
s.arrow(420, 64, 420, 138)         # screws
s.arrow(550, 138, 462, 160)        # plate -> channel (pegs)
s.arrow(550, 78, 550, 138)         # bearing -> plate
s.arrow(550, 233, 550, 202)        # pinion -> hub
s.arrow(620, 260, 582, 260)
s.text(20, 300, 'Order: servo into block, hub-shaft on servo, block on channel, plate on channel, pinion on hub, +x feed bearing.', 10, color='#333')
s.foot('Schematic of the order only, not to scale; relative positions are not taken from the CAD.')
s.save('exp-C-plus-x.svg')

# ---------- D: final assembly ---------------------------------------------
s = Svg(780, 400, 'Final assembly: everything along the flywheel shaft (x axis)')
s.axis(370, 20, 760)
y = 150
s.line(30, y + 40, 750, y + 40, '#333', dash=False, w=3)
s.text(40, 284, 'The flywheel shaft (B13) runs through all of it, left to right.', 9, color='#555')
s.box('S', 40, 70, 90, 140, 'END -x', 'stage E', fs=11, dash=True)
s.box('P', 180, 70, 120, 140, 'A', '-x assembly', fs=13)
s.box('P', 350, 70, 120, 140, 'B', 'hood assembly', fs=13)
s.box('P', 520, 70, 120, 140, 'C', '+x assembly', fs=13)
s.box('S', 670, 70, 80, 140, 'e-clips', '+x', fs=11, dash=True)
for x0, x1 in ((130, 180), (300, 350), (520, 470), (670, 640)):
    s.arrow(x0, 140, x1, 140)
s.text(40, 232, 'spacers 5.6 / 9.1 / 7.2 / 26.1', 9)
s.text(40, 246, 'sprockets x4, chains 56 + 32', 9)
s.text(40, 260, 'e-clips x2 (-x)', 9)
s.text(180, 232, 'plate -x, channel 240,', 9)
s.text(180, 246, 'motor, tie-rod screws -x', 9)
s.text(350, 232, 'hood, wheels, rollers,', 9)
s.text(350, 246, 'flywheel shaft, 4 bearings', 9)
s.text(520, 232, 'plate +x, channel 192,', 9)
s.text(520, 246, 'servo, pinion, tie-rod screws +x', 9)
s.text(180, 300, 'D1  spacer 4, A onto the shaft (pin into groove)', 10)
s.text(180, 316, 'D2  spacer 4.5, C onto the shaft (teeth mesh), +x bearing, screws, e-clips', 10)
s.text(180, 332, 'D3  then the -x end: spacers, sprockets, chains, e-clips', 10)
s.foot('Schematic, not to scale. The feed shaft (B13, 150.5 mm) runs parallel to the flywheel shaft and goes in at D1.')
s.save('exp-D-final.svg')
print('wrote exp-*.svg')


