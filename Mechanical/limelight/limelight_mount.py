"""Limelight 3A on the shooter, facing the REAR (the shooter fires rearward over the flywheel), tilted up.
Run: py limelight_mount.py -> limelight-mount.step (camera envelope + printed bracket), limelight-bracket.stl.
Frame = Fusion design: x rearward (front is -x), y right(+), z up, floor z -35.64.
Limelight 3A: 72.11 x 48.11 x 16.80 mm, FOV H 54.5 V 42 deg, M4 threaded holes on the back
(docs.limelightvision.io, Limelight 3A quick-start). The hole spacing isn't published as text, so the
bracket has 2 slots for the camera screws: check against the real camera.
Mount: outer face of the shooter's +y goBILDA 1121 channel (y 63.5), rear end (x 81), above the side frame."""
import os, math, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
W, H, T = 72.11, 48.11, 16.80          # camera width (along y), height, thickness
TILT = 20.0                            # deg above level
CH_Y = 63.5                            # outer face of the shooter's +y 1121 channel
X_REAR = 81.0                          # shooter rear end; camera face sits here
Z0 = 214.0                             # camera bottom: clears the feed-connector flange (to z 205) and the side frame (z 151)
P = 5.0                                # plate thickness
XB = X_REAR - T                        # camera back face before tilt
YC = CH_Y + P + 2 + W / 2              # camera centre (y)
box = lambda x0, x1, y0, y1, z0, z1: cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

side = box(XB - 50, XB, CH_Y, CH_Y + P, Z0 - 7, Z0 + H + 6)            # on the channel face
for x in (XB - 40, XB - 16):                                              # 4x M4 into the channel's 8 mm grid holes
    for z in (Z0, Z0 + 40):
        side = side.cut(cq.Workplane('XZ').center(x, z).circle(2.2).extrude(-P).translate((0, CH_Y, 0)))
back = box(XB - P, XB, CH_Y, YC + W / 2, Z0 - 7, Z0 + H + 2)            # camera back sits on this
for dz in (10, H - 10):                                                   # 2 slots for M4 into the camera
    back = back.cut(cq.Workplane('YZ').center(YC, Z0 + dz).slot2D(34, 4.4, 0).extrude(P).translate((XB - P, 0, 0)))
pv = (XB, 0, Z0)                                                          # tilt about the camera's lower back edge
back = back.rotate(pv, (XB, 1, Z0), -TILT)                                # top leans forward: lens looks up
shelf = box(XB - P - 30, XB, CH_Y, YC + W / 2, Z0 - 7, Z0 - 2)           # bottom gusset/shelf
bracket = side.union(back).union(shelf)
cam = box(XB, XB + T, YC - W / 2, YC + W / 2, Z0, Z0 + H).rotate(pv, (XB, 1, Z0), -TILT)

if __name__ == '__main__':
    A = cq.Assembly(name='Limelight 3A')
    A.add(cam, name='Limelight 3A (envelope)', color=cq.Color(.15, .15, .17))
    A.add(bracket, name='Limelight bracket (printed)', color=cq.Color(.95, .45, .1))
    A.export(f'{HERE}/limelight-mount.step')
    cq.exporters.export(bracket, f'{HERE}/limelight-bracket.stl')
    for n, s in (('cam', cam), ('bracket', bracket)):
        b = s.val().BoundingBox(); print(n, [round(v, 1) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)])
    zc = Z0 + H / 2 * math.cos(math.radians(TILT)) + T / 2 * math.sin(math.radians(TILT))
    print('lens approx: x', round(X_REAR, 1), 'y', round(YC, 1), 'z', round(zc, 1), '=', round(zc + 35.64, 1), 'mm above floor')
