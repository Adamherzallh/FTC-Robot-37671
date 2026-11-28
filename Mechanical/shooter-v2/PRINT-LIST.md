# shooter v2: print list

STLs are in [print/](print/), already laid flat (export from Fusion `shooter v2`, V3 layout). No heat-set inserts: every joint uses a normal M4 nut.

## Print

| # | Part | File | Qty | Size (mm) | Material | Settings | Status |
|---|---|---|---|---|---|---|---|
| 1 | Hood | `hood.stl` | 1 | 138 × 132 × 90 | PETG | 4 walls, 30% gyroid, −x plate on the bed (as exported) | **Ready** |
| 2 | Hood ring gear 124T m2 | `hood-ring-gear-124T-m2.stl` | 1 | 94 × 122 × 6 | PETG or nylon | 6 walls, 100% infill, 0.16 mm layers for the teeth | **Ready** |
| 3 | Servo cartridge bracket | `servo-cartridge-bracket.stl` | 1 | 41 × 87 × 27 | PETG | 100% infill. Wall on the bed, legs up | **Ready** |
| 4 | Stepped spacer | `stepped-spacer.stl` | 1 | Ø20 × 7 | PETG | 100% infill | **Ready** |
| 5 | Servo pinion 26T m2 | `servo-pinion-26T-m2.stl` | 1 | Ø56 × 4 | Nylon (or PETG) | 100% infill, 0.12 mm layers | **Hold**: the Ø6 bore is a placeholder. It needs the 25T servo spline or a goBILDA servo hub pattern. |
| 6 | Side plate −x (chain side) | `side-plate-minus-x.stl` | 1 | **310 × 200** × 6 | PETG | 5 walls, 40% infill | **Too big for a 256 mm bed**: H2D only, or split it |
| 7 | Side plate +x (servo side) | `side-plate-plus-x.stl` | 1 | **310 × 200** × 6 | PETG | 5 walls, 40% infill | **Too big for a 256 mm bed**: H2D only, or split it |

## Screws and nuts

| Joint | Screw | Nut | Qty |
|---|---|---|---|
| Ring gear → hood | M4 × 12 button head, from the ring side | M4 nut in the hood's hex pocket (flush on the lane face) | 3 |
| Servo tabs → bracket wall | M4 × 12, head on the bracket's +x face | M4 nyloc under the servo tab (1.1 mm clear of the servo body) | 4 |
| Bracket legs → +x plate | M4 × 40, head outside the +x plate | M4 nyloc on the bracket wall's back face | 4 |
| Motor face → −x plate | M4 × 12 (into the motor's tapped holes) | none | 4 |
| Standoffs → plates | M5 × 12 | none (12 mm hex M5 standoffs are tapped) | 6 |
| Wheels + hub | M4 × 75 through both Rhinos into the 1309 hub (**check the Rhino hole pattern first**) | M4 nyloc | 4 |
| Mounting row | M4, length to suit your channel | M4 nyloc | as needed |

## Buy (goBILDA unless noted)

| Part | Qty |
|---|---|
| 1611-0514-4008 flanged bearing (8 mm REX) | 4 |
| 3614-0014-0096 Rhino wheel 96 mm | 2 |
| 1309-0016-4008 sonic hub | 1 |
| 5203-2402-0001 motor (6000 RPM) | 1 |
| 2000-0025-0003 servo | 1 |
| 3302-4008-0014 14T clamping sprocket | 2 |
| 3308-0008-1000 8 mm chain, cut to 44 links | 1 |
| 8 mm REX shaft, cut to 148 mm | 1 |
| Ø10 × 8 mm REX spacers: 1, 3, 4, 4 and 19 mm | 5 |
| 2106 8 mm REX e-clip | 2 |
| 12 mm hex M5 standoff, cut to 111 mm | 3 |
| Ø3 × 12 dowel pin (−x guide pin) | 1 |
