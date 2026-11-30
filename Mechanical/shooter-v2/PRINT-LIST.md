# shooter v2: print list

> **This list is for V3. For v4 prints and parts see [V4.md](V4.md).**

STLs are in [print/](print/), already laid flat (export from Fusion `shooter v2`, V3 layout). No heat-set inserts: every joint uses a normal M4 nut.

## Print

| # | Part | File | Qty | Size (mm) | Material | Settings | Status |
|---|---|---|---|---|---|---|---|
| 1 | Hood | `hood.stl` | 1 | 138 × 132 × 90 | PETG | 4 walls, 30% gyroid, −x plate on the bed (as exported) | **Ready** |
| 2 | Hood ring gear 124T m2 | `hood-ring-gear-124T-m2.stl` | 1 | 94 × 122 × 6 | PETG or nylon | 6 walls, 100% infill, 0.16 mm layers for the teeth | **Ready** |
| 3 | Servo cartridge bracket | `servo-cartridge-bracket.stl` | 1 | 41 × 87 × 27 | PETG | 100% infill. Wall on the bed, legs up | **Ready** |
| 4 | Stepped spacer | `stepped-spacer.stl` | 1 | Ø20 × 7 | PETG | 100% infill | **Ready** |
| 5 | Servo pinion 26T m2 | `servo-pinion-26T-m2.stl` | 1 | Ø56 × 4 | Nylon (or PETG) | 100% infill, 0.12 mm layers. Servo side down. 25T spline bore 3 deep, then a 1 mm cap with an M3 hole. Test-fit on the servo; scale the bore if tight | **Ready** |
| 6 | Side plate −x front | `side-plate-minus-x-front.stl` | 1 | 235 × 195 × 6 | PETG | 5 walls, 40% infill | **Ready** |
| 7 | Side plate −x rear | `side-plate-minus-x-rear.stl` | 1 | 75 × 200 × 6 | PETG | 5 walls, 40% infill | **Ready** |
| 8 | Side plate +x front | `side-plate-plus-x-front.stl` | 1 | 235 × 195 × 6 | PETG | 5 walls, 40% infill | **Ready** |
| 9 | Side plate +x rear | `side-plate-plus-x-rear.stl` | 1 | 75 × 200 × 6 | PETG | 5 walls, 40% infill | **Ready** |
| 10 | Splice plate | `splice-plate-minus-x.stl`, `splice-plate-plus-x.stl` | 2 | 50 × 175 × 6 | PETG | 5 walls, 60% infill | **Ready** |

Every part now fits a 256 mm bed.

## Screws and nuts

| Joint | Screw | Nut | Qty |
|---|---|---|---|
| Ring gear → hood | M4 × 12 button head, from the ring side | M4 nut in the hood's hex pocket (flush on the lane face) | 3 |
| Servo tabs → bracket wall | M4 × 12, head on the bracket's +x face | M4 nyloc under the servo tab (1.1 mm clear of the servo body) | 4 |
| Bracket legs → +x plate | M4 × 40, head outside the +x plate | M4 nyloc on the bracket wall's back face | 4 |
| Motor face → −x plate | M4 × 12 (into the motor's tapped holes) | none | 4 |
| Standoffs → plates | M5 × 12 | none (12 mm hex M5 standoffs are tapped) | 6 |
| Wheels + hub | M4 × 75 through both Rhinos into the 1309 hub (**check the Rhino hole pattern first**) | M4 nyloc | 4 |
| Splice plates → side plates (split at y 100) | M4 × 16 button head, from inside, head in the Ø8 counterbore | M4 nyloc on the splice plate | 12 |
| Pinion → servo | M3 × 6 through the pinion cap into the servo spline | none | 1 |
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
