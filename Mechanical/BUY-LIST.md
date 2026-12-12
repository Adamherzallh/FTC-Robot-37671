# Buy list: Starter Bot + Transfer + Shooter v6

2026-12-12. Quantities are for ONE robot, spares not included. "unknown" = no source states a part number. Lengths marked "CAD" come from the model: measure first.

Used in: **Mount** = starter-bot-mount (frames, guides, hubs, pods), **Cov** = side covers, **Gate** = servo gate, **Xfer** = Transfer + intake, **Shoot** = Shooter v6, **Elec** = electronics.
Counts are already de-duplicated across subsystems (motor mounts, Transfer screws, shooter-to-connector screws, bearings counted once).

## 1. Buy

### Motors and servos

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| goBILDA Yellow Jacket 5203, 6000 rpm (flywheel) | 5203-2402-0001 | 1 | Shoot | Not the same as the drive motors. If the Starter Bot's own shooter motor is this model, reuse it. |
| goBILDA Yellow Jacket 5203, 1620 rpm (intake + Transfer) | unknown | 2 | Xfer | CONFLICT: Mechanical/README.md:17-18 says 5203-2402-0051 (intake) and 1150 rpm (Transfer). Code says 1620 rpm for both. Pick ratios first. |
| goBILDA 2000 servo (hood) | 2000-0025-0003 | 1 | Shoot | Config `hood_servo`. |
| goBILDA 2000 servo, torque version (gate) | 2000-0025-0002 | 1 | Gate | Holding force not tested. |
| goBILDA servo block kit (block 1805-0043-0001 + hub-shaft) | 3217-0001-2501 | 1 | Gate | Gate servo. Hood may need a second kit (V4.md says yes, V6 uses a printed bracket): confirm. |

### Electronics and cables

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| REV Control Hub | REV-31-1595 | 1 | Elec | P/N is the CAD name. Skip if the team owns one. |
| REV Expansion Hub | REV-31-1153 | 1 | Elec | P/N is the CAD name. Skip if owned. |
| goBILDA 4-Bar Odometry Pod, 32 mm wheel | 3110-0001-0002 | 2 | Mount | 1 forward, 1 sideways. No Pinpoint computer. |
| Limelight 3A camera | unknown (Limelight 3A) | 1 | Shoot | Rear-facing on the shooter, see Mechanical/limelight. Skip if owned. |
| USB-C to USB-A cable for the Limelight | unknown | 1 | Elec | To the Control Hub blue USB 3.0 port. Length: measure. |
| Odometry pod encoder cables | unknown | 2 | Elec | Assumed. Pod's own cable may reach: measure. |
| Motor/encoder cables, mechanism motors | unknown | 3 | Elec | Assumed. Flywheel, intake, Transfer. Measure first. |
| Servo extension cables, 3-pin | unknown | 2 | Elec | Assumed. May not be needed. |
| Hub-to-hub RS485 cable | unknown | 1 | Elec | Assumed. May ship with the Expansion Hub. |
| Power feed to second hub (splitter/extension) | unknown | 1 | Elec | Assumed. Hub power plan undecided. |
| Cable ties / wire clips + spare fuse | unknown | 1 pack | Elec | Assumed. |

### Structure and stock

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| goBILDA 1121 low-side U-channel, 240 mm | 1121-0009-0240 | 1 | Shoot | Motor side. Drill one Ø5.5 hole for the tie rod. |
| goBILDA 1121 low-side U-channel, 192 mm | 1121-0007-0192 | 1 | Shoot | Servo side. Same hole. |
| goBILDA motor mount | 1201-0043-0002 | 2 | Mount, Xfer | One per frame; one list, not two. |
| Tube, 6 mm OD x 3 mm ID, for Star arms (about 14 mm pieces) | unknown | 18 | Xfer | About 400 mm of tube covers 24 pieces. Material not stated. +3 or +6 if shaft-40 Star gets tubes. |

### Shafts, bearings, hubs

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| 8 mm REX shaft, cut to 222 mm | unknown | 5 | Mount, Xfer | Transfer shafts 40, 212, 165, 73, 13. Buy longer bars and cut. |
| 8 mm REX shaft, cut to 240 mm | unknown | 1 | Mount, Xfer | Intake. Blank must be at least 240 mm. |
| 8 mm REX shaft, cut to 172.9 mm | unknown | 1 | Shoot | Flywheel. E-clip grooves need re-deriving. |
| 8 mm REX shaft, cut to 171.4 mm | unknown | 1 | Shoot | Feed. Grooves re-derived. |
| 8 mm REX shaft, cut to 115 mm | unknown | 1 | Shoot | Upper wheel. Both ends grooved, flats for the gear. |
| goBILDA flanged bearing, 8 mm REX bore, 14 OD x 5 | 1611-0514-4008 | 12 | Shoot | Hood 4, flywheel side 2, feed 2, upper wheel 4. Rating at 9.9k rpm unknown. |
| Flanged bearing 8 x 14 x 5 (Transfer 10 + intake 2) | unknown (looks like 1611-0514-4008: check) | 12 | Xfer | Flanges outside. Cut 14.0 holes in 6 mm ply: test hole first. Intake bearings from the removed Starter Bot intake might fit. |
| MR148ZZ bearing 8 x 14 x 4 | MR148ZZ (designation) | 4 | Shoot | 2 per idler gear. |
| goBILDA Sonic hub, 8 mm REX | 1309-0016-4008 | 1 | Shoot | Check Rhino hole pattern vs hub. |
| 8 mm REX e-clip | 2106 series (full no. not stated) | 6 | Shoot | Flywheel 2, feed 2, upper wheel 2. |
| Ø8 silver steel rod, cut to 26.9 mm (+0/-0.1) idler pins | unknown | 2 | Shoot | E-clip groove at x -96.8..-96.1. Groove size not stated. Chamfer ends. |
| E-clip for the Ø8 idler pins | unknown | 2 | Shoot | CAD draws OD 13, so not the REX 2106. Pick clip, then cut groove. |
| Steel shim Ø10 x 0.7, ID 8 | unknown | 2 | Shoot | Idler inboard. |
| Steel shim Ø10, ID 8, 0.3 / 0.4 / 0.5 assortment | unknown | 6 | Shoot | 2 of each; tunes idler end play. |
| DIN 988 shim ring 14 x 20 x 1.0 | DIN 988 | 1 | Shoot, Mount | Under the +x feed bearing flange. |

### Wheels

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| goBILDA Gecko 48 mm, 30A | unknown | 9 | Xfer | 6 on intake shaft, 3 on shaft 40. Measure diameter and width (CAD 16 mm wide). |
| goBILDA Gecko 32 mm, 8 mm REX (shooter feed wheel) | 3613-4008-0032 | 2 | Shoot | Width 15 is a placeholder: measure. |
| goBILDA Gecko 32 mm, 30A (Transfer) | unknown (likely the same family) | 5 | Xfer | 2 on shaft 212, 2 on 165, 1 on 73. Confirm durometer. |
| goBILDA Rhino wheel 96 mm (flywheel) | 3614-0014-0096 | 2 | Shoot | |

### Belts, pulleys, gears, chain

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| GT2-2 pulley 24T, 8 mm REX | unknown | 6 | Xfer | Check belt width. |
| GT2-2 pulley 28T, 8 mm REX | unknown | 4 | Xfer | 2 on motor shafts, 1 on shaft 40, 1 on intake shaft. |
| 36T slip-fit gear, 8 mm REX bore | unknown | 2 | Xfer | Shaft 13 to 73 mesh. |
| GT2-2 belt 70T | unknown | 2 | Xfer | Checks out at 46.0 mm centres. |
| GT2-2 belt 80T | unknown | 1 | Xfer | Checks out at 52.0 mm centres. |
| GT2-2 belt 85T (motor to shaft 13) | unknown | 1 | Xfer | Measure first: centres give about 83T. |
| GT2-2 belt 120T (intake motor to intake shaft) | unknown | 1 | Xfer | Measure first: centres give about 118T. |
| goBILDA 14T clamping REX sprocket, 8 mm chain | 3302-4008-0014 | 4 | Shoot | Motor, flywheel drive, flywheel feed drive, feed driven. Hub Ø20 is a placeholder; 2.6 mm overlap in feed chain. |
| goBILDA 8 mm chain | 3308-0008-1000 | 88 links | Shoot | 56 drive + 32 feed. P/N from the V3 list only. Pack length and master link unknown. |

### Standoffs

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| Round M4 standoff, 6 OD, female, 30.0 mm | unknown | 12 | Mount | Side frame to rail. Custom length from the rail gap: measure front, middle, back first. |
| Round M4 standoff, 56 mm | unknown | 4 | Xfer | Arm standoffs: 3 left, 1 right. CAD length: measure. |
| Round M4 standoff, 53 mm | unknown | 3 | Gate, Xfer | 2 upper right arm + 1 to right frame. CAD length. |
| Round M4 standoff, about 32 mm (31.6 left, 31.8 right) | unknown | 4 | Xfer | Short arm standoffs. CAD length. |
| Round M4 standoff, 121.7 mm | unknown | 2 | Cov | Cover front point. Custom; re-measure after cover offset is final. |
| Round M4 standoff, 43.7 mm | unknown | 2 | Cov | Cover rail point. Custom. |
| Round M4 standoff, 93.7 mm | unknown | 2 | Cov | Cover intake point, on the intake support angle. Custom. |
| M3 standoff 15 mm, female-female | unknown | 8 | Mount | 4 per hub. Both ends female. |
| M3 standoff 97.1 mm, female-female | unknown | 7 | Cov | Hub corner to cover. Non-standard: custom or cut. Measure after wheel move. |
| 12 AF hex M5 standoff 120.4 mm, tapped both ends | unknown | 2 | Shoot | Tie rods. Custom length. |

### Fasteners

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| M4 x 8 screw | unknown | 45 | Mount 12 (rail stds), motors 8, Cov 6, Gate 4; Shoot 15 | Starter Bot kit may have some: check. Shooter servo tabs: confirm nut or tapped. |
| M4 x 10 screw | unknown | 9 | Gate 5, pods 4 | Pods may ship with screws. |
| M4 x 12 screw | unknown | 43 | Mount/Xfer 33 (rail stds 12, arm stds 11, motor mounts 8, covers 2), Shoot 10 | Arm: 10 + 1 gate third standoff. |
| M4 x 14 screw | unknown | 16 | Mount/Xfer | Guides to rail 8, connector to Transfer 8. |
| M4 x 16 screw | unknown | 12 | Mount/Xfer | Boxes to frames 8, guides to frames 4. Use M4 x 18 if the locknut does not grip: test one. |
| M4 screw, about 35-40 mm (6 x ~40, 4 x ~35) | unknown | 10 | Xfer | Arm screws through the box. Low button head on the two middle ones. Measure. |
| M4 x 75 bolt, wheel to hub | unknown | 4 | Shoot | From the V3 list: verify against real wheel + hub stack and 1.5 mm hood clearance. |
| M4 locknut 7 AF x 5 | 2812-0004-0007 (from the other team's CAD, pack of 250) | 38 | Mount 20, Xfer 8, Shoot 10 | Guides 12, boxes 8, connector 8, shooter-to-connector 10. Check kit leftovers. |
| M4 nyloc nut (wheel bolts) | unknown | 4 | Shoot | Same size caveat as the bolts. |
| M4 washer 0.8 mm | unknown | 4 | Mount | Under guide-to-frame screw heads. |
| M3 x 8 screw | unknown | 7 | Cov | Cover to standoff. |
| M3 x 10 countersunk screw | unknown | 8 | Mount | Hub standoffs, from inside. Countersink the ply. |
| M3 x 14 screw | ISO 4762 (hood joint) | 5 | Mount 1, Shoot 4 | With covers only 1 hub corner keeps its M3 x 14. Without covers: 8 for hubs. |
| M3 x 22 threaded stud | unknown | 7 | Cov | Hub corners (4 left, 3 right). Cut from M3 rod if no 22 mm studs. |
| M3 x 25 button head screw | ISO 7380 | 6 | Shoot | Gear case clamp screws. |
| M3 washer | unknown | 8 | Mount, Cov | 7 cover screws + 1 hub corner. 15 if covers are dropped. |
| M3 plain hex nut, 5.5 AF x 2.4 | unknown | 10 | Shoot | Gear case 6 + hood joint 4, in printed slots (no inserts). |
| M5 x 12 screw | unknown | 2 | Shoot | Rear tie rod. |
| M5 x 10 screw | unknown | 2 | Shoot | Front tie rod. |
| M5 washer | unknown | 2 | Shoot | Front tie rod. |
| Dowel Ø4 x 30 | unknown | 1 | Shoot | Guide pin. Hardness class not confirmed. |
| Dowel Ø4 x 6 | unknown | 8 | Shoot | Side plates to channels, 4 per plate. Glue the -x plate ones. Test the press on scrap. |

### Sheet stock and filament

| Part | Part no. | Qty | Used in | Note |
|---|---|---|---|---|
| Birch ply 6 mm | unknown | 1 piece, at least 300 x 400 mm | Mount | Both side frames nest in 272 x 348. Extra for the test hole and re-cuts. |
| 3 mm sheet for side covers | unknown | 1 piece, at least 450 x 450 mm (two 441 x 220 plates) | Cov | Material not chosen. Do not laser polycarbonate: use ply or acrylic, or cut PC another way. |
| 3 mm ply or acrylic offcut (gate plate 100 x 65, shooter +x plate 242 x 134) | unknown | 1 piece, about 250 x 210 mm | Gate, Shoot | Gate plate material not stated. Can come from the cover sheet if same material. |
| 4 mm sheet (ply assumed) for shooter -x plate 242 x 134 + guide-pin ring | unknown | 1 piece, at least 245 x 140 mm | Shoot | Material not stated. Ply holds the guide pin less stiffly than V6.md asks. |
| PETG filament | unknown | 2 spools (1 kg) | Mount, Xfer, Shoot | Sliced prints alone are 891 g. Shared by all PETG parts. |
| TPU filament | unknown | 1 spool | Shoot | Upper wheel tread. |
| PA12-CF or POM/nylon filament (gears) | unknown | 1 spool | Shoot | Not decided or tested. Could be machined instead. |

## 2. Already have (Starter Bot kit): check

| Part | Part no. | Qty | Why likely | Check |
|---|---|---|---|---|
| Drive motor 312 rpm | 5203-2402-0019 | 4 | Starter Bot CAD, stay in place | |
| Drive mount plates, bevel gears, axles, axle bearings | 1222-0001-0001 (rear mount plates, CAD name) | 4 sets | Starter Bot kit, one set per wheel | Front plates have no number. |
| Mecanum wheel 104 mm with clamping hub | unknown | 4 | Starter Bot kit; slid 5 mm in for covers | |
| Rails, cross channels, drive frame | unknown | 1 set | Own kit | Intake, 264 mm roller shaft, shooter, ramp sheets come off. |
| Robot battery | unknown | 1 | Starter Bot battery tray exists | Type and whether the team has one is not stated. Left-rail tray must come off for the left hub. |
| Battery charger | unknown | 1 | Standard FTC item | Not in repo docs. |
| Main power switch | unknown | 1 | Starter Bot likely has one | Not in CAD; spot undecided. |
| Battery harness / main fuse | unknown | 1 | Standard FTC item | Not in repo docs. |
| USB-C cable (Control Hub programming) | unknown | 1 | Standard | |
| Driver Station (Driver Hub or phone) | unknown | 1 | Not part of the robot | Confirm what the team owns. |
| Gamepads | unknown | 2 | Code uses two; one pad can run everything | |
| Reuse check: Starter Bot intake motor | 5203-2402-0051 (Mechanical/README.md:17) | 1 | Freed when the intake comes off | Reusable for intake or Transfer? |
| Reuse check: Starter Bot shooter motor | unknown | 1 | Freed when the shooter comes off | Is it 5203-2402-0001? |
| Reuse check: removed intake bearings, 264 mm roller shaft | unknown | ? | Come off with the intake | Size/8 mm REX unconfirmed. |
| Reuse check: kit M4 screws, nuts, washers, e-clips, shafts | unknown | ? | Kit hardware | Kit bill of materials not in the repo. |

## 3. Make (print / cut)

Stock for all of these is in the Buy tables above.

| Part | Process | Material | File |
|---|---|---|---|
| Side frame left, right | Laser | 6 mm birch ply | starter-bot-mount/laser/side-frame-left-6mm.svg, side-frame-right-6mm.svg |
| Gate plate | Laser | 3 mm (ply or acrylic, open) | starter-bot-mount/laser/gate-plate-3mm.svg |
| Side cover left, right (441 x 220, R10, stepped over the intake arms) | Laser/CNC | 3 mm (open) | starter-bot-mount/laser/side-cover-left/right-3mm.svg/.dxf |
| Shooter -x side plate | Laser | 4 mm (ply assumed) | starter-bot-mount/laser/shooter-side-plate-minus-x-4mm.svg |
| Shooter +x side plate | Laser | 3 mm ply | starter-bot-mount/laser/shooter-side-plate-plus-x-3mm.svg |
| Shooter guide-pin ring, 8 mm | Laser | 4 mm sheet | starter-bot-mount/laser/shooter-guide-pin-ring-4mm.svg |
| Front guide left, right | Print | PETG, 4 walls, 25% cubic, tree supports, brim | starter-bot-mount/print/front-guide-left.stl, -right.stl |
| Transfer main half left, right (nut slots) | Print | PETG, 4 walls, 25% cubic | starter-bot-mount/print/transfer-main-left.stl, -right.stl |
| Feed connector | Print | PETG | starter-bot-mount/print/feed-connector.stl |
| Gate finger | Print | PETG, 100% infill | starter-bot-mount/print/gate-finger.stl |
| Hood wall, hood body (mount versions) | Print | PETG | starter-bot-mount/print/hood-wall.stl, hood-body.stl |
| Star hub, 6-arm, x3 (intake shaft) | Print | PETG | onshape-imports/print/PRINT-LIST.md:12,19 (test print first) |
| Star hub for Transfer shaft 40 | Print | PETG | none: 3-arm or 6-arm unresolved |
| Intake shaft spacer set (8 pcs: 2.6, 3, 3.5, 3.5, 1, 1, 5.4, 14 mm) | Print | PETG | onshape-imports/print/intake-shaft-spacers.stl |
| Transfer shaft spacers, 8/10 mm (9 pcs, 53 to 184 mm) | Print or bought tube (undecided) | PETG | none; lengths from assembly-guide gmesh.py:64 |
| Gear 42T m1.5 driver | Print | PA12-CF / POM / nylon (open) | shooter-v2/print-v6/gear-42T-m1p5-driver.stl |
| Gear 33T m1.5 idler 1 and idler 2 (different shifts) | Print | as above | shooter-v2/print-v6/gear-33T-m1p5-idler-1.stl, -idler-2.stl |
| Gear 14T m1.5 wheel gear | Print | as above | shooter-v2/print-v6/gear-14T-m1p5-wheel.stl |
| Gear case | Print, face down | PLA or PETG (about 46 g) | shooter-v2/print-v6/gear-case.stl |
| Upper wheel hub Ø48 | Print | PETG | shooter-v2/print-v6/upper-wheel-hub.stl |
| Upper wheel tread Ø48 x 20 | Print | TPU | none (CAD builds hub + tread as one body) |
| Motor rear sleeve | Print | PETG | shooter-v2/print-v6/motor-rear-sleeve.stl |
| Feed backstop bar | Print | PETG | shooter-v2/print-v6/feed-backstop.stl |
| Shooter spacers (9: flywheel 7.2, 5.6, 8.4, 1.5, 4.5; motor 9.1; feed 26.1, 54.9, 35.5) | Print | PETG | shooter-v2/print-v6/spacer-8p4mm.stl, spacer-54p9mm-feed.stl; rest print-v4/spacer-*.stl |
| Wheel sleeve | Print | PETG | shooter-v2/print-v4/wheel-sleeve.stl |
| Servo pinion 27T m2 | Print | nylon or PETG (open) | shooter-v2/print-v4/servo-pinion-27T-m2.stl |
| Test coupons (bearing seats, hook gaps, pin press) | Print | PETG | build_v5.py:529-532 |
| 8 mm REX shafts (9 cuts) and Ø8 idler pins (2) | Cut, groove | stock above | lengths in Buy table |

## 4. Open questions

- Hub part numbers REV-31-1595 / REV-31-1153 come only from CAD names. Does the team already own hubs, battery, switch?
- Intake and Transfer motors: no source gives the 1620 rpm part number. Code says 1620 rpm; Mechanical/README.md says 5203-2402-0051 and 1150 rpm. Decide ratios, then order.
- Can the Starter Bot's removed intake and shooter motors be reused? Not documented.
- No Starter Bot kit bill of materials in the repo: M4 hardware, e-clips, shafts, bearings may already be in the kit.
- Rail gap not measured: measure before ordering custom standoffs (30.0, 43.7, 53, 93.7, 97.1, 121.7 mm are CAD values).
- Arm standoff lengths (56, 53, about 32 mm) and arm screw lengths (about 35-40 mm) are model-derived: measure.
- Gate plate and side cover material not chosen. Do not laser polycarbonate.
- 4 mm shooter plate and ring material not stated (ply assumed); ply may be too soft for the guide pin.
- Belts 85T and 120T compute to about 83T and 118T at the build centres; fixed motor mounts have no tensioning. Check before ordering.
- Gecko 48 and 32 mm (Transfer), 24T/28T pulleys, belts, 36T gears, 8 x 14 x 5 bearings and REX shafts: no part numbers stated.
- Gecko width (shooter feed, 15 mm) is a placeholder; shooter spacers and feed chain overlap depend on it. Measure real parts.
- Wheel bolts M4 x 75 + nyloc (V3 list) unverified; hood clearance only 1.5 mm.
- Chain 3308-0008-1000: P/N from the V3 list only; pack length and master link unknown.
- REX shaft e-clip grooves for v6 not derived. Idler pin e-clip type and groove not specified (CAD OD 13, not REX 2106).
- Gecko retention on the REX shafts (collars or set screws) is not documented; 2910-0920-4008 collars only if the 240 mm shaft slides.
- Star hub on Transfer shaft 40: 3-arm or 6-arm, printed or not? No print file. Star tube material and cut length not stated.
- Transfer shaft spacers: printed or bought tube? A 184 mm printed tube is flimsy. All lengths need measuring on the real 6 mm frames.
- Upper wheel TPU tread has no STL or process. Gecko 3613-4008-0048 is an unchecked alternative.
- Servo block kit for the hood: V4.md lists one; V6 may use the printed cartridge bracket instead. A servo-cartridge-bracket.stl and a 26T pinion exist in shooter-v2/print, not in the V6 list: confirm which pinion (26T or 27T) and add the bracket if current.
- Servo tab fixing (M4 x 8 vs M4 x 12 + nyloc) and Ø32/M4 hub-shaft face assumptions: measure.
- M3 x 14 / washers: 8 needed if the covers are dropped (15 washers); 1 with covers.
- Cable lengths and routing (pods, motors, servos, RS485, power) not in CAD. Battery and switch position undecided.
- Filament mass for connector, Star hubs, spacers not sliced; PETG colour not given.
- Superseded and excluded: V3 list items (44 links, 111 mm standoffs), turret, claw, flower-intake, rollers, heat-set inserts, M4 nuts in the feed backstop.
