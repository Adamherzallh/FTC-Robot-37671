# shooter v2 add-ons

Fusion design `shooter v2` (hand-modelled wheel, hood and shaft). [build_addons.py](build_addons.py) adds the side plates, squeeze liner, hood ring gear, servo cartridge, chain drive and hardware, each as its own component. To re-run a part, open the design, exec the file and call one of the `build_*()` functions or `check()`. Each call replaces its own component.

CAD only. Not built or tested.

Frame: x is the shaft, +z is up. The ball enters at the bottom of the hood and fires toward −y. Hood angle α = 0 is where the hood sits now: exit end at polar 72°, about 18° launch.

| Item | Value |
|---|---|
| Squeeze liner | **4.5 mm squeeze** (`hood_squeeze`, about 6% of the Pollen). Printed shim inside the hood liner: surface r 114.6, so the gap is 66.6 mm. It runs over the full liner span (−2..71.6°) with a 12° smooth lead-in at the entry. 57 mm wide (x −64.5..−7.5), slotting between the hood's 7 mm liner ribs. Print 3 / 4.5 / 6 mm versions and tune on the bench. |
| Side plates | 2x 6 mm (`side_plate_t`), printed. −x plate at x −85..−79, +x plate at 13..19, 92 mm apart. 310 x 200 mm. |
| Mounting | 13x M4 along the bottom edge, 8 mm up, at 24 mm pitch (goBILDA 8 mm grid), y −120..168. |
| Tie-rods | 3x **12 mm hex M5 standoffs, 92 mm long**, at (−40, −80), (−120, 40) and (160, −55). Ø5.3 holes in the plates. |
| Hood drive | Ring sector at the hood rim: part of a 124T m2 gear (R 124), 25 teeth over about 72°, r 98..126, 6 mm thick at x 5..11. Bolted to the +x fan plate's outer face with 4x M4 countersunk screws into heat-set inserts in the fan plate, at (r, θ) (105, 3°), (115, 3°), (105, 61°) and (115, 61°). |
| Pinion | 26T m2, 4 mm face, x 7..11. Centre (145.5, 36.3): 150 mm from the shaft at 14°. Held on the spline by one M3 screw, reached through a Ø14 hole in the +x plate. |
| Ratio / travel | 4.77:1. α −45..+5 (50° of hood, launch about 63° to 13°) needs 238.5° of servo, leaving 11.5° spare out of 250°. Limit α to −45..+5 in code. 3 spare teeth at each end. |
| Servo | 2000-0025-0003, **inside the plates**, behind the hood (+y). Spline points +x. Body x −32.5..6, long axis along z. At least 9 mm from the hood and ring at every angle, and at least 15 mm from the ball. |
| Servo cartridge | One printed bracket (PETG or nylon, 100% walls). A 6 mm wall (x −4..2) holds the servo by its tabs: 4x M4 heat-set inserts, screws from −x. 4 legs (Ø10, x 2..13), each screwed through the +x plate from outside into an insert. The leg holes are slotted along the line of centres (−0.2 to +0.5 mm) to set backlash. To service, take out the 4 screws and the servo, bracket and pinion slide out as one unit. |
| Guide pin | −x only: Ø3 dowel pressed into the −x plate at r 122.3, 10°, riding in the hood groove. The +x pin is gone because the ring covers that groove. |
| Flywheel drive | 5203-2402-0001 (6000 RPM), 1:1 chain, 16T/16T, 54 links, centres 120.65 mm. Motor at (−85.3, −85.3) between the plates, face on the −x plate, with 6 mm tension slots. Chain outboard of the −x plate. |
| Shaft | Body7 extended 18 mm, now to x +23, to reach the +x plate bearing. |

## Motion and colours
`build_motion()` and `apply_colors()` set these up.
- **Components:** your wheel and shaft are now the `Flywheel` component, and the hood is the `Hood` component. Joints need components, not loose bodies.
- **Grounded:** the side plates, standoffs and pin, servo, cartridge, motor body and chain.
- **Rigid groups:**
  - Flywheel with its sprocket.
  - Hood with its ring gear and squeeze liner.

**As-built revolute joints** (all about the x direction):

| Joint | Drives | Notes |
|---|---|---|
| `SV2 Flywheel` | Flywheel (on the shaft axis) | |
| `SV2 Hood` | Hood (on the shaft axis) | Limits −5..45° joint, which is α +5..−45. Joint value = −α. |
| `SV2 Pinion` | Servo pinion | |
| `SV2 Motor` | 5203 rotor | |

**Motion links:**

| Link | Between | Ratio | Direction |
|---|---|---|---|
| `SV2 chain 1:1` | Flywheel ↔ motor | 1:1 | Same |
| `SV2 hood gear` | Hood ↔ pinion | 26:124 | Opposite |

Checked: with the hood driven to −45, −20, −10, 0 and +5, the ring and pinion never interfere, so the gears stay in mesh.

**Colours:**

| Part | Colour |
|---|---|
| Plates | Charcoal |
| Flywheel | Green |
| Shaft and sprockets | Steel |
| Hood | Orange |
| Squeeze liner | Yellow |
| Ring gear | Blue |
| Pinion | Red |
| Servo | Black |
| Cartridge | Purple |
| Motor | Teal |
| Chain | Dark grey |
| Standoffs | Brass |

**Loop:**
- Run **Utilities > Add-Ins > Scripts > ShooterLoop**. The flywheel spins and the hood sweeps 0 → +5 → −45 → 0 every 6 s; the pinion and motor follow through the links.
- It runs at about 20 fps. Press **Stop** in the progress box to end it, and everything returns to 0.
- The source is in [ShooterLoop/](ShooterLoop/), and a copy is installed in Fusion's Scripts folder.

**Re-running:** if you re-run a `build_*()` that replaces a moving or grounded component, run `build_all_motion()` afterwards. It redoes the joints, limits, links and colours.

## Checks (all passed in Fusion)
- **Hood swing:** the hood, ring gear and squeeze liner were rotated through α −45, −40, −30, −20, −10, 0 and +5 against every fixed part (plates, pin, standoffs, motor, servo, cartridge, chain, wheel, shaft). No clashes. At α 0 the meshed ring and pinion don't touch.
- **Ball path:** a Ø71.1 ball, on the squeezed path at r 81.3, was swept up the feed, round the hood and 250 mm out, at 5 hood angles. It never touches an add-on part.
- **Timeline:** healthy.

## How the servo spot was chosen
Three layouts were designed, and each was checked independently:
- **Below the wheel:** failed. Only 2 mm margins, and the screws were unreachable.
- **Behind the hood with a 120T sector:** feasible, but only 2-3.7 mm to the hood, and the plates had to grow.
- **Ring gear at the hood rim with the servo outside the hood sweep:** won. Best margins, no idler, and the cartridge slides out for service.

## Open before cutting or printing
- **Chain pitch:** modelled as #25 (6.35 mm). If goBILDA's chain is 8 mm pitch, use 16T with 46 links (centres 120.0). Change `CHAIN_P`/`LINKS` and re-run.
- **Placeholders. Take these from goBILDA STEP files:**
  - 5203 1:1 body length (90 mm assumed; if it's over 92, it hits the +x plate).
  - Motor face pattern (16 mm square M4) and boss (Ø18).
  - Servo body, spline length and height, tab position and holes. The pinion is only 1 mm from the servo top face and 2 mm from the plate and fan plate.
  - Ø22 shaft bearing bore and the pinion's Ø6 hub bore.
- **Pinion strength:** a 4 mm m2 face takes about 33 MPa at full servo stall. Print it in nylon or PETG, or use a metal gear.
- **Ring support:** the ring is only backed by the fan plate at its rim and spokes. Over the fan-plate window (θ 7.5..52.5) it's unsupported.
- **Chain at 3000+ RPM** is loud and wears sprockets. Add a guard.
- **Hood bearing:** the hood hubs have a Ø25 bore on the Ø8 shaft, and no bearing is modelled. The hood needs one, since the shaft spins.
- **Liner fixing:** the squeeze liner needs fixing to the hood, for example M3 heat-set inserts in the liner with screws through the hood liner from behind.
- **Feed:** the entry end of the hood moves with α, from polar −2° to −47°, so the feed has to meet it across that range.
- **Plate weight:** each solid 6 mm plate is about 325 cm³. Lighten them before printing.
