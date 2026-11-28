# shooter v2 add-ons

Fusion design `shooter v2` (hand-modelled wheel, hood and shaft). [build_addons.py](build_addons.py) adds the side plates, the hood gear, the chain drive and the hardware as separate components. To re-run a part, open the design and exec the file, then call `build_plates()`, `build_gears()`, `build_servo()`, `build_drive()`, `build_hardware()` or `check()`. Each call replaces its own component. The design hasn't been saved since these were added.

CAD only. Not built or tested.

Frame: x is the shaft, +z is up, and the ball enters at the bottom of the hood and fires toward −y. Hood angle α = 0 is where the hood sits now: exit end at polar 72°, about 18° launch.

| Item | Value |
|---|---|
| Side plates | 2x 6 mm (`side_plate_t`), printed. −x plate at x −85..−79, +x plate at 13..19, so 92 mm between them. Same outline: 310 x 200 mm, bottom edge 125 mm below the wheel axis. |
| Mounting | 13x M4 along the bottom edge, 8 mm up, at 24 mm pitch (goBILDA 8 mm grid), y −120..168. They bolt to the side face of U-channel or any grid part. |
| Tie-rods | 3x Ø8 x 92 mm standoffs at (−40, −80), (−120, 40) and (155, 60). Clear of the hood and the ball path. |
| Hood drive | 100T-pitch sector gear (m1.5, R 75, 20 teeth over 70°), 6 mm thick, bolted to the +x fan plate's outer face with 4x M4. A 20T pinion turns it. **5:1**, so 250° of servo gives 50° of hood. |
| Hood travel | α −45..+5, about 63° to 13° launch. Teeth have 3+ spare at each end. |
| Servo | 2000-0025-0003, outboard of the +x plate on 3 mm spacers, spline toward the hood through a 42 x 22 window. Pinion centre at (87.3, 21.8). |
| Guide pins | Ø3 dowels pressed into each plate at r 122.3, 10°, riding in the hood's existing grooves. They use groove positions 5..55° over the travel. The groove ends (0.5° and 69.8°) are hard stops at α +9.5 and −59.8, outside servo travel. |
| Flywheel drive | 5203-2402-0001 (6000 RPM), 1:1 chain, 16T/16T, 54 links, centres 120.65 mm. Motor at (−85.3, −85.3), body between the plates, face on the −x plate, with 6 mm slots for tension. Sprockets and chain sit outboard of the −x plate at x −92..−89. |
| Shaft | Body7 extended 18 mm, now to x +23, to reach the +x plate bearing. |

## Checks (all passed)
- The hood and sector were rotated through α −45, −40, −30, −20, −10, 0 and +5 against every fixed part, including the plates, pins, standoffs, motor, servo, chain, wheel and shaft. No clashes. At α 0 the meshed sector and pinion don't touch (0.15 mm backlash).
- A Ø71.1 ball was swept up the feed, round the hood and 250 mm out the top, at 5 hood angles. It never touches a new part.
- The timeline is healthy.

## Open before cutting or printing
- **Chain pitch.** Modelled as #25 (6.35 mm). If goBILDA's chain is 8 mm pitch, use 16T sprockets with 46 links: centres come out at 120.0, almost the same. Change `CHAIN_P`/`LINKS` and re-run.
- **Placeholders. Take these from goBILDA STEP files:** the 5203 1:1 body length (90 mm assumed; if it's over 92, it hits the +x plate), the motor face pattern (16 mm square M4) and boss (Ø18), the servo body, tab holes and spline height, the Ø22 shaft bearing bore, and the pinion's Ø6 hub bore.
- **Chain at 3000+ RPM** is loud and wears sprockets. Add a guard, and watch it on the first spin-up.
- **The gap is 72 mm against a 71.1 mm Pollen, so there's no squeeze.** The static design used 3 mm. Check whether that's intended.
- The hood hubs have a Ø25 bore on the Ø8 shaft, and no bearing is modelled. The hood needs one, since the shaft spins.
- The sector bolt holes double as a drill template. The fan plate itself has no holes yet: drill and tap M4 at r 40 (15°, 50°) and r 64 (3°, 61°).
- The entry end of the hood moves with α, from polar −2° to −47°, so the feed has to meet it across that range.
- At 6 mm and solid, each plate is about 325 cm³. Lighten them before printing.
