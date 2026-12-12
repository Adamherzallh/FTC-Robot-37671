# Limelight 3A on the shooter, 2026-12-12

In the Fusion design `Robot - 6mm frames` (version 10) as the component `Limelight 3A`. `limelight_mount.py` makes `limelight-mount.step` and `limelight-bracket.stl`.

![Limelight 3A on the shooter](limelight-on-shooter.png)

- **Faces the rear, tilted up 20 deg.** Shooter v6 fires rearward over the flywheel (the ball climbs the front of the flywheel and leaves at the top going back), so the camera looks where the shots go. Lens about 275 mm above the floor, at the shooter's rear end (x 81), 107 mm right of the robot centre line.
- **Mount:** printed bracket (`limelight-bracket.stl`, PETG, 4 walls, 40% infill) on the outer face of the shooter's right goBILDA 1121 channel, 4x M4x10 into the channel's holes. Camera: 2x M4 into its threaded back holes through the two slots.
- **Out of the way:** above the feed-connector flange and the right side frame, outside the ball's path (the ball stays within about y -50..+22). No overlap with the rest of the CAD, hood checked from -40 to +5 deg.
- **Wiring:** USB-C to USB-A from the camera to the Control Hub's blue USB 3.0 port (Limelight docs). Power comes over USB (4 W max).
- **Camera:** 72.11 x 48.11 x 16.80 mm, 91 g, FOV 54.5 x 42 deg (Limelight 3A quick-start, docs.limelightvision.io).

## Not checked
- The camera's back hole spacing isn't in Limelight's text docs: the slots should find two holes, but check on the real camera before printing.
- That the shooter really fires rearward: confirm on the first test shot. If it fires forward, move the camera to the front.
- Code: nothing reads the Limelight yet. Config name to use: `limelight`.
