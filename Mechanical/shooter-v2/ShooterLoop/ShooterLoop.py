# ShooterLoop: animates the `shooter v2` mechanism in a loop until you press Cancel.
# Drives two joints; the motion links move the rest:
#   SV2 Flywheel spins (chain link turns the 5203 rotor 1:1),
#   SV2 Hood sweeps alpha -45..+5 deg (gear link turns the servo pinion 4.77:1).
# Everything goes back to the modelled position (all joints 0) when it stops.
import adsk.core, adsk.fusion, math, time, traceback

FPS = 30
SPIN_DEG_PER_FRAME = 15.0          # visual only; the real wheel runs about 3000 rpm
HOOD_PERIOD_S = 6.0                # one full sweep down and back
HOOD_ALPHA = (-45.0, 5.0)          # matches the joint limits (joint value = -alpha)


def _joint(root, name):
    j = root.asBuiltJoints.itemByName(name)
    if not j:
        raise RuntimeError(f'joint {name} not found: run build_motion() from build_addons.py first')
    return j


def animate(seconds=None, show_dialog=True):
    app = adsk.core.Application.get()
    ui = app.userInterface
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        raise RuntimeError('open the shooter v2 design first')
    root = design.rootComponent
    fly = _joint(root, 'SV2 Flywheel').jointMotion
    hood = _joint(root, 'SV2 Hood').jointMotion
    mid = (HOOD_ALPHA[0] + HOOD_ALPHA[1]) / 2
    amp = (HOOD_ALPHA[1] - HOOD_ALPHA[0]) / 2
    dlg = None
    if show_dialog:
        dlg = ui.createProgressDialog()
        dlg.cancelButtonText = 'Stop'
        dlg.isBackgroundTranslucent = True
        dlg.show('Shooter loop', 'Flywheel spinning, hood sweeping. Press Stop to end.', 0, 100, 0)
    t0 = time.time()
    frame = 0
    try:
        while True:
            t = time.time() - t0
            if seconds is not None and t > seconds:
                break
            if dlg and dlg.wasCancelled:
                break
            fly.rotationValue = math.radians((frame * SPIN_DEG_PER_FRAME) % 360)
            # start at alpha 0, sweep to -45, back up to +5, repeat
            alpha = mid + amp * math.sin(2 * math.pi * t / HOOD_PERIOD_S + math.asin((0 - mid) / amp))
            hood.rotationValue = math.radians(-alpha)
            if dlg:
                dlg.progressValue = int((t % HOOD_PERIOD_S) / HOOD_PERIOD_S * 100)
            app.activeViewport.refresh()
            adsk.doEvents()
            frame += 1
            time.sleep(max(0.0, 1.0 / FPS - 0.005))
    finally:
        hood.rotationValue = 0
        fly.rotationValue = 0
        app.activeViewport.refresh()
        if dlg:
            dlg.hide()
    return frame


def run(context):
    ui = None
    try:
        ui = adsk.core.Application.get().userInterface
        animate()
    except Exception:
        if ui:
            ui.messageBox('ShooterLoop failed:\n{}'.format(traceback.format_exc()))
