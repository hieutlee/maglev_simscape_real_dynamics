# digital_twin: the full rig (nothing to edit here)

This folder is the Simulink / Simscape digital twin of the Maglev Teaching
Demonstrator. **You do not need to open or change anything here.** Write your
controller in the folder above and run it with

```matlab
[T, Y, U] = Twin_Simulator(Controller, student_ID);
```

`Twin_Simulator` loads this twin, personalises it with your student ID, and
calls your `Controller(t, y)` every 100 µs, exactly as the NUCLEO-G474RE would.

## What the twin models

* **Magnet** (E02 coil): soft core saturation, back-EMF from the moving ball,
  inductance that changes with the gap and current, coil heating.
* **Ball**: a 12.7 mm steel ball moving in 3D (Simscape Multibody), with
  contacts against the pole face, the tube wall and the start-up piston, and
  air drag. It can sway sideways.
* **Optical gap sensor** (E06): LED shadow sensor with its nonlinear
  response, ambient light, and noise.
* **Board** (E01): 12-bit ADC, 10 kHz control loop with one sample of
  computation delay, the calibration table that turns ADC counts into a gap.
* **Power** (E04, E10): DRV8874 H-bridge, 24 V supply, fuse.
* **Start-up piston**: holds the ball at the starting gap and drops away at
  t = 0.6 s.

## Pressing Run in Simulink (optional)

You can also run the twin from Simulink with its control panel (set-point
knob, Start levitation, Finish & catch, hardware stop). The twin keeps the
last controller you ran with `Twin_Simulator`: open `maglev_digital_twin.slx`,
press **Run**, and press **Start levitation**. (To hand over a controller
without running `Twin_Simulator`: `twin_controller_call('set', {Controller, 1e-4})`.)

Your `Controller(t, y)` holds its own set-point. If it takes a third input,
`Controller(t, y, r)`, it is also given the knob's set-point r [m] and can
follow the knob. Without a controller the driver stays off and the ball is
not held.

## The 3D window

Every `Twin_Simulator` run opens the Multibody Explorer 3D window, so you can
watch the ball while your controller runs.

## Contents

```
maglev_digital_twin.slx   the model
maglev_lib.slx, +maglev/  custom Simscape components (magnet, H-bridge, supply, fuse)
params/maglev_params.m    all parameters of the rig
model/                    initialisation, contact and optical sensor functions
controllers/              the NUCLEO firmware around your controller (maglev_controller)
geometry/stl/             CAD of the rig, shown in the 3D window
```
