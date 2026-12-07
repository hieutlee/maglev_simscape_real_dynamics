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

Without a controller (for example pressing **Run** in Simulink on its own),
the driver stays off and the ball is not held.

## Settings

`startup_maglev.m` sets whether Multibody Explorer opens to show the ball
(`S.visual`) and whether the lab room is drawn around the rig (`S.scene`).
`Twin_Simulator(..., 'visual', false)` overrides the first for one run.

## Contents

```
maglev_digital_twin.slx   the model
maglev_lib.slx, +maglev/  custom Simscape components (magnet, H-bridge, supply, fuse)
params/maglev_params.m    all parameters of the rig
model/                    initialisation, contact and optical sensor functions
controllers/              the board around your controller (handle_controller)
geometry/stl/             CAD of the rig, shown in Multibody Explorer
run_maglev.m              runs the twin (called by Twin_Simulator)
startup_maglev.m          paths and display settings
```
