# Maglev Teaching Demonstrator: Digital Twin

A high-fidelity Simulink / Simscape / Simscape Multibody twin of the maglev
teaching rig in *Hardware and Sourcing List, Revision 2*. An electromagnet
holds a 12.7 mm AISI 52100 ball (8.42 g) inside a polycarbonate guard tube,
an optical shadow sensor measures its position, and an ST NUCLEO-G474RE drives
the coil through a DRV8874 H-bridge. You write the controller here, test it
against realistic physics and electronics, then port the same code to the board.

![CAD overview](docs/cad_overview.png)

## Quick start (MATLAB R2025b: Simulink, Simscape, Simscape Multibody, Control System Toolbox)

```matlab
cd maglev_simscape
startup_maglev                 % paths
out = run_maglev();            % reference controller, 6 s experiment, 3D view + plots
out = run_maglev('controller','student');   % your controllers/student_controller.m
```

**Display settings** live at the top of `startup_maglev.m`:

```matlab
S.unreal = false;   % true = photoreal Unreal Engine view (Simulink 3D Animation)
S.visual = true;    % true = Multibody Explorer 3D window
S.plot   = true;    % true = results dashboard after run_maglev
```

Change `true`/`false` there and save. Both `run_maglev` and the Simulink
**Run** button follow these settings. Arguments still override them for a
single run, e.g. `run_maglev('unreal', false)`. If you change `S.visual`
while the model is open, re-open the model to apply it.

Opening `maglev_digital_twin.slx` and pressing **Run** also works. Multibody
Explorer opens with the animated 3D rig. Use `run_maglev('visual',false)` for
faster batch runs (about 10x slower than real time with visuals off).

To regenerate everything from source:

```matlab
build_geometry();        % 99 CAD parts -> geometry/stl/*.stl + parts manifest
ssc_build('maglev');     % custom Simscape components -> maglev_lib.slx
build_maglev_model();    % -> maglev_digital_twin.slx
```

## Student control panel (live, interactive)

1. Open `maglev_digital_twin.slx` and press **Run** in the Simulink toolstrip.
   The rig is now armed: the ball rests on the piston and the controller is off.
2. Turn the **set-point knob**. The piston carries the ball to that gap.
3. Press **Start levitation**. The controller switches on and the piston
   lets go of the ball.
4. Play: change the set-point live, **Flick** the ball, try the **STOP**.
5. Press **Finish & catch** to end the run safely.

| Control | What it does |
|---|---|
| **Set-point gap knob** (2.0–9.5 mm) | Before Start: moves the piston, with the ball, to this gap. After Start: the live levitation set-point. |
| **Start levitation** | Switches the controller on (its clock `t` starts at 0 here) and releases the ball. |
| **EMERGENCY STOP** toggle | Latching hardware stop: removes power from the driver whatever the controller does (the ball drops). The red mushroom also latches down in the 3D views. Switch back to RUN to recover: if the ball landed in the cup, the piston carries it back to the set-point and the rig waits for Start again. |
| **Flick ball** | Taps the ball like a finger flick (0.08 N down and 0.02 N sideways, for 10 ms): a visible ~1 mm dip on the gap gauge and scope plus a little sway. Many quick flicks still add up sway, because a levitated ball has almost no sideways damping. Tests disturbance rejection. The number next to the button counts registered flicks. |
| **Finish & catch** | Ends the run safely (see below). |
| Gauges, lamps, scope | Air gap, coil current, winding temperature, run phase, levitating / driver on / STOP lamps, live gap vs set-point. |

**Run sequence** (`model/mf_supervisor.m`; the RUN PHASE display shows the number):

| Phase | Name | What happens |
|---|---|---|
| −1 | Waiting | Controller off; the piston follows the knob, carrying the ball |
| 0 | Hold | Start pressed: the controller starts, the piston still holds the ball |
| 1 | Release | 0.6 s after Start, the piston lowers to its bottom stop |
| 2 | Run | Levitation at the knob set-point |
| 3 | Approach | Finish: the piston rises to 1 mm below the levitating ball |
| 4 | Touch | The piston creeps up until it touches the ball |
| 5 | Lift | The piston lifts 0.3 mm more, so it carries the ball's weight |
| 6 | Hand-over | Controller released (driver off); the ball stays seated on the piston |
| 7 | Lower | The piston lowers the ball to its bottom stop |
| 8 | Done | The simulation stops itself |
| 10 | Stopped | Hardware STOP pressed: driver off, the piston holds still |
| 11 | Recovering | STOP released, ball in the cup: the piston carries it back to the set-point, then phase −1 (press Start again; the controller resets because its clock goes negative) |
| 12 | Ball lost | STOP released but the ball bounced out of the cup onto the floor pad: press Finish to end the run |

The panel's buttons latch (each click toggles them) and the supervisor
counts every change as one click, so a quick click is never missed even
though the simulation runs slower than real time.

All piston moves are speed- and acceleration-limited (2 m/s², well below
g), so a ball resting in the cup never leaves it. The ball is never dropped
from mid-air at the end of a run.

Notes:
* **Why 2.0–9.5 mm and not the whole tube?** The tube is only a guard. The
  range is set by the optical shadow sensor (E06): the slit is 17 mm tall
  and centred at mid-range, and once the ball sits wholly inside it (about
  11.8 mm) the shadow no longer changes, so the controller would be blind.
  9.5 mm keeps 2.3 mm of margin so a flick or sway near the top of the range
  cannot carry the ball past the sensor's edge.
  The coil could lift the ball from about 13 mm (1.6 A of 2.1 A). A wider
  range needs a different sensor, e.g. a laser triangulation sensor or a
  photodiode array.
* Finish is accepted after at least 0.8 s of levitation. If the ball is not
  levitating (e.g. after STOP), there is nothing to catch and the run just ends.
* The physics runs about 10x slower than real time, so the controls act in
  slow motion.
* `run_maglev` and the test scripts use the scripted timeline (Start at
  t = 0) instead of the panel. Dashboard controls only work when the model
  runs from the Simulink editor.
* The piston automation implies motorising the M09 support (for example a
  small lead-screw stepper), which is not on the hardware list yet.
* The reference controller is gain scheduled across the knob range
  (`C.sched` in `maglev_controller_design.m`). A student controller designed
  only at 5 mm may not hold the far end of the range.

Checks: `test_run_sequence` (hold, release, levitate at the lowest and
highest set-points, catch, hand-over without drop, ball seated while
lowering, auto-stop) and `test_estop`.

## Showcase captures (Multibody Explorer)

```matlab
files = capture_showcase();      % run, frame the shot, render video + stills to captures/
```

1. The scripted experiment runs with the **lab scene** on: the room, a
   window band, a wall shelf with parts bins, a bench oscilloscope and a
   monitor behind the rig, plus fixed camera-mount frames.
2. MATLAB pauses so you can frame the shot in Multibody Explorer:
   * **Camera Manager**: new camera, Position = one of the `Camera hero`,
     `Camera low`, `Camera close-up` or `Camera wide` frames (in
     *Rig (Simscape) / Lab scene (visual)*), Aim = `Aim rig`, `Aim lab` or
     the ball. Save the camera with the model to reuse it.
   * **Background** (toolstrip): the backdrop colour.
3. Press Enter. `smwritevideo` renders the view from the simulation results,
   so the video plays in real time and smoothly, however slowly the physics ran.
4. The script composes `captures/maglev_showcase.mp4` (1920x1080): a title card,
   the 3D view with captions for each part of the experiment, live air gap,
   coil current, set-point and run-phase readouts, strip charts, and an end
   card with the run's metrics. It also saves PNG stills of each part, both
   the composed frame and the bare 3D view.

Options: `'frameSize', [3840 2160]` for a 4K Explorer render, `'fps', 60`,
`'controller', 'student'`, `'interactive', false` to capture the current view.
To re-compose without re-running: `capture_showcase('raw', 'captures/maglev_explorer_raw.mp4')`
(uses the run kept in the base workspace as `showcaseOut`).

Turn the scene on for any run with `run_maglev('scene', true)` or `S.scene = true`
in `startup_maglev.m`. It is off by default so the Explorer opens framed on the rig.
After `build_geometry`, refresh the scene with `add_lab_scene`.

## Photoreal view (Simulink 3D Animation / Unreal Engine)

```matlab
out = run_maglev('unreal', true, 'visual', false);   % Unreal window + Simscape physics
imshow(out.unrealFrame)                               % last lecture-camera frame
imshow(out.unrealCloseup)                             % last close-up of the gap and ruler
unreal_preview('lecture.png', camPos, camRot)         % static render for slides/camera set-up
```

![Unreal lecture view](docs/unreal_levitating.png)
![Unreal close-up](docs/unreal_closeup.png)

Simscape still does **all** the physics. The `Unreal 3D view (S3DA)` subsystem
only renders: the static rig and a lab room are built once from
`geometry/unreal_meshes.mat`, and the ball, support cup and stop button are
moved every 20 ms from the Simscape signals. It is commented out by default,
so normal runs don't start Unreal; `run_maglev('unreal',true)` switches it on.

* `export_unreal_meshes` converts the CAD to render meshes: metres,
  crease-angle smooth normals, a per-material physically based finish, and
  conversion to Unreal's left-handed frame (y → −y). It runs automatically
  if the file is missing; rerun it after `build_geometry`.
* Cameras and lighting are in `model/maglev_vis_init.m`: lecture camera,
  ball close-up, sun angles, frame rate.
* A run with the Unreal view takes about twice the wall time of a normal
  run, and the animation plays slower than real time because the physics
  is about 10x slower than real time.
* The ruler sits 39 mm in front of the tube axis, so read it straight on to
  avoid parallax.

Bring-up notes, if you edit the view:
* Opaque parts must have `Transparency` exactly 0. Any value above 0 sends
  them through Unreal's translucent path, which produces see-through parts
  and phantom copies of the rig.
* Camera angles are `[roll pitch yaw]` in radians, and negative pitch looks
  down.
* Cameras mounted on the scene origin render about 0.19 m higher than
  commanded; `VIS.camZbias` compensates.

## What the twin models

| Item | Model | Notes |
|---|---|---|
| E03 ball | 6-DOF rigid body (Multibody), mass and inertia from the list | Free to sway, spin, hit the tube, stick to the pole, drop |
| E02 electromagnet | `+maglev/Electromagnet.ssc`: one magnetic co-energy function gives the force **and** the back-EMF (energy consistent), soft core saturation, radial centring force, R(T) of copper | Design-intent 1400-turn coil, about 7.9 Ω and 0.23 H. **Provisional:** fit to bench data with `tools/fit_electromagnet` |
| Coil thermal | Winding, core and hanger thermal masses, bobbin wall and contact resistances, convection to a 25 °C lab | Copper loss heats the winding, resistance rises, and the controller must cope |
| E10 NTC | 10 k / B3950 bead with a 4 s thermal lag in a 10 k divider into the ADC | |
| E04 DRV8874 | `+maglev/HBridgeDRV8874.ssc`: averaged PH/EN slow-decay bridge, R_DS(on), ITRIP current regulation, UVLO, Hi-Z on nSLEEP with body-diode free-wheeling back into VM | **IPROPI is realistic:** it reads only while the bridge is driving in the PH direction (scaled by duty) and reads 0 in brake or reverse |
| E07 supply | `+maglev/DCSupply.ssc`: 24 V CV/CC adapter that **cannot sink current**, plus its output capacitance | Switching off the coil pumps the rail. Watch VM |
| E12 fuse | `+maglev/Fuse.ssc`: I²t with thermal memory, latches open | T3.15 A slow-blow |
| E13/E14 | Harness resistance, 470 µF bulk capacitor with ESR, bleed resistors | |
| E06 optical sensor | `model/shadow_sensor.m`: diverging Gaussian IR beam through an 8 x 10 mm slit, exact shadow-window overlap, Fresnel losses in the PC tube, 100 Hz flicker, ambient light, TIA bandwidth and rail clipping, RC anti-alias filter, noise | Static curve is nonlinear and saturates outside 0 to 10 mm. Lateral ball motion couples into the reading |
| E01 NUCLEO-G474RE | 10 kHz ADC sample and hold, 12-bit quantisation and noise, one-sample compute delay, TIM1 PWM quantisation (4250 counts) | |
| E11 hardware stop | Latching stop forces nSLEEP low regardless of software. The mushroom visibly latches down 5 mm in the 3D view | Verified by `tools/test_estop.m` (see below) |
| Mains (context) | Lab wall with AS/NZS 3112 switched double outlet (24 V adapter's moulded 3-pin plug, 5 V USB charger feeding the Nucleo) and a spare single outlet | Visual only: the 24 V adapter is modelled electrically from its DC output |
| Gap ruler | Engraved acrylic scale beside the tube reading the air gap directly (0 = pole face), red line at the nominal 5 mm | Align the top of the ball with the scale |
| M09/M10 | Retracting start-support cup with a silicone O-ring seat, silicone catch pad | Ball starts resting at a 5 mm gap. The cup retracts 25 mm at t = 0.6 s |
| Contacts | Hunt-Crossley Hertz contacts with friction and rolling resistance: pole face and edge (steel), tube wall (PC), O-ring (24 patches), pad. Air drag | `model/ball_contact_forces.m` |

## Writing your controller

Edit `controllers/student_controller.m`. It runs every 100 µs with **exactly
what the microcontroller sees**:

```
adc(1)  position sensor counts (higher = more light = ball higher = smaller gap)
adc(2)  DRV8874 IPROPI counts (1.12 V/A while driving only!)
adc(3)  winding NTC divider counts
adc(4)  VM / 11 divider counts
refGap  requested gap [m]          t   time [s]
C       constants: C.Ts, C.lutCounts/C.lutGap (sensor calibration),
        C.A, C.B (linearised plant at 5 mm), C.i0, C.v0, C.R, ...
```

It returns `duty` (−1..1, sign = PH), `en` (nSLEEP) and a 7-element debug
vector that is logged as `ctrl_dbg`. Use persistent variables, arithmetic,
`if` and `for` only, so the code maps line for line to C on the G474.

`controllers/maglev_template_controller.m` is a complete worked reference:
sensor look-up table, then a Kalman filter on [gap, velocity, current,
last command, disturbance], then LQR with integral action and feed-forward,
then supply compensation, plus a fault supervisor (ball lost, stuck to the
pole, over-temperature, over-voltage). Its design script is
`controllers/maglev_controller_design.m`.

### Solution notebook (design → twin, the recommended workflow)

`notebooks/Solutions_up_to_LQI.mlx` is the worked solution in the EGH445
assessment layout: model and parameter table, equilibrium, linearisation,
discretisation at the NUCLEO's 10 kHz, stability/controllability/observability,
open loop, LQR, LQI (with a 5 % mass mismatch and a set-point step), EKF + LQI
with sensor noise, and finally the same design running on the twin. The last
section saves `controllers/solution_gains.mat` (layout:
`controllers/controller_gains_template.m`) and runs
`run_maglev('controller','lqi')`, which uses
`controllers/solution_lqi_ekf_controller.m` on raw ADC counts.

To test your own design the same way: copy the notebook, save your gains to
`controllers/student_gains.mat` (read in your controller as `C.student`),
write the control law in `controllers/student_controller.m`, then run
`run_maglev('controller','student')` or press Run for the live panel.

Things the twin will punish, just like the hardware:

* Using the raw sensor as if it were linear. It isn't, and it saturates.
* Trusting IPROPI as a current sensor at low duty or during braking.
* Ignoring the one-sample delay and the anti-alias filter phase lag at high bandwidth.
* Integrator wind-up while the ball rests on the support.
* Too much noise gain: the duty saturates and the ball buzzes.
* Lateral sway at about 5 Hz. The coil has almost no lateral damping, so a
  flick (`run_maglev('tapForce',[0.05 0 0])`) keeps swinging.

## Experiments

```matlab
run_maglev('tStop', 2.0, 'Tsim', 3)         % press the hardware stop at 2 s
run_maglev('refGap', 7e-3)                  % constant reference
run_maglev('tapForce', [0 0.08 0])          % harder lateral flick
run_maglev('Tamb', 35)                      % hot lab
R = plot_maglev_results(out);               % dashboard + metrics (RMS error, peak VM, ...)
```

The default experiment timeline is in `params/maglev_params.m` (`P.exp`):
enable at 0.1 s, support retract at 0.6 s, steps to 4 and 6 mm, a 2 Hz sine
and a lateral flick at 3.5 s. Logged signals are in `out.logsout`:
`gap_true, ref_gap, coil_current, VM, T_winding, ball_state, electrical,
ctrl_dbg, adc_counts, duty, stop_pressed, tap_force`.

Reference controller result (6 s default experiment): 1.9 µm RMS hold error,
0.75 A hold current, peak VM 24.0 V, about 63 s wall time.

![run](docs/run_template.png)

## Verifying the hardware stop

```matlab
test_estop
```

This runs two scenarios with pass/fail checks: (A) the reference controller
levitating, stop pressed at 2 s; (B) deliberately runaway firmware
(`controllers/runaway_test_controller.m`, nSLEEP high and 100 % duty forever),
stop pressed at 1 s. The checks are: bridge off within 1 ms, coil current
below 10 mA within 20 ms, VM below the DRV8874 40 V absolute maximum, fuse
intact, ball released, and the stop staying latched.

On the real rig, repeat scenario B with the coil replaced by a power resistor
and a scope on the coil current and VM before levitating anything.

## Updating the twin when parts are chosen

Everything physical lives in `params/maglev_params.m`, grouped by hardware-list ID.

* **E02 coil chosen:** measure force against gap and current, then run
  `fit_electromagnet(gap, I, F)` and paste the printed constants. Measure R
  and L and set `C.R20`, `C.Linf`. Update the geometry fields in `P.geom` if
  the dimensions differ, then run `build_geometry; build_maglev_model`.
* **E06 sensor built:** record ADC counts against feeler-gauge gaps, then run
  `fit_optical_sensor(gap, counts)`.
* **E03 balls arrive:** weigh them on S06 and set `B.m`.
* **E07 supply chosen:** set `S.Vset`, `S.Ilim` and `S.Cout`.

## Folder map

```
run_maglev.m, startup_maglev.m       entry points
maglev_digital_twin.slx              the model (generated)
params/maglev_params.m               all parameters (by hardware-list item)
+maglev/*.ssc, maglev_lib.slx        custom Simscape components
model/                               model builder, init, contact and optics functions
controllers/                         template, student stub, design script, LQI+EKF solution
notebooks/                           Solutions_up_to_LQI.mlx (design -> twin workflow)
geometry/                            CAD generator (+gm mesh toolkit), stl/ output
tools/                               plots, CAD preview, calibration fitters
docs/                                curated images shown in this README (committed)
captures/                            everything the tools render: dashboards, CAD and
                                     Unreal previews, showcase videos (git-ignored)
```

## Limitations (be honest with students)

* The coil and sensor constants are design estimates until E02 and E06 are
  measured. Absolute numbers (hold current, sensor slope) will change; the
  structure won't.
* The bridge is cycle-averaged, so 20 kHz current ripple is not shown.
* Eddy currents in the core and ball, and hysteresis, are not modelled.
  Lateral damping is therefore close to zero; the real rig may damp sway slightly more.
* Refraction through the curved tube wall is folded into a constant
  transmission factor.
