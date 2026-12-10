# Maglev Teaching Demonstrator: real dynamics and digital twin

<p align="center">
  <img src="docs/images/rig_levitation.gif" width="760" alt="The digital twin: the start-up piston drops away and the steel ball levitates under the electromagnet">
</p>

Design a controller that levitates a 12.7 mm steel ball under an electromagnet, then test it on two simulators: a fast nonlinear model of the "real" plant, and a high-fidelity Simulink / Simscape digital twin of the Maglev Teaching Demonstrator rig (magnet with core saturation, 3D ball motion and contacts, optical gap sensor, 12-bit ADC, H-bridge on a 24 V supply, 10 kHz NUCLEO control loop, coil heating). Your student ID gives you your own version of the plant.

<table>
  <tr>
    <td><img src="docs/images/rig_hero.png" alt="The digital twin of the rig, ball levitating"></td>
    <td><img src="docs/images/rig_closeup.png" alt="Close-up: the ball floating below the pole face, the optical sensor and the gap ruler"></td>
  </tr>
  <tr>
    <td align="center">The digital twin of the rig</td>
    <td align="center">The ball, the optical gap sensor and the ruler</td>
  </tr>
</table>

## How to use the dynamics and simulator functions

The majority of your task is to implement the control_law_handle function, which will be used to compute the control input u(kT) at each sampling time kT. The control law is used by the System_Simulator function (fast, MATLAB only) and by the Twin_Simulator function (the full digital twin of the rig). Start from the template `MaglevScript.m`: the model is set up for you. Your work has two parts:

1. **Design, in `MaglevScript.m`**: choose the state-feedback gain `Kd` and the observer gain `Ld` (the TODOs), for example with `dlqr` and `place`.
2. **Implementation, in `createObserverController.m`**: write the equations that run every sample. The observer updates its state estimate from the measured gap y, and the controller computes u from that estimate, using the gains from part 1.

As given, the template controller outputs u = 0, so the ball is not held until you complete both parts.

The same controller handle runs on both:

1. **Tier 1, `System_Simulator`**: the "real" nonlinear dynamics (`Maglev_Dynamics`), a few seconds per run. Design and debug here.
2. **Tier 2, `Twin_Simulator`**: the Simulink / Simscape digital twin in `digital_twin/` (3D ball, optical sensor, ADC, H-bridge, 10 kHz NUCLEO loop, heating, start-up piston), about 1 to 5 minutes per run. Final check before the hardware.

Your student ID personalises the plant in both tiers in the same way: the ball mass and coil resistance are a few percent off, a constant plus a slow sinusoidal force pushes on the ball, and the sensor noise sequence is yours. student_ID = 0 gives the nominal plant.

The protected `.p` files are what you run; the `_org.m` files with the same names are their open-source versions.

## Files

| File | Who | What |
|---|---|---|
| `MaglevScript.m` | you | Template: parameters, equilibrium, linearisation and discretisation are given; design Kd and Ld (TODO), then run both tiers |
| `createObserverController.m` | you | Template of your controller handle u = Controller(t, y): the observer and control equations that use your Kd and Ld. Returns u = 0 until you fill it in |
| `System_Simulator.p` / `_org.m` | given | Discrete ZOH control of a continuous system (Tier 1) |
| `Maglev_Dynamics.p` / `_org.m` | given | The "real" maglev dynamics with your student ID variations |
| `Twin_Simulator.p` / `_org.m` | given | Runs your controller handle on the digital twin (Tier 2) |
| `Maglev_Variation.p` / `_org.m` | given | How the student ID changes the plant (used by both tiers) |
| `digital_twin/` | given | The Simulink / Simscape model of the rig. Nothing to open or edit: `Twin_Simulator` runs it and shows the ball in a 3D window |

## For the teaching team only (do not hand out)

| Path | What |
|---|---|
| `solution/MaglevScript_Solution.m` | Working solution of the template: LQR, then LQI (integral action) with a Luenberger observer and a 100 Hz notch for the room-light flicker in the sensor, run on both tiers |
| `solution/createObserverController_Solution.m` | The working controller handle used by the solution. Given the design model's equilibrium, it also takes a set-point, u = g(t, y, r), so it follows the knob when you press Run in Simulink (the solution script opens the model for that at the end). It handles set-point steps, and it never drives the coil current negative, so a ball knocked onto the pole face is let go again instead of held there |
| `*_org.m` | Open-source versions of the protected `.p` files (they reveal the hidden plant and variations) |

For a student release, remove `solution/` and every `*_org.m` file; keep the `.p` files.

### What the solution achieves (student ID 10383786)

Tier 1: LQR leaves a small steady error from the model mismatch; integral action (LQI) removes it.

![LQR vs LQI on System_Simulator](docs/images/results_tier1.png)

Tier 2: on the digital twin the LQI controller holds the ball 0.6 µm from the set-point. The optical sensor also picks up 100 Hz room-light flicker; the notch filter stops the controller chasing it (coil-voltage ripple 3.58 → 0.38 V rms).

![LQI on the digital twin, without and with the 100 Hz notch](docs/images/results_twin.png)

### Easter egg: the hidden maglev line

`digital_twin/maglev_digital_twin_easter_egg.slx` is the same twin plus a hidden maglev line far below the rig. `Twin_Simulator(..., 'model', 'maglev_digital_twin_easter_egg')` runs it; the only clue is a comment under the `Twin_Simulator` call in `MaglevScript.m`. Results are identical to the standard twin, which stays the default. Students who find it zoom out (or press **Fit**) in the 3D window: a three-car maglev train loops around an icy mountain, through a tunnel, and stops at a station whose sign carries a message to them; its back has a QR code to the author's LinkedIn. The train runs on its own fixed-step solver, so it adds only about 6% to a twin run.

<p align="center">
  <img src="docs/images/egg_train.gif" width="760" alt="The hidden maglev line: the train loops around the icy mountain">
</p>

<table>
  <tr>
    <td><img src="docs/images/egg_line.png" alt="The whole line: mountain, tunnel, station"></td>
    <td><img src="docs/images/egg_station.png" alt="The train stopped at the station, under the sign"></td>
    <td><img src="docs/images/egg_sign_back.png" alt="The back of the sign: a LinkedIn QR code"></td>
  </tr>
  <tr>
    <td align="center">The line, the icy mountain and the tunnel</td>
    <td align="center">The station and its sign</td>
    <td align="center">The back of the sign</td>
  </tr>
</table>

## System_Simulator
System_Simulator - Simulates a continuous-time system under discrete, ZOH control.

```
[T, Y, U_zoh] = System_Simulator(system_dynamics_handle, ...
       initial_state, t_span, control_law_handle, sample_time, student_ID, output_function_handle)
```

Inputs:

    system_dynamics_handle: Function handle for the continuous system dynamics.
                            Expected signature: dxdt = f(t, x, u, student_ID)
                            where u is the control input.
    initial_state:          Column vector of initial state values x(0).
    t_span:                 Time interval for simulation, e.g., [t_start, t_end].
    control_law_handle:     Function handle for the discrete control law.
                            Expected signature: u = g(t, y)
                            where y is the system output at sample time t.
    sample_time:            Sampling period (Ts) for the discrete controller.
    student_ID:             Student ID for personalising the dynamics.
                            It is used to define disturbances, noise, etc.
    output_function_handle: (Optional) Function handle to compute system output y from state x.
                            Expected signature: y = h(t, x)
                            For Maglev_Dynamics the default is the measured air gap
                            (x1 plus sensor noise). Pass @(t,x)x for the full state.

Outputs:

    T:      Column vector of the sample times.
    Y:      Matrix of system outputs at each time in T (each row is y(t)').
    U_zoh:  Matrix of the piecewise constant ZOH control input applied
            from each time in T (each row is u(t)').

## Maglev_Dynamics
Maglev_Dynamics - The "real" nonlinear dynamics of the maglev rig.

    dxdt = Maglev_Dynamics(t, x, F_input, student_ID)

Inputs:

    t          : Current time (scalar).
    x          : Current state vector [x1; x2; x3]
                 x1 = air gap [m] (positive downwards), x2 = velocity [m/s], x3 = coil current [A]
    F_input    : Coil voltage u [V]. A scalar value or a function handle
                 expecting inputs (t, x), e.g., F_input = @(t, x) 6.3.
                 Limited to +-23.5 V by the 24 V H-bridge.
    student_ID : Student ID for personalising the dynamics (0 = nominal).

Output:

    dxdt       : State derivative vector [x1_dot; x2_dot; x3_dot].

It is more detailed than the simplified design model in `MaglevScript.m`: the iron core saturates softly, the moving ball induces a back-EMF, and the inductance changes with the current. Your controller has to cope with that difference.

## Twin_Simulator
Twin_Simulator - Runs a discrete control law on the full digital twin of the rig.

```
[T, Y, U, out] = Twin_Simulator(control_law_handle, student_ID, Name, Value, ...)
```

Inputs:

    control_law_handle: The same handle as for System_Simulator: u = g(t, y)
                        t = time since the controller was switched on [s] (0, Ts, 2 Ts, ...)
                        y = measured air gap [m], u = coil voltage [V]
                        The twin calls it at 10 kHz (Ts = 1e-4 s): design for that Ts.
                        Optional: a handle u = g(t, y, r) is also given the set-point r = 'refGap' [m].
    student_ID:         Student ID (same variation as Maglev_Dynamics).

Options:

    'Tsim'    simulated time [s] (4)
    'refGap'  gap at which the start-up piston holds the ball; use x_bar(1) [m] (5e-3)
    'visual'  show the ball in the Multibody Explorer 3D window (true)

Outputs:

    T, Y, U : sample times, measured gap and applied voltage, as for System_Simulator.
    out     : the full Simulink output (true gap, coil current, temperature, ...).

The controller is switched on at t = 0 while the start-up piston still holds the ball; the piston drops away at t = 0.6 s and the ball must then levitate on your controller alone. If the ball is lost, the driver switches off and a warning tells you when.

To run the twin from Simulink with its control panel instead (set-point knob, Start levitation, Finish & catch), run your controller once with `Twin_Simulator` (the twin keeps it), then open `digital_twin/maglev_digital_twin.slx`, press Run, and press Start levitation. A controller with the third input r follows the knob. Set-point changes are steps, and the panel can also change the flick strength, a steady push on the ball and the sensor noise while the ball levitates (see `digital_twin/README.md`).

Author: Hieu Le (EGH445 Modern Control), based on the MSD_RealDynamic example by Guilherme Froes Silva (QUT).

Date: 2026-12-05
