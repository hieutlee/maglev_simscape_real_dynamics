# How to use the dynamics and simulator functions

The majority of your task is to implement the control_law_handle function, which will be used to compute the control input u(kT) at each sampling time kT. The control law is used by the System_Simulator function (fast, MATLAB only) and by the Twin_Simulator function (the full digital twin of the rig). Start from the template `MaglevScript.m`: the model is set up for you, and the controller is yours to build in `createObserverController.m`. As given, the template controller outputs u = 0, so the ball is not held until you design one.

The same controller handle runs on both:

1. **Tier 1, `System_Simulator`**: the "real" nonlinear dynamics (`Maglev_Dynamics`), a few seconds per run. Design and debug here.
2. **Tier 2, `Twin_Simulator`**: the Simulink / Simscape digital twin in `digital_twin/` (3D ball, optical sensor, ADC, H-bridge, 10 kHz NUCLEO loop, heating, start-up piston), about 1 to 5 minutes per run. Final check before the hardware.

Your student ID personalises the plant in both tiers in the same way: the ball mass and coil resistance are a few percent off, a constant plus a slow sinusoidal force pushes on the ball, and the sensor noise sequence is yours. student_ID = 0 gives the nominal plant.

The protected `.p` files are what you run; the `_org.m` files with the same names are their open-source versions.

## Files

| File | Who | What |
|---|---|---|
| `MaglevScript.m` | you | Template: parameters, equilibrium, linearisation and discretisation are given; design Kd and Ld (TODO), then run both tiers |
| `createObserverController.m` | you | Template of your controller handle u = Controller(t, y). Returns u = 0 until you fill it in. Most of your work goes here |
| `System_Simulator.p` / `_org.m` | given | Discrete ZOH control of a continuous system (Tier 1) |
| `Maglev_Dynamics.p` / `_org.m` | given | The "real" maglev dynamics with your student ID variations |
| `Twin_Simulator.p` / `_org.m` | given | Runs your controller handle on the digital twin (Tier 2) |
| `Maglev_Variation.p` / `_org.m` | given | How the student ID changes the plant (used by both tiers) |
| `digital_twin/` | given | The Simulink / Simscape model of the rig |

## For the teaching team only (do not hand out)

| Path | What |
|---|---|
| `solution/MaglevScript_Solution.m` | Working solution of the template: LQR + Luenberger observer, run on both tiers |
| `solution/createObserverController_Solution.m` | The working controller handle used by the solution |
| `*_org.m` | Open-source versions of the protected `.p` files (they reveal the hidden plant and variations) |

For a student release, remove `solution/` and every `*_org.m` file; keep the `.p` files.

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
    student_ID:         Student ID (same variation as Maglev_Dynamics).

Options:

    'Tsim'    simulated time [s] (4)
    'refGap'  gap at which the start-up piston holds the ball; use x_bar(1) [m] (5e-3)
    'visual'  show the ball in Multibody Explorer (setting in digital_twin/startup_maglev.m)

Outputs:

    T, Y, U : sample times, measured gap and applied voltage, as for System_Simulator.
    out     : the full Simulink output (true gap, coil current, temperature, ...).

The controller is switched on at t = 0 while the start-up piston still holds the ball; the piston drops away at t = 0.6 s and the ball must then levitate on your controller alone. If the ball is lost, the driver switches off and a warning tells you when.

Do not have the original `maglev_simscape` folder on the MATLAB path at the same time: Twin_Simulator stops with an error if it finds another copy of the twin.

Author: Hieu Le (EGH445 Modern Control), based on the MSD_RealDynamic example by Guilherme Froes Silva (QUT).

Date: 2026-12-05
