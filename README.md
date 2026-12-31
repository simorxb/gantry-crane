# Gantry Crane - Simscape Multibody Modeling and Control

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=simorxb/gantry-crane)

## Summary
This project builds an open-loop planar gantry crane plant in Simscape Multibody and cross-checks it against the same dynamics written as nonlinear ODEs in MATLAB. A cart force pulse (constant force, then drop to zero) drives the motion. The signals logged from the Multibody model and the ODE trajectories are compared on the same plot. The verified plant sits in its own file, `crane_plant.slx`, and the control studies reuse it. The first one, a PD on cart position, is in Part 2.

## Project Overview
A gantry crane is a cart that moves horizontally while a suspended load swings. The swing couples into the cart motion, so any force step on the cart leaves residual sway after the force is removed. That underdamped load angle is the plant feature that anti-sway control has to handle.

Here the plant is built twice. First as a Simscape Multibody mechanism: prismatic cart on a rail, revolute pivot, light visualization rod, and a point-mass load, with viscous friction on the cart and at the pivot. Second as the classical nonlinear cart-pendulum ODEs, integrated with `ode45`, neglecting the visualization rod mass. Matching the two responses on cart position, cart velocity, and load angle is the check that the Multibody frames, joint senses, and friction terms are oriented correctly.

The force profile is a rectangular pulse: applied force $F_{\mathrm{step}}$ until $t_{\mathrm{step}}$, then zero. While the force is on, the cart accelerates and the load lags. When the force drops, friction decelerates the cart and the load swings ahead. Steady cart velocity after the pulse is zero.

### Key Features
- **Dual plant**: Simscape Multibody model plus independent nonlinear ODE reference
- **Open-loop pulse**: force on, then force off; no feedback
- **Friction on both joints**: cart viscous damping $b$, pivot rotational damping $c$
- **Mechanics Explorer**: Multibody animation kept enabled for qualitative checks
- **Shared parameters**: `crane_params.m` drives both the `.slx` model and the ODE

## Gantry Crane Modeling

### Plant equations
The ODE plant (rod mass neglected) is:

$$
(M+m)~\ddot{x} + m L (\ddot{\theta}\cos\theta - \dot{\theta}^{2}\sin\theta) = F - b~\dot{x}
$$

$$
L~\ddot{\theta} + \ddot{x}\cos\theta + g\sin\theta + \frac{c}{m L}~\dot{\theta} = 0
$$

Where:
- $M$: cart mass
- $m$: load mass (point mass)
- $L$: rope length
- $b$: cart viscous friction
- $c$: pivot rotational viscous friction
- $g$: gravity
- $x$: cart position along the rail
- $\theta$: load angle from vertical ($\theta = 0$ hangs straight down; $\theta > 0$ means the load is on the $+x$ side of the pivot)
- $F$: horizontal force on the cart

### Nominal parameters
- **Cart mass $M$**: 10 kg
- **Load mass $m$**: 2 kg
- **Rope length $L$**: 2 m
- **Cart friction $b$**: 10 N·s/m
- **Pivot friction $c$**: 0.1 N·m·s/rad
- **Gravity $g$**: 9.81 m/s²

## Simulation Scenario
- **Initial state**: cart and load at rest, $\theta = 0$
- **Input**: $F = F_{\mathrm{step}}$ for $t < t_{\mathrm{step}}$, then $F = 0$
- **Default pulse**: $F_{\mathrm{step}} = 10$ N, $t_{\mathrm{step}} = 3$ s
- **Stop time**: 40 s
- **Outputs logged**: $t$, $F$, $x$, $\dot{x}$, $\theta$ (deg), written to `crane_step.csv`

## Simulink and Simscape Implementation
The crane is a subsystem reference, `crane_plant.slx`, shared by `crane_open_loop.slx` and `crane_pd.slx`. It moves in the world $XY$ plane with gravity $[0,~-g,~0]$. Both joints act along or about their own $Z$ axis. `RT_Rail_Align` rotates $+90°$ about $Y$, so the prismatic joint moves the cart along world $+X$. `RT_Revolute_Align` rotates $-90°$ about $Y$, undoing that rotation, so the revolute joint swings about world $+Z$. Positive $x$ and positive $\theta$ in the model therefore match the sign convention above. Cart force enters through a Simulink-PS converter; cart position, cart velocity, load angle, and load position leave through PS-Simulink converters. A very light cylindrical rod is included only for animation; the ODE neglects it.

### Solver settings
- **Simscape Multibody**: `ode15s`, relative tolerance $10^{-6}$, absolute tolerance $10^{-9}$, max step 0.01 s
- **ODE reference**: `ode45`, relative tolerance $10^{-9}$, absolute tolerance $10^{-12}$

The absolute tolerance matters here. $\theta$ is solved in radians and stays around 0.1 rad, so the relative tolerance alone allows almost no error and the absolute tolerance sets the step size. With the default $10^{-3}$ the Multibody model drifts by about 1° from the ODE over 40 s. The 0.01 s max step keeps the logged signals and the animation smooth.

### Running the simulation
Run `run_step_response.m`. It:
- simulates both plants and writes the Multibody time series to `crane_step.csv`
- prints the largest Simscape vs ODE difference in $x$, $\dot{x}$, and $\theta$
- plots force, cart velocity, and load angle with Simscape as a solid line and the ODE as a dashed line
- plots force, cart position, and load angle from the Multibody model alone
- exports both figures to `images/` (`simscape_vs_ode.png`, `pulse_response.png`)

## Results and Performance

### Plant check
Over 40 s, the largest difference between the Multibody model and the ODE is:
- **Cart position**: $7.6 \times 10^{-5}$ m
- **Cart velocity**: $5.3 \times 10^{-5}$ m/s
- **Load angle**: 0.003°

The Multibody model also carries the 1 g visualization rod, which the ODE leaves out.

### Pulse response
- **While pushed**: the load lags behind the cart and reaches $-6.0°$ at 1.1 s
- **At release** ($t = 3$ s): the cart is at 0.97 m/s
- **After release**: friction stops the cart at 3.0 m, while the load swings forward to $+4.5°$ at 4.5 s
- **Residual sway**: the load is still swinging by $\pm 0.26°$ between 35 and 40 s

### Key Observations
- **Sway period**: about 2.6 s, shorter than the 2.84 s of a pendulum on a fixed pivot of the same length. With the cart free to move, the linearized frequency is $\omega = \sqrt{(g/L)(1 + m/M)}$.
- **Sway damping**: damping ratio 0.034 from the linearized model. About 90% of it comes through the cart friction $b$: with $c = 0$ the damping ratio is 0.031, with $b = 0$ it is 0.003.

## Files
- **`crane_params.m`**: plant, pulse, and visualization parameters
- **`crane_reference_ode.m`**: nonlinear ODE plant solved with `ode45`
- **`crane_plant.slx`**: Simscape Multibody plant, shared by the open-loop and PD models
- **`crane_open_loop.slx`**: open-loop force pulse on the plant
- **`run_step_response.m`**: runs Multibody + ODE, writes `crane_step.csv`, prints the largest difference, plots and exports both figures to `images/`

---

# Part 2 – PD on Cart Position

## Summary
This part closes the first loop on the crane: a PD on cart position that moves the load 3 m. The gains come from a grid search in MATLAB on the nonlinear ODE, and the result is confirmed on the Simscape Multibody plant from Part 1. The same gains are then tested with a longer rope.

## Project Overview
The controller only measures the cart: its position and its velocity. There is no sensor on the load, so the controller cannot see the sway. The requirement is on the load, and the gains have to be chosen with the sway in mind.

`crane_pd.slx` and `crane_open_loop.slx` both reference `crane_plant.slx`, so the physics is the same in both cases. Only the parameters differ. Cart friction drops from 10 to 1 N·s/m, because viscous friction does the same job as the derivative gain: with 10 N·s/m, the friction was doing part of the controller's work.

### Key Features
- **Shared plant**: one Multibody file for the open-loop and PD models
- **Specification on the load**: overshoot and settling time of the load, not of the cart
- **Grid search on the ODE**: gains found on the fast model, confirmed on the Multibody model
- **Robustness test**: same gains with a 3 m rope

## PD Design

### Requirements
- **Move**: 3 m
- **Safety**: load overshoot below 10 cm
- **Speed**: shortest time for the load to stay within ±10 cm of the target
- **Force**: no limit

### Control law

$$
F = K_p~(x_{\mathrm{ref}} - x) - K_d~\dot{x}
$$

Where:
- $x_{\mathrm{ref}}$: target cart position (step of 3 m at $t = 0$)
- $K_p$: proportional gain
- $K_d$: derivative gain, on the measured cart velocity, so the step in $x_{\mathrm{ref}}$ causes no derivative kick

The load position is $x_{\mathrm{load}} = x + L\sin\theta$.

Substituting $F$ in the cart equation, $b$ and $K_d$ only appear as the sum $b + K_d$. Lower friction does not change the best achievable response: the controller has to provide the damping instead.

### Grid search
`search_pd_gains.m` simulates the 3 m move for each pair of gains, discards the pairs with more than 10 cm of load overshoot, and keeps the fastest. A coarse grid covers $K_p$ from 1 to 15 N/m and $K_d$ from 0 to 40 N·s/m, then a finer grid refines around the best point.

The script also exports `images/pd_grid_search.png`, a map of the settling time over both grids, with the pairs above the overshoot limit in grey. The settling time comes in bands: it jumps by 2 to 3 s from one to the next, because each band is one more sway swing (period 2.6 s) that dips more than 10 cm below the target. The fastest band runs along the overshoot limit.

The fastest pair, $K_p = 4.6$ and $K_d = 11.5$, settles in 6.78 s but sits right on the 10 cm limit. The gains used are backed off slightly for margin.

### Controller Parameters
- **Proportional gain $K_p$**: 4.7 N/m
- **Derivative gain $K_d$**: 12 N·s/m
- **Cart friction $b$**: 1 N·s/m (all other plant parameters as in Part 1)

## Running the PD case
Run `run_pd_response.m`. It:
- simulates `crane_pd.slx` with a 2 m and a 3 m rope, using the same gains
- prints load overshoot, settling time, peak force, and the largest load position difference from the ODE
- exports three figures to `images/`: `pd_response.png` (both ropes, all signals), `pd_nominal.png` (2 m rope only), `pd_rope_comparison.png` (load position, both ropes)

## Results and Performance

| Rope | Load overshoot | Load stays within ±10 cm after | Peak force |
|---|---|---|---|
| 2 m (nominal) | 8.1 cm | 6.9 s | 14.1 N |
| 3 m, same gains | 13.6 cm | 9.9 s | 14.1 N |

The Multibody and ODE load positions agree within 0.2 mm in both runs.

### Key Observations
- **Nominal rope**: the requirements are met
- **Longer rope**: the loop stays stable, but the overshoot is above the 10 cm limit. The sway period goes from 2.6 s to 3.2 s, and the gains were tuned for the shorter one
- **The cart does not show the problem**: between the two ropes the cart position differs by at most 5.2 cm, the load position by up to 27.6 cm

### Limits
- Friction is viscous only. With dry friction, a PD without integral action can stop short of the target
- No force limit, actuator dynamics, sensor noise, or delay
- The gains were tuned for one rope length. Whether another PD meets the requirements with both ropes was not tested

## Files
- **`crane_pd_params.m`**: loads `crane_params.m`, then sets the cart friction, the move, and the gains
- **`crane_pd.slx`**: PD loop around `crane_plant.slx`
- **`search_pd_gains.m`**: grid search on the ODE, plots the settling time map
- **`run_pd_response.m`**: runs both ropes, compares with the ODE, plots and exports the figures to `images/`
- **`crane_load_metrics.m`**: load overshoot and settling time

## Author
This project is developed by Simone Bertoni. Learn more about my work on my personal website - [Simone Bertoni - Control Lab](https://simonebertonilab.com/).

## Contact
For further communication, connect with me on [LinkedIn](https://www.linkedin.com/in/simone-bertoni-control-eng/).
