# Cascade PID Quadrotor Controller

A cascaded PID flight controller for a quadrotor in [CoppeliaSim](https://www.coppeliarobotics.com/), written in MATLAB. It tracks a 3-D position setpoint while holding heading, and recovers from in-flight force disturbances. The interesting part isn't the PID math — it's the handful of bugs that only show up once real simulated dynamics push back, and what each one taught me.

<video src="https://github.com/cbergens/Charles-Portfolio/raw/main/CascadePidControllerMatlab/.gitassets/ControllerDemo.mp4" poster="https://github.com/cbergens/Charles-Portfolio/raw/main/CascadePidControllerMatlab/.gitassets/demo-poster.jpg" controls muted playsinline width="100%"></video>

▶ **[Full flight demo](.gitassets/ControllerDemo.mp4)** — takeoff, diagonal setpoint tracking, a 1.3 rad heading change, and recovery from a mid-flight shove. (If the player doesn't load in your viewer, the link opens it.)

Position tracking for that run: X and Y reach the 2.5 m setpoint and settle in about 1.3 s, Z holds 1.0 m, and the impulse near *t* = 3 s damps out within roughly two seconds.

![Position tracking — final path-following run](testReferences/Post_Control_Allocation_Yaw_Control/RunC%20-%20Final%20Path%20Follower/PositionTracking.png)

## Control architecture

Two nested loops running at 200 Hz. The outer loop decides *which way to lean*; the inner loop *makes the airframe lean that way*.

```
position setpoint
      │
      ▼
┌─────────────────────┐   desired tilt        ┌──────────────────────┐   body torque   ┌────────────────┐
│  OUTER  position PID │──(pitch/roll angle)──▶│  INNER  attitude PD  │───(τx,τy,τz)───▶│    control     │──▶ 4× rotor
│  X,Y → tilt, Z → uZ  │                       │  rotation-matrix err  │                 │   allocation   │    speeds
└─────────────────────┘                       └──────────────────────┘                 └────────────────┘
      ▲                                                    ▲                                     │
      └──────────────── quadrotor state (CoppeliaSim) ◀────┴─────────────────────────────────────┘
```

- **Outer loop** turns position error into a desired acceleration, then into a tilt angle via the small-angle relation `θ = atan(a/g)`. Altitude (Z) is a separate PID with gravity feedforward scaled by tilt.
- **Inner loop** builds a *desired rotation matrix* from the thrust direction and heading, compares it to the measured rotation, and drives the resulting attitude error to zero through a body-rate setpoint and torque.
- **Control allocation** maps `[roll, pitch, thrust, yaw]` to four rotor speeds by inverting the airframe's physical thrust/torque matrix.

All tuning lives in [`Classes/Cfg.m`](Classes/Cfg.m); disturbance and settling test conditions in [`Classes/TstCfg.m`](Classes/TstCfg.m). The control loop itself ([`controller.m`](controller.m)) reads as pure logic with no embedded magic numbers.

## What I learned building it

Each of these was a real failure I had to diagnose, not a feature I planned.

### 1. Yaw drift was a timestep mismatch, not a gain problem

The drone kept drifting in yaw, and I chased it as a tuning issue for a while. It wasn't. The actual cause: CoppeliaSim samples its angular-velocity reading and its orientation reading on mismatched timesteps, so the body rate I fed the attitude loop was never quite consistent with the orientation I was correcting.

That inconsistency fed a slow divergence. The plot below is a run before the fix: pitch oscillations grow from about 3 s, roll snaps into full-scale bang-bang saturation, yaw finally breaks off its hold, and the drone loses altitude and hits the floor near 5 s.

![Attitude before the fix — growing oscillation into roll saturation](testReferences/Post_Control_Allocation/3_NewtonsX_NoESO_YawDriftIssue/Attitudes.jpg)

The fix was to stop trusting the sim's angular velocity for control and derive the rate myself by finite-differencing orientation: `dR = R_prevᵀ · R` gives a body-frame incremental rotation whose skew part *is* the angular velocity, self-consistent by construction. The drift and divergence disappeared immediately. **Lesson: when two sensor channels disagree, don't tune around it — make one channel derive from the other.**

### 2. Integral windup needs bounding, not cleverness

The X/Y/Z integrators accumulate steady-state error to trim against a standing disturbance (e.g. wind). Left unbounded, they charge up during a large transient and then overshoot as they discharge. Each integrator is clamped so its contribution can't exceed a set tilt authority (`maxWindAngle`), which bounds the windup while preserving the trim it's there to provide.

### 3. Rotor saturation came from skipping the airframe geometry

My first mixer — the matrix turning control commands into rotor speeds — I wrote by hand. That quietly ignored the airframe geometry: each rotor's moment arm about the center of gravity sets how much roll/pitch torque it actually produces. With the scaling wrong, commands drove the rotors into saturation. The fix was to build the *physical* control-allocation matrix (each rotor's thrust and torque contribution from its position) and invert it — `mixer = inv(controlAllocation)` — so the geometry is accounted for exactly.

### 4. Big initial errors break coupled loops — so follow a path

The last and hardest issue: a disturbance *during* simultaneous yaw and XY motion produced spiral-converging oscillations. The drone always recovered, but a large disturbance meant a large, ugly excursion first. The root cause was commanding the entire position error at `t = 0` — a step the coupled loops can't track cleanly. Ramping the setpoint instead (`posRefRate`, `yawSlew`) turns the maneuver into path following: the controller always chases a nearby, reachable waypoint on the way to the target. That alone tamed the oscillations.

Contrast the same attitude plot after all four fixes: yaw ramps to its 1.3 rad heading and holds flat — no drift — while pitch and roll stay bounded and well-damped through the disturbance.

![Attitude — yaw ramps to 1.3 rad and holds; pitch/roll bounded and well-damped](testReferences/Post_Control_Allocation_Yaw_Control/RunC%20-%20Final%20Path%20Follower/Attitude.png)

## Current state and limits

- **Working:** XYZ position tracking with heading hold. In the demo run, X/Y settle to the 2.5 m setpoint in about 1.3 s ([`Functions/checkSettled.m`](Functions/checkSettled.m)), Z holds 1.0 m, and a mid-flight impulse near *t* = 3 s is rejected within ~2 s.
- **Path following resolved the coupled-axis instability** (lesson 4): ramping the setpoint keeps the controller on a reachable reference, so a shove during simultaneous yaw and XY motion no longer spirals.
- **Yaw** tracks a ramped heading setpoint (`yawSlew` to `yaw_Desired`) through the attitude loop, rate-damped — it holds a fixed heading rather than following a yaw trajectory.
- **Constant disturbance rejection is unmeasured:** under a standing force the response settles to an *offset*, not back to the setpoint, so `checkSettled` correctly reports no settle — a steady-state-error metric is the right tool there.

## Layout

```
controller.m            Top-level run script: connect → loop → plot
Classes/Cfg.m           All controller tuning (single source of truth)
Classes/TstCfg.m        Disturbance + settling-test conditions
Functions/checkSettled.m  Settling-time measurement
Functions/plotResults.m   All diagnostic figures
Api/                    Thin CoppeliaSim remote-API wrappers
testReferences/         Saved result plots, grouped by run
.gitassets/             Flight demo video + poster
```

## Running it

1. Open the scene `Lab5.ttt` in CoppeliaSim and start the remote API server.
2. From MATLAB, run `controller.m`. It reloads the scene for a clean start, flies the run, and renders the diagnostic figures.

Tune by editing `Cfg.m`; change the disturbance or test in `TstCfg.m`.

## Attribution

The CoppeliaSim framework, scene, and the baseline Z-axis and yaw-rate proportional control were provided by **Professor Tae Myung Huh, UC Santa Cruz**. I built the XYZ + yaw cascade controller, the rotation-matrix attitude loop, control allocation, disturbance testing, and path-following on top of that foundation.
