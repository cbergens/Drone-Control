# Charles' UAV Control Portfolio

A public collection of my ongoing UAV control projects.

## MATLAB

### [Cascade PID Quadrotor Controller](CascadePidControllerMatlab/README.md)

A cascaded PID flight controller for a quadrotor in CoppeliaSim: 3-D position
tracking with heading hold and disturbance recovery. The writeup walks through
the bugs that only surfaced against real simulated dynamics 
 a yaw drift traced
to a sensor timestep mismatch, rotor saturation from a hand-built mixer, and
spiral oscillations tamed by path following.
