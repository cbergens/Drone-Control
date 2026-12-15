classdef Cfg
% Cfg  Single source of truth for the XYZ cascade controller.
%
% Every physical constant, setpoint, gain, and shaping parameter lives here so
% the control loop reads as pure logic with no embedded magic numbers. Access
% as  Cfg.<name>  (e.g. Cfg.delta). Properties are Constant, so a stray
% Cfg.delta = 1 fails loudly rather than silently drifting mid-run.
%
% classdef must live in its own file on the MATLAB path; controller.m adds this
% folder with addpath("Classes").

    properties (Constant)

        %% Physical constants (airframe + sim)
        m   = 0.12;         % mass (kg)
        g   = 9.81;         % gravity (m/s^2)
        kF  = 0.054;         % thrust coeff: F = kF * w^2 (N*s^2/rad^2)
        kT  = 0.002;        % reaction-torque coeff (N*m*s^2/rad^2)
        iX  = 1.6326e-03;   % roll inertia (kg*m^2)
        iY  = 1.6326e-03;   % pitch inertia (kg*m^2)
        iZ  = 3.1693e-03;   % yaw inertia (kg*m^2)
        L_X_Pos = 0.0919;   % pitch-arm length, +x rotor (m)
        L_X_Neg = 0.0919;   % pitch-arm length, -x rotor (m)
        L_Y_Pos = 0.0919;   % roll-arm length, +y rotor (m)
        L_Y_Neg = 0.0919;   % roll-arm length, -y rotor (m)

        %% Control allocation
        % Maps control inputs to rotor thrusts. Columns are the four control
        % channels [tau_X (roll), tau_Y (pitch), uZ (thrust), uWz (yaw)];
        % rows are rotors 1..4 (1 front-left CW, 2 back-left CCW, 3 back-right
        % CW, 4 front-right CCW). The controller solves the inverse: given a
        % desired [roll; pitch; thrust; yaw] it needs per-rotor wSq.
        controlAllocation = [ Cfg.kF*Cfg.L_Y_Pos,  Cfg.kF*Cfg.L_Y_Pos, -Cfg.kF*Cfg.L_Y_Neg, -Cfg.kF*Cfg.L_Y_Neg;   % roll
                             -Cfg.kF*Cfg.L_X_Pos,  Cfg.kF*Cfg.L_X_Neg,  Cfg.kF*Cfg.L_X_Neg, -Cfg.kF*Cfg.L_X_Pos;   % pitch
                              Cfg.kF,              Cfg.kF,              Cfg.kF,              Cfg.kF;                % thrust
                             -Cfg.kT,              Cfg.kT,             -Cfg.kT,              Cfg.kT ];              % yaw

        mixer = inv(Cfg.controlAllocation);   % control inputs -> rotor wSq

        %% Simulation
        trialSteps = 2000;   % control-loop iterations per run
        delta      = 0.005;  % timestep (s) -> 200 Hz control rate

        %% Setpoints (m, m/s, rad)
        posX_Desired = 2.5;
        posY_Desired = 2.5;
        posZ_Desired = 1.0;
        velX_Desired = 0;    % steady-state velocity = position-loop D setpoint
        velY_Desired = 0;
        velZ_Desired = 0;
        yaw_Desired  = 1.3;

        %% Reference shaping
        % Setpoints are ramped, not stepped, so the outer loop chases a
        % reachable target instead of commanding an instant lurch on t=0.
        posRefRate = 30;   % position ramp rate (m/s)
        yawSlew    = 1;    % yaw ramp rate (rad/s)

        %% Outer loop: position PID (error -> desired tilt / thrust)
        posX_P_Gain = 4.84;
        posX_I_Gain = 1.2;
        posX_D_Gain = 3.1;

        posY_P_Gain = 4.84;
        posY_I_Gain = 1.2;
        posY_D_Gain = 3.1;

        posZ_P_Gain = 10.7;   % altitude hold (+ gravity feedforward in loop)
        posZ_I_Gain = 3.6;
        posZ_D_Gain = 4.6;
        clampZ      = 0.1;     % Z integral clamp (m*s) - prevents takeoff windup

        % X/Y integral clamps cap the integral's tilt authority at maxWindAngle,
        % so accumulated wind trim can never demand more than that much lean.
        maxWindAngleX = 0.1;   % max integral-driven tilt (rad)
        maxWindAngleY = 0.1;
        clampX = Cfg.maxWindAngleX / Cfg.posX_I_Gain;   % integral tilt cap = maxWindAngle / I_Gain
        clampY = Cfg.maxWindAngleY / Cfg.posY_I_Gain;

        %% Inner loop: attitude PD (rotation-matrix error -> body torque)
        % Applied per-axis [roll; pitch; yaw]. K_att maps attitude error to a
        % desired body rate; K_att_D damps the rate error into torque.
        K_att   = [7.145; 7.145; 2.8];
        K_att_D = [14; 14; 9];

        %% Body-rate filter
        frequencyCutoff = 20;   % low-pass cutoff for gyro-derived body rates (Hz)

    end

end
