%% XYZ Cascade PID Controller - CoppeliaSim quadrotor
% Outer loop: position error -> desired tilt (via a/g small-angle mapping).
% Inner loop: rotation-matrix attitude error -> body-rate setpoint -> torque.
% Yaw tracks a ramped heading setpoint through that same loop, rate-damped.
% All tuning lives in Cfg; test conditions in TstCfg.

%% Workspace setup
clc
clear all
close all
addpath("Api");
addpath("Functions");
addpath("Classes");

%% Connect to CoppeliaSim
[retStatus, sim, clientID] = initializeComm();

% Reload the scene so every run starts from an identical clean state.
scenePath = sim.getStringParam(sim.stringparam_scene_path_and_name);
sim.loadScene(scenePath);
pause(0.5);

sim.setFloatParam(sim.floatparam_simulation_time_step, 0.005);

% Stepping mode + real-time pacing (factor = 1): MATLAB drives each sim tick.
sim.setStepping(true);
sim.startSimulation();

% Slowness parameter
slowness = 1;
sim.setInt32Param(36, slowness);
disp(sim.getInt32Param(36))

%% Main
if (retStatus == 0)

    % Object handles
    [returnCode, quad]    = getObjectReference(sim, clientID, 'Quadricopter');
    [returnCode, quadPos] = getObjectPosition(sim, clientID, quad, 1);
    [returnCode, quadOri] = getObjectOrientation(sim, quad);
    [returnCode, quadVel] = getObjectVelocity(sim, quad);

    rotorHandle = cell(1, 4);
    for i = 1:4
        rotorHandle{i} = sim.getScriptHandle(['/Quadricopter/Quadricopter_propeller_respondable', num2str(i)]);
    end

    %% Load configuration into locals
    % Copied from Cfg once, before the loop, to avoid per-iteration property
    % lookups. To change any value, edit Cfg.m / TstCfg.m - never here.

    % Physical constants + mixer
    m     = Cfg.m;
    g     = Cfg.g;
    iX    = Cfg.iX;
    iY    = Cfg.iY;
    iZ    = Cfg.iZ;
    mixer = Cfg.mixer;

    % Simulation
    trialSteps = Cfg.trialSteps;
    delta      = Cfg.delta;

    % Setpoints
    posX_Desired = Cfg.posX_Desired;
    posY_Desired = Cfg.posY_Desired;
    posZ_Desired = Cfg.posZ_Desired;
    velX_Desired = Cfg.velX_Desired;
    velY_Desired = Cfg.velY_Desired;
    velZ_Desired = Cfg.velZ_Desired;
    yaw_Desired  = Cfg.yaw_Desired;

    % Reference shaping (ramp rates)
    posRefRate = Cfg.posRefRate;
    yawSlew    = Cfg.yawSlew;

    % Outer-loop position gains + integral clamps
    posX_P_Gain = Cfg.posX_P_Gain;  posX_I_Gain = Cfg.posX_I_Gain;  posX_D_Gain = Cfg.posX_D_Gain;
    posY_P_Gain = Cfg.posY_P_Gain;  posY_I_Gain = Cfg.posY_I_Gain;  posY_D_Gain = Cfg.posY_D_Gain;
    posZ_P_Gain = Cfg.posZ_P_Gain;  posZ_I_Gain = Cfg.posZ_I_Gain;  posZ_D_Gain = Cfg.posZ_D_Gain;
    clampX = Cfg.clampX;  clampY = Cfg.clampY;  clampZ = Cfg.clampZ;

    % Inner-loop attitude gains
    K_att   = Cfg.K_att;
    K_att_D = Cfg.K_att_D;

    % Axes for gain terms
    att_axes = ["roll" "pitch" "yaw"];
    
    % Display important attitude tuning coefficients
    for i = 1:3
        att_w_nat = sqrt(K_att_D(i)*K_att(i));
        att_damp = K_att_D(i) / (2 * att_w_nat);
        fprintf("Attitude %s coefficients:\n\n zeta = %.2f\n omega_n = %.2f\n\n", att_axes(i), att_damp, att_w_nat);
    end

    % Display important position tuning coefficients
    % Note X and Y gains are symmetric, so we can use one set to calculate
    % both sets of coefficients
    fprintf("Ideal outer loop x/y poles:\n\n");
    t_func_poles = roots([1 posX_D_Gain posX_P_Gain posX_I_Gain]);
    for i = 1:numel(t_func_poles)
        pos_w_nat = abs(t_func_poles(i));
        pos_damp = -real(t_func_poles(i))/pos_w_nat;
        fprintf("p = %7.3f %+7.3fj, wn = %.2f rad/s, zeta = %.2f\n", ...
        real(t_func_poles(i)), imag(t_func_poles(i)), pos_w_nat, pos_damp)
    end

    % Z loop tuning coefficients
    fprintf("Ideal outer loop z poles:\n\n");
    z_t_func_poles = roots([1 posZ_D_Gain posZ_P_Gain posZ_I_Gain]);
    for i = 1:numel(z_t_func_poles)
        pos_w_nat = abs(z_t_func_poles(i));
        pos_damp = -real(z_t_func_poles(i))/pos_w_nat;
        fprintf("p = %7.3f %+7.3fj, wn = %.2f rad/s, zeta = %.2f\n", ...
        real(z_t_func_poles(i)), imag(z_t_func_poles(i)), pos_w_nat, pos_damp)
    end


    % Test conditions
    testDisturbance      = TstCfg.testDisturbance;
    disturbanceSteps     = TstCfg.disturbanceSteps;
    disturbanceForceXYZ  = TstCfg.disturbanceForceXYZ;
    disturbanceTorqueABG = TstCfg.disturbanceTorqueABG;
    stabilityBand        = TstCfg.stabilityBand;
    stabilityDwellSteps  = TstCfg.stabilityDwellSteps;
    stabilityVelThresh   = TstCfg.stabilityVelThresh;

    %% Preallocate logs
    roll           = zeros(1, trialSteps);
    pitch          = zeros(1, trialSteps);
    yaw            = zeros(1, trialSteps);
    posX_Log       = zeros(1, trialSteps);
    posX_Ref       = zeros(1, trialSteps);
    posY_Ref       = zeros(1, trialSteps);
    posY_Log       = zeros(1, trialSteps);
    posZ_Log       = zeros(1, trialSteps);
    posX_Integral  = zeros(1, trialSteps);
    posY_Integral  = zeros(1, trialSteps);
    posZ_Integral  = zeros(1, trialSteps);
    accelX_Desired = zeros(1, trialSteps);
    accelY_Desired = zeros(1, trialSteps);
    pitch_Desired  = zeros(1, trialSteps);
    roll_Desired   = zeros(1, trialSteps);
    tau_X_Log      = zeros(1, trialSteps);
    tau_Y_Log      = zeros(1, trialSteps);
    uZ_Log         = zeros(1, trialSteps);
    v_Min_Log    = zeros(1, trialSteps);
    e_att_Log      = zeros(3, trialSteps);
    wWorld_Log     = zeros(3, trialSteps);

    %% Pre-loop state
    w = ones(4, 1);                 % rotor speeds (rad/s)
    quadRot_prev = eye(3);          % previous body rotation, for finite-diff body rate

    % First-order low-pass on the gyro-derived body rate. alpha from the sample
    % rate and cutoff so the filter tracks the intended bandwidth at any delta.
    bodyRateFilt = zeros(3, 1);
    alphaFilt = 1 - exp(-2*pi*Cfg.frequencyCutoff*delta);

    %% Control loop
    for step = 1:trialSteps

        % Inject the test disturbance over its window
        if testDisturbance && (disturbanceSteps(1) < step) && (step < disturbanceSteps(2))
            sim.addForceAndTorque(quad, disturbanceForceXYZ, disturbanceTorqueABG);
        end

        % Read state
        [returnCode, quadRot]        = getObjectMatrix(sim, quad);
        [returnCode, quadVel]        = getObjectVelocity(sim, quad);
        [returnCode, quadPos]        = getObjectPosition(sim, clientID, quad, 1);
        [returnCode, quadOri]        = getObjectOrientation(sim, quad);
        [returnCode, quadAngularVel] = getObjectAngularVelocity(sim, quad);

        % Euler attitude from the sim's XYZ convention:
        %   1 = alpha = rotation about X = roll
        %   2 = beta  = rotation about Y = pitch
        %   3 = gamma = rotation about Z = yaw
        % These indices are scene-dependent - verify against your own scene.
        roll(step)  = quadOri(1, 1);
        pitch(step) = quadOri(1, 2);
        yaw(step)   = quadOri(1, 3);

        % Body angular rate from the incremental rotation dR = R_prev' * R,
        % read off its skew part. Gyro-native, so it feeds the inner loop
        % directly without a world->body transform.
        if step == 1
            quadRot_prev = quadRot;
        end
        dR = quadRot_prev.' * quadRot;
        bodyAngularVels = [dR(3,2)-dR(2,3); dR(1,3)-dR(3,1); dR(2,1)-dR(1,2)] / (2*delta);
        quadRot_prev = quadRot;

        bodyRateFilt = bodyRateFilt + alphaFilt * (bodyAngularVels - bodyRateFilt);

        % Position state
        posX_Log(step) = quadPos(1, 1);
        posY_Log(step) = quadPos(1, 2);
        posZ_Log(step) = quadPos(1, 3);

        % Position errors - X/Y setpoints ramp so the outer loop chases a
        % reachable target rather than a t=0 step. Z steps directly.
        posX_Ref(step) = min(posX_Desired, posRefRate * step * delta);
        posY_Ref(step) = min(posY_Desired, posRefRate * step * delta);
        posX_Error = posX_Ref(step) - quadPos(1, 1);
        posY_Error = posY_Ref(step) - quadPos(1, 2);
        posZ_Error = posZ_Desired - quadPos(1, 3);

        % Velocity (derivative) errors
        posX_D_Error = velX_Desired - quadVel(1, 1);
        posY_D_Error = velY_Desired - quadVel(1, 2);
        posZ_D_Error = velZ_Desired - quadVel(1, 3);

        % Ramped yaw reference
        yaw_Ref = min(yaw_Desired, yawSlew * step * delta);

        % Integral errors - Riemann sum (dt = delta). The clamp below bounds
        % windup: X/Y accumulation can't demand more than maxWindAngle of tilt,
        % and Z can't over-charge during takeoff.
        if (step == 1)
            posX_Integral(step) = posX_Error * delta;
            posY_Integral(step) = posY_Error * delta;
            posZ_Integral(step) = posZ_Error * delta;
        else
            posX_Integral(step) = posX_Integral(step - 1) + posX_Error * delta;
            posY_Integral(step) = posY_Integral(step - 1) + posY_Error * delta;
            posZ_Integral(step) = posZ_Integral(step - 1) + posZ_Error * delta;
        end

        posX_Integral(step) = max(-clampX, min(clampX, posX_Integral(step)));
        posY_Integral(step) = max(-clampY, min(clampY, posY_Integral(step)));
        posZ_Integral(step) = max(-clampZ, min(clampZ, posZ_Integral(step)));

        % Z control - PID + gravity feedforward, scaled by tilt so vertical
        % thrust holds as the drone leans.
        uZ = posZ_P_Gain * posZ_Error + ...
             posZ_I_Gain * posZ_Integral(step) + ...
             posZ_D_Gain * posZ_D_Error + ...
             (m * g) / (cos(roll(step)) * cos(pitch(step)));

        % Outer loop - position error -> desired acceleration -> desired tilt.
        % Small-angle: tan(theta) = a/g -> theta = atan(a/g).
        accelX_Desired(step) = posX_P_Gain * posX_Error + ...
                               posX_I_Gain * posX_Integral(step) + ...
                               posX_D_Gain * posX_D_Error;

        accelY_Desired(step) = posY_P_Gain * posY_Error + ...
                               posY_I_Gain * posY_Integral(step) + ...
                               posY_D_Gain * posY_D_Error;

        pitch_Desired(step) =  atan2(accelX_Desired(step), g);
        roll_Desired(step)  = -atan2(accelY_Desired(step), g);

        % Desired rotation - build a body frame from the desired thrust
        % direction and heading, avoiding Euler singularities.
        thrust_Desired = [accelX_Desired(step); accelY_Desired(step); g];
        thrust_Desired = thrust_Desired / norm(thrust_Desired);

        desiredHeading = [cos(yaw_Ref); sin(yaw_Ref); 0];
        bodyY_Desired = cross(thrust_Desired, desiredHeading);
        bodyY_Desired = bodyY_Desired / norm(bodyY_Desired);
        bodyX_Desired = cross(bodyY_Desired, thrust_Desired);
        rot_Desired   = [bodyX_Desired, bodyY_Desired, thrust_Desired];

        % Attitude error as the vee of the antisymmetric part (0.5 undoes the
        % double-count of R'R_d - R_d'R).
        attitudeError = 0.5 * (quadRot.' * rot_Desired - rot_Desired.' * quadRot);
        attitudeErrorVect = [attitudeError(3,2); attitudeError(1,3); attitudeError(2,1)];
        e_att_Log(:, step) = attitudeErrorVect;

        % Inner loop - attitude error -> body-rate setpoint -> torque
        angVelDesired  = K_att .* attitudeErrorVect;
        angVel_D_Error = angVelDesired - bodyRateFilt;
        tau = [iX; iY; iZ] .* (K_att_D .* angVel_D_Error);

        % Control allocation - [roll; pitch; thrust; yaw] -> rotor v
        ctrls = [tau(1); tau(2); uZ; tau(3)];
        v = mixer * ctrls;

        % Logs
        tau_X_Log(step)     = tau(1);
        tau_Y_Log(step)     = tau(2);
        uZ_Log(step)        = uZ;
        v_Min_Log(step)   = min(v);
        wWorld_Log(:, step) = quadAngularVel(:);   % world-frame rate, for post-run analysis

        % Rotors can't reverse-thrust: clamp negative v.
        for i = 1:4
            w(i) = max(0, v(i));
        end

        for i = 1:4
            sim.setScriptSimulationParameter(rotorHandle{i}, 'particleVelocity', w(i));
        end

        sim.step();

    end

    % Post-disturbance settling time on the X axis
    [timeSettled, stepSettled] = checkSettled(posX_Log, posX_Desired, ...
                                              disturbanceSteps(2), delta, ...
                                              stabilityBand, stabilityVelThresh, ...
                                              stabilityDwellSteps);

    %% Plots
    t = (1:trialSteps) * delta;

    S.posX_Log = posX_Log;  S.posY_Log = posY_Log;  S.posZ_Log = posZ_Log;
    S.posX_Desired = posX_Ref;  S.posY_Desired = posY_Ref;  S.posZ_Desired = posZ_Desired;
    S.pitch = pitch;  S.roll = roll;  S.yaw = yaw;
    S.pitch_Desired = pitch_Desired;  S.roll_Desired = roll_Desired;  S.yaw_Desired = yaw_Desired;
    S.tau_X_Log = tau_X_Log;  S.tau_Y_Log = tau_Y_Log;  S.uZ_Log = uZ_Log;
    S.accelX_Desired = accelX_Desired;  S.accelY_Desired = accelY_Desired;
    S.posX_Integral = posX_Integral;  S.posY_Integral = posY_Integral;  S.posZ_Integral = posZ_Integral;
    S.v_Min_Log = v_Min_Log;  S.e_att_Log = e_att_Log;
    S.stabilityBand = stabilityBand;  S.delta = delta;
    S.stepSettled = stepSettled;  S.timeSettled = timeSettled;

    plotResults(t, S);

    uninitializeComm(sim, clientID);

else
    disp('Unable to connect to CoppeliaSim')
end
