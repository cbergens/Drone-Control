classdef TstCfg
% TstCfg  Test-harness configuration: disturbance injection and settling
% criteria. Kept separate from Cfg so controller tuning and test conditions
% can vary independently.

    properties (Constant)

        %% Disturbance injection
        testDisturbance      = true;       % apply the disturbance below
        disturbanceSteps     = [1000, 1250]; % [start, end] step indices (~250 ms pulse)
        disturbanceForceXYZ  = [1, 1, 1.5];  % body force (N)
        disturbanceTorqueABG = [-0.1, 0.1, 0];  % body torque (N*m)

        %% Settling criteria (see checkSettled)
        stabilityBand      = 0.05;   % position tolerance band (m)
        stabilityDwellSteps = 200;   % consecutive in-band steps required (~1 osc period)
        stabilityVelThresh = 400;    % velocity gate (m/s) - set high to disable it,
                                     % so settling is judged on band + dwell alone
    end

end
