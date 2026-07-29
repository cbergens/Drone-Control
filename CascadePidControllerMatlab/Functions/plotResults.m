function plotResults(t, S)
% plotResults  Render the five diagnostic figures for one controller run.
%
% Separated from controller.m so the control loop stays readable and plotting
% can be re-run on saved logs without re-flying. S is a struct packed at the
% end of the run holding every logged signal and the settling result; see the
% assignment block in controller.m for its fields.

    % Position tracking
    figure(1); clf;
    subplot(3,1,1);
    plot(t, S.posX_Log, 'b', t, S.posX_Desired * ones(size(t)), 'r--');
    xline(S.stepSettled * S.delta, 'g--', sprintf('t_s = %.2f s', S.timeSettled));
    yline(S.posX_Desired + S.stabilityBand, 'k:');
    yline(S.posX_Desired - S.stabilityBand, 'k:');
    yline(max(S.posX_Log), 'y--', sprintf('Maximum Displacement: %.2f', max(S.posX_Log)));
    yline(min(S.posX_Log), 'y--', sprintf('Minimum Displacement: %.2f', min(S.posX_Log)));
    ylabel('X (m)'); title('X Position'); legend('Actual','Setpoint'); grid on;
    subplot(3,1,2);
    plot(t, S.posY_Log, 'b', t, S.posY_Desired * ones(size(t)), 'r--');
    ylabel('Y (m)'); title('Y Position'); legend('Actual','Setpoint'); grid on;
    subplot(3,1,3);
    plot(t, S.posZ_Log, 'b', t, S.posZ_Desired * ones(size(t)), 'r--');
    xlabel('Time (s)'); ylabel('Z (m)'); title('Z Position'); legend('Actual','Setpoint'); grid on;
    sgtitle('Position Tracking');

    % Attitude
    figure(2); clf;
    subplot(3,1,1);
    plot(t, S.pitch, 'b', t, S.pitch_Desired, 'r--');
    ylabel('rad'); title('Pitch'); legend('Actual','Desired'); grid on;
    subplot(3,1,2);
    plot(t, S.roll, 'b', t, S.roll_Desired, 'r--');
    ylabel('rad'); title('Roll'); legend('Actual','Desired'); grid on;
    subplot(3,1,3);
    plot(t, S.yaw, 'b', t, S.yaw_Desired * ones(size(t)), 'r--');
    xlabel('Time (s)'); ylabel('rad'); title('Yaw Angle (tracks ramped heading setpoint)'); legend('Actual','Setpoint'); grid on;
    sgtitle('Attitude');

    % Control signals
    figure(3); clf;
    subplot(3,1,1);
    plot(t, S.tau_X_Log, 'b'); ylabel('\tau_X (roll)'); title('\tau_X — roll torque'); grid on;
    subplot(3,1,2);
    plot(t, S.tau_Y_Log, 'b'); ylabel('\tau_Y (pitch)'); title('\tau_Y — pitch torque'); grid on;
    subplot(3,1,3);
    plot(t, S.uZ_Log, 'b'); xlabel('Time (s)'); ylabel('uZ'); title('uZ (thrust)'); grid on;
    sgtitle('Control Signals');

    % Outer loop diagnostics
    figure(4); clf;
    subplot(3,1,1);
    plot(t, S.accelX_Desired, 'b', t, S.accelY_Desired, 'r');
    ylabel('m/s^2'); title('Desired Accelerations'); legend('X','Y'); grid on;
    subplot(3,1,2);
    plot(t, S.posX_Integral, 'b', t, S.posY_Integral, 'r', t, S.posZ_Integral, 'g');
    ylabel('m*s'); title('Position Integrals'); legend('X','Y','Z'); grid on;
    subplot(3,1,3);
    plot(t, S.wSq_Min_Log, 'b'); yline(0, 'r--');
    xlabel('Time (s)'); ylabel('rad^2/s^2'); title('Min Rotor wSq (below 0 = clamped)'); grid on;
    sgtitle('Outer Loop Diagnostics');

    % Attitude error: Euler-difference vs rotation-matrix formulation
    figure(5); clf;
    subplot(3,1,1); plot(t, S.roll_Desired - S.roll, 'b', t, S.e_att_Log(1,:), 'r--');
    title('roll error: Euler vs attError(1)'); legend('Euler','Rotation'); grid on;
    subplot(3,1,2); plot(t, S.pitch_Desired - S.pitch, 'b', t, S.e_att_Log(2,:), 'r--');
    title('pitch error: Euler vs attError(2)'); legend('Euler','Rotation'); grid on;
    subplot(3,1,3); plot(t, -S.yaw, 'b', t, S.e_att_Log(3,:), 'r--');
    title('yaw error: Euler vs attError(3)'); legend('Euler','Rotation'); grid on;
    sgtitle('Attitude Error Cross-check');
end
