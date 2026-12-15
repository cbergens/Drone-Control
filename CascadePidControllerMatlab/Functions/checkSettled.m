function [settledTime, settledStep] = checkSettled(signal, setpoint, distStep, delta, band, velThresh, dwellSteps)
% checkSettled  Settling time of a 1-D response after a disturbance.
%
% Returns the time from distStep until the signal enters a band around setpoint
% AND holds there. The dwell requirement is the point: a lone in-band sample
% during an oscillation is a pass-through, not a settle. All three must hold
% together for dwellSteps in a row:
%   1. inside the band:      |signal - setpoint| < band
%   2. not passing through:  |velocity|          < velThresh
%   3. sustained:            (1) and (2) for dwellSteps consecutive steps
%
% Inputs:  signal (1xN, one axis), setpoint, distStep (clock start), delta (s),
%          band (m), velThresh (m/s), dwellSteps (~1 oscillation period).
% Outputs: settledTime (s, NaN if never), settledStep (entry index, -1 if never).
%
% Measures GUST recovery. Under a CONSTANT disturbance the response settles to an
% offset, the band never closes, and this correctly returns NaN - use a
% steady-state-offset metric there instead.

    % Default to "never settled"; the loop overwrites these only on success.
    settledTime = NaN;
    settledStep = -1;

    % Start of the current unbroken in-band streak (-1 = not in band).
    entryStep = -1;

    for step = distStep : length(signal)

        % Velocity by finite difference; guard the first sample.
        if step > 1
            velocity = (signal(step) - signal(step - 1)) / delta;
        else
            velocity = 0;
        end

        % Symmetric band AND slow - the velocity gate rejects fast pass-throughs.
        inBand = (abs(signal(step) - setpoint) < band) && ...
                 (abs(velocity)                < velThresh);

        if inBand
            if entryStep < 0
                entryStep = step;   % fresh streak begins
            end

            % Held long enough. Report the ENTRY step: it was settled the moment
            % it entered, and the dwell just proved it stayed.
            if (step - entryStep + 1) >= dwellSteps
                settledStep = entryStep;
                settledTime = (entryStep - distStep) * delta;
                return;
            end
        else
            entryStep = -1;   % streak broken
        end

    end
end
