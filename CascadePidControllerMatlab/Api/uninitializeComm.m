function [returnCode] = uninitializeComm(sim, clientID)
    % uninitializeComm  Stop the CoppeliaSim simulation.

    sim.stopSimulation();
    returnCode = 0;
end

