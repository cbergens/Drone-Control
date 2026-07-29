function [returnCode] = setObjectPosition(sim, clientID, obj, pos)
    % setObjectPosition  Set world-frame position of obj. returnCode 1 = ok, 0 = failed.

    try
        sim.setObjectPosition(obj, pos);
        returnCode = 1;
    catch
        returnCode = 0;
    end
 
    
end
