function [returnCode, obj_pos] = getObjectPosition(sim, clientID, obj, firstCall)
    % getObjectPosition  World-frame position [x y z] of obj (m).
    % returnCode 1 = ok, 0 = read failed.

    obj_pos=nan(1,3);
    try
        obj_pos = sim.getObjectPosition(obj);
        obj_pos = cellfun(@double, obj_pos); % Convert each cell content to double
        returnCode = 1;
    catch
        returnCode = 0;
    end
 

end

