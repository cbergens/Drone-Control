function [returnCode, obj_vel] = getObjectVelocity(sim, obj)
    % getObjectVelocity  World-frame linear velocity [x y z] of obj (m/s).
    % returnCode 1 = ok, 0 = read failed.

    obj_vel=nan(1,3);
    try
        obj_vel = sim.getObjectVelocity(obj);
        obj_vel = cellfun(@double, obj_vel); % Convert each cell content to double
        returnCode = 1;
    catch
        returnCode = 0;
    end
 

end

