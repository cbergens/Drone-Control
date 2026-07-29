function [returnCode, obj_rot] = getObjectMatrix(sim, obj)
    % getObjectMatrix  World->body 3x3 rotation of obj from CoppeliaSim.
    % Sim returns a flat 3x4 transform (cells); we drop the translation column
    % and transpose to the body rotation. returnCode 1 = ok, 0 = read failed.

    obj_rot_trans = nan(4, 3);
    try
        obj_rot_trans = sim.getObjectMatrix(obj, -1);
        obj_rot_trans = reshape(cellfun(@double, obj_rot_trans), 4, 3);
        obj_rot = obj_rot_trans(1:3, :).';
        returnCode = 1;
    catch
        returnCode = 0;
    end
end