function [returnCode, obj_ref] = getObjectReference(sim, clientID, objectName)
    % getObjectReference  Handle for a scene object by name (leading '/' optional).
    % returnCode 1 = ok, 0 = lookup failed.
    if ~startsWith(objectName, '/')
        objectName = strcat('/', objectName);
    end
    obj_ref = nan;
    try
        obj_ref= sim.getObject(objectName);
        returnCode = 1;
    catch
        returnCode = 0;
    end
    
%     sim.getObject('/Quadricopter')
end

