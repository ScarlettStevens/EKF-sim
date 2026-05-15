classdef ParamDef < handle
    % Scalar parameter definition. Kept so Projectile/Planet use the original pattern.
    properties
        value
        covar = 0
        isEstimated = false
    end
    methods
        function self = ParamDef(value, covar, isEstimated)
            if nargin >= 1, self.value = value; end
            if nargin >= 2, self.covar = covar; end
            if nargin >= 3, self.isEstimated = isEstimated; end
        end
    end
end
