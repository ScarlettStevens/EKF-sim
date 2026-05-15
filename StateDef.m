classdef StateDef < handle
    % Holds an epoch state and covariance.
    properties
        time = 0
        state = zeros(6,1)
        covar = eye(6)
    end
    methods
        function self = StateDef(time, state, covar)
            if nargin >= 1, self.time = time; end
            if nargin >= 2, self.state = state; end
            if nargin >= 3, self.covar = covar; end
        end
    end
end
