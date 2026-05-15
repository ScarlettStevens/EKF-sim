classdef SequentialEstimator < ExtendedKalmanEstimator
    % Compatibility wrapper for the original repo's sequential estimator option.
    methods
        function self = SequentialEstimator(varargin)
            self@ExtendedKalmanEstimator(varargin{:});
        end
    end
end
