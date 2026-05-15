classdef SqrtSequentialEstimator < ExtendedKalmanEstimator
    % Compatibility wrapper for the original repo's square-root sequential option.
    methods
        function self = SqrtSequentialEstimator(varargin)
            self@ExtendedKalmanEstimator(varargin{:});
        end
    end
end
