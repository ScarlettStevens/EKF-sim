classdef BatchEstimator < ExtendedKalmanEstimator
    % Compatibility wrapper.
    % In this EKF-focused version, BatchEstimator keeps the original filename/API
    % but runs the ExtendedKalmanEstimator so old examples still work.
    methods
        function self = BatchEstimator(varargin)
            self@ExtendedKalmanEstimator(varargin{:});
            warning("BatchEstimator now delegates to the EKF in this modified repo.")
        end
    end
end
