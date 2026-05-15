classdef Settings
    % Central settings used by the projectile simulation and EKF.
    properties (Constant)
        VALIDATE_FLAG = false
        DEFAULT_HISTORY_LEN = 20000
        DEFAULT_TIME_TOL = 1e-10
        DEFAULT_STEP_PERIOD = 0.01
        DEFAULT_STATE_JACOBIAN_METHOD = "analytic"
    end
end
