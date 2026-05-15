classdef ExtendedKalmanEstimator < Estimator
    % ExtendedKalmanEstimator
    %
    % Online EKF version of the simple-projectile-sim estimator.
    % It estimates the current 6-state projectile vector [x;y;z;vx;vy;vz]
    % by repeatedly doing:
    %   1) time update: propagate state and covariance to the next measurement time
    %   2) measurement update: correct the state using the active sensor model
    %
    % This is intentionally state-only. It does not estimate projectile/planet
    % parameters the way BatchEstimator/SequentialEstimator can.

    properties
        % Continuous/discrete process noise tuning matrix.
        % If scaleProcessNoiseWithDt is true, Q_i = processNoiseCovar * dt.
        processNoiseCovar

        % Joseph-form covariance update is more numerically stable:
        % P = (I-KH)P(I-KH)' + KRK'
        useJosephForm = true

        % Treat processNoiseCovar as a per-second covariance when true.
        scaleProcessNoiseWithDt = true
    end

    methods
        % Constructor ==========================================================================
        function self = ExtendedKalmanEstimator(varargin)
            self = self@Estimator(varargin{:});

            nStates = self.projectileModel.nStates;

            % Default Q values chosen to be small. Tune these for your sensor quality and model
            % mismatch. Larger values make the filter trust measurements more.
            self.processNoiseCovar = diag([1e-4; 1e-4; 1e-4; 1e-2; 1e-2; 1e-2] .^ 2);

            if nStates ~= 6
                warning("ExtendedKalmanEstimator was written for the repo's 6-state point-mass model.")
            end
        end

        % Solve method =========================================================================
        function output = solve(self, measHistory)
            % Keep only measurements from sensors included in this estimator.
            measHistory = measHistory(:, ismember(measHistory(1, :), self.sensorModelIDs));
            nSamples = size(measHistory, 2);
            measTimeHistory = measHistory(2, :);
            finalMeasTime = measTimeHistory(end);

            nStates = self.projectileModel.nStates;
            nEstimatedParams = 0; % This EKF version is state-only.

            % Initial/prior estimate.
            xPost = self.projectileModel.state;
            PPost = self.projectileModel.stateCovar;

            if isempty(PPost)
                PPost = eye(nStates);
            end

            fprintf("Running Extended Kalman Filter...\n")
            fprintf("Initial estimated state:\n")
            fprintf("%.4f\t", xPost(:))
            fprintf("\n")

            % ------------------------------------------------------------------------------
            % Store a prior/free-run trajectory and residuals for comparison.
            % ------------------------------------------------------------------------------
            [priorTimeHistory, priorStateHistory] = self.propagator.propagate(finalMeasTime);
            priorMeasResidualHistory = self.computeResidualHistory(measHistory, priorTimeHistory, priorStateHistory);

            output.perIterationData = cell(1, 2);
            output.perIterationData{1}.nomTimeHistory = priorTimeHistory;
            output.perIterationData{1}.nomStateHistory = priorStateHistory;
            output.perIterationData{1}.measResidualHistory = priorMeasResidualHistory;

            % Histories for the EKF-updated states. Store one state per unique measurement time
            % so plotResults can resample a monotonic time vector.
            ekfTimeHistory = zeros(1, nSamples + 1);
            ekfStateHistory = zeros(nStates, nSamples + 1);
            ekfCovarHistory = zeros(nStates ^ 2, nSamples + 1);
            ekfTimeHistory(1) = self.projectileModel.time;
            ekfStateHistory(:, 1) = xPost;
            ekfCovarHistory(:, 1) = PPost(:);
            nEkfHistory = 1;

            measResidualHistory = zeros(size(measHistory));
            measResidualHistory(1, :) = measHistory(1, :);
            measResidualHistory(2, :) = measHistory(2, :);

            currentTime = self.projectileModel.time;
            i = 1;

            while i <= nSamples
                t_i = measTimeHistory(i);
                dt = t_i - currentTime;

                % ----------------------------------------------------------------------
                % EKF predict/time update: propagate x and P to this measurement time.
                % ----------------------------------------------------------------------
                if dt > Settings.DEFAULT_TIME_TOL
                    self.projectileModel.time = currentTime;
                    self.projectileModel.state = xPost;

                    [~, xHist, phiHist] = self.propagator.propagateWithSTM(t_i);
                    xPred = xHist(:, end);
                    Phi = reshape(phiHist(:, end), [nStates, nStates]);

                    Q_i = self.getProcessNoise(dt);
                    PPred = Phi * PPost * Phi' + Q_i;
                else
                    xPred = xPost;
                    PPred = PPost;
                end

                xPost = xPred;
                PPost = PPred;

                % ----------------------------------------------------------------------
                % EKF measurement update(s). There may be several sensors sampled at the
                % exact same time, so update sequentially without re-propagating.
                % ----------------------------------------------------------------------
                while (i <= nSamples) && (abs(measTimeHistory(i) - t_i) <= Settings.DEFAULT_TIME_TOL)
                    sensorID_i = measHistory(1, i);
                    sensorModel_i = self.sensorModelMap(sensorID_i);

                    nMeas = sensorModel_i.nMeas;
                    iMeasEnd = 3 + (nMeas - 1);
                    z_i = measHistory(3:iMeasEnd, i);

                    h_i = sensorModel_i.computeMeasurement(xPost);
                    H_i = sensorModel_i.computeStateJacobian(xPost);
                    R_i = sensorModel_i.measNoiseCovar;

                    residual_i = z_i - h_i;
                    residual_i = self.wrapAngleResidualIfNeeded(sensorModel_i, residual_i);

                    S_i = H_i * PPost * H_i' + R_i;
                    K_i = PPost * H_i' / S_i;

                    xPost = xPost + K_i * residual_i;

                    I = eye(nStates);
                    if self.useJosephForm
                        PPost = (I - K_i * H_i) * PPost * (I - K_i * H_i)' + K_i * R_i * K_i';
                    else
                        PPost = (I - K_i * H_i) * PPost;
                    end

                    % Keep covariance symmetric despite small numerical roundoff.
                    PPost = 0.5 * (PPost + PPost');

                    measResidualHistory(3:iMeasEnd, i) = residual_i;
                    i = i + 1;
                end

                currentTime = t_i;
                nEkfHistory = nEkfHistory + 1;
                ekfTimeHistory(nEkfHistory) = currentTime;
                ekfStateHistory(:, nEkfHistory) = xPost;
                ekfCovarHistory(:, nEkfHistory) = PPost(:);
            end

            ekfTimeHistory((nEkfHistory + 1):end) = [];
            ekfStateHistory(:, (nEkfHistory + 1):end) = [];
            ekfCovarHistory(:, (nEkfHistory + 1):end) = [];

            % Update the model to the final EKF estimate.
            self.projectileModel.time = currentTime;
            self.projectileModel.state = xPost;
            self.projectileModel.stateCovar = PPost;

            % Save EKF output in a shape compatible with the existing plotResults function.
            output.perIterationData{2}.nomTimeHistory = ekfTimeHistory;
            output.perIterationData{2}.nomStateHistory = ekfStateHistory;
            output.perIterationData{2}.measResidualHistory = measResidualHistory;
            output.perIterationData{2}.stateCovarHistory = ekfCovarHistory;

            output.iterations.state0 = [ekfStateHistory(:, 1), ekfStateHistory(:, end)];
            output.iterations.stateCovar0 = [ekfCovarHistory(:, 1), ekfCovarHistory(:, end)];
            output.iterations.params = zeros(nEstimatedParams, 2);
            output.iterations.paramCovar = zeros(nEstimatedParams, 2);
            output.iterations.augState0 = output.iterations.state0;
            output.iterations.augStateCovar0 = output.iterations.stateCovar0;

            fprintf("Final EKF estimated state:\n")
            fprintf("%.4f\t", xPost(:))
            fprintf("\n")
        end
    end

    methods (Access = private)
        function Q_i = getProcessNoise(self, dt)
            if self.scaleProcessNoiseWithDt
                Q_i = self.processNoiseCovar * max(dt, 0);
            else
                Q_i = self.processNoiseCovar;
            end
        end

        function residual = wrapAngleResidualIfNeeded(~, sensorModel, residual)
            % The repo's DirectionSensor returns angular measurements. Wrap angle residuals
            % to [-pi, pi] like the baseball EKF example does for azimuth.
            if isa(sensorModel, "DirectionSensor")
                residual = atan2(sin(residual), cos(residual));
            end
        end

        function measResidualHistory = computeResidualHistory(self, measHistory, timeHistory, stateHistory)
            nSamples = size(measHistory, 2);
            measTimeHistory = measHistory(2, :);
            stateAtMeasTimes = Utils.resampleStateHistory(timeHistory, stateHistory, measTimeHistory);

            measResidualHistory = zeros(size(measHistory));
            measResidualHistory(1, :) = measHistory(1, :);
            measResidualHistory(2, :) = measHistory(2, :);

            for j = 1:nSamples
                sensorID_j = measHistory(1, j);
                sensorModel_j = self.sensorModelMap(sensorID_j);
                nMeas = sensorModel_j.nMeas;
                iMeasEnd = 3 + (nMeas - 1);

                observedMeas_j = measHistory(3:iMeasEnd, j);
                computedMeas_j = sensorModel_j.computeMeasurement(stateAtMeasTimes(:, j));
                residual_j = observedMeas_j - computedMeas_j;
                residual_j = self.wrapAngleResidualIfNeeded(sensorModel_j, residual_j);

                measResidualHistory(3:iMeasEnd, j) = residual_j;
            end
        end
    end
end
