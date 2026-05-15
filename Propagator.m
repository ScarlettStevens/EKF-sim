classdef Propagator < handle
    % Propagates the projectile with or without sensors/STMs.
    properties
        projectileDynamics
        integrator
    end
    methods
        function self = Propagator(projectileDynamics, integrator)
            self.projectileDynamics = projectileDynamics;
            if nargin >= 2, self.integrator = integrator; else, self.integrator = Integrator(); end
        end
        function [timeHistory, stateHistory] = propagate(self, finalTime)
            self.integrator.computeStateDeriv = @(x) self.projectileDynamics.computeStateDeriv(x);
            n = self.projectileDynamics.projectile.nStates;
            time = self.projectileDynamics.projectile.time;
            state = self.projectileDynamics.projectile.state;
            timeHistory = zeros(1, Settings.DEFAULT_HISTORY_LEN);
            stateHistory = zeros(n, Settings.DEFAULT_HISTORY_LEN);
            k=1; timeHistory(k)=time; stateHistory(:,k)=state;
            while time < finalTime - Settings.DEFAULT_TIME_TOL
                [time,state] = self.integrator.step(time,state);
                k=k+1; timeHistory(k)=time; stateHistory(:,k)=state;
                if time > 5 && state(3) > 0, break; end
            end
            timeHistory = timeHistory(1:k); stateHistory = stateHistory(:,1:k);
        end
        function [timeHistory, stateHistory, stateSTMHistory] = propagateWithSTM(self, finalTime)
            self.integrator.computeStateDeriv = @(x) self.projectileDynamics.computeAugStateDeriv(x);
            n = self.projectileDynamics.projectile.nStates;
            time = self.projectileDynamics.projectile.time;
            state = self.projectileDynamics.projectile.state;
            Phi = eye(n); aug = [state; Phi(:)];
            timeHistory = zeros(1, Settings.DEFAULT_HISTORY_LEN);
            stateHistory = zeros(n, Settings.DEFAULT_HISTORY_LEN);
            stateSTMHistory = zeros(n*n, Settings.DEFAULT_HISTORY_LEN);
            k=1; timeHistory(k)=time; stateHistory(:,k)=state; stateSTMHistory(:,k)=Phi(:);
            while time < finalTime - Settings.DEFAULT_TIME_TOL
                [time,aug] = self.integrator.step(time,aug);
                state = aug(1:n); Phi = aug(n+1:end);
                k=k+1; timeHistory(k)=time; stateHistory(:,k)=state; stateSTMHistory(:,k)=Phi;
                if time > 5 && state(3) > 0, break; end
            end
            timeHistory=timeHistory(1:k); stateHistory=stateHistory(:,1:k); stateSTMHistory=stateSTMHistory(:,1:k);
        end
        function [timeHistory, stateHistory, measHistory] = propagateWithSensors(self, finalTime, sensorArray)
            self.integrator.computeStateDeriv = @(x) self.projectileDynamics.computeStateDeriv(x);
            n = self.projectileDynamics.projectile.nStates;
            time = self.projectileDynamics.projectile.time;
            state = self.projectileDynamics.projectile.state;
            timeHistory = zeros(1, Settings.DEFAULT_HISTORY_LEN);
            stateHistory = zeros(n, Settings.DEFAULT_HISTORY_LEN);
            measHistory = zeros(8, Settings.DEFAULT_HISTORY_LEN);
            k=1; s=0; timeHistory(k)=time; stateHistory(:,k)=state;
            [measHistory,s] = self.sampleSensors(sensorArray,time,state,measHistory,s);
            while time < finalTime - Settings.DEFAULT_TIME_TOL
                [time,state] = self.integrator.step(time,state);
                [measHistory,s] = self.sampleSensors(sensorArray,time,state,measHistory,s);
                k=k+1; timeHistory(k)=time; stateHistory(:,k)=state;
                if time > 5 && state(3) > 0, break; end
            end
            timeHistory=timeHistory(1:k); stateHistory=stateHistory(:,1:k); measHistory=measHistory(:,1:s);
        end
        function [measHistory,s] = sampleSensors(~, sensorArray, time, state, measHistory, s)
            for i=1:length(sensorArray)
                sensor=sensorArray{i};
                if sensor.shouldTakeMeasurement(time)
                    z=sensor.takeMeasurement(state); nMeas=sensor.nMeas;
                    s=s+1; measHistory(1,s)=sensor.ID; measHistory(2,s)=time;
                    measHistory(3:2+nMeas,s)=z;
                end
            end
        end
    end
end
