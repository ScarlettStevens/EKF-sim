classdef Sensor < handle
    % Base class for sensors.
    properties
        ID = 0
        samplePeriod = 0.1
        measNoiseCovar = 1
        projectile
        planet
    end
    properties (SetAccess = protected)
        nMeas = 1
    end
    methods
        function self = Sensor(ID, samplePeriod, measNoiseCovar)
            if nargin >= 1, self.ID = ID; end
            if nargin >= 2, self.samplePeriod = samplePeriod; end
            if nargin >= 3, self.measNoiseCovar = measNoiseCovar; end
        end
        function flag = shouldTakeMeasurement(self, time)
            flag = abs(time/self.samplePeriod - round(time/self.samplePeriod)) < 1e-6;
        end
        function z = takeMeasurement(self, state)
            z = self.computeMeasurement(state) + chol(self.measNoiseCovar,'lower')*randn(self.nMeas,1);
        end
        function H = computeStateJacobian(self, state)
            n=6; H=zeros(self.nMeas,n); h0=self.computeMeasurement(state);
            for i=1:n
                d=1e-6*(1+abs(state(i))); xp=state; xp(i)=xp(i)+d;
                H(:,i)=(self.computeMeasurement(xp)-h0)/d;
            end
        end
    end
    methods (Abstract)
        z = computeMeasurement(self, state)
    end
end
