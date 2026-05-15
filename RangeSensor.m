classdef RangeSensor < Sensor
    % Measures slant range from the origin.
    methods
        function self = RangeSensor(ID, samplePeriod, measNoiseCovar)
            self@Sensor(ID, samplePeriod, measNoiseCovar); self.nMeas = 1;
        end
        function z = computeMeasurement(~, state)
            z = norm(state(1:3));
        end
        function H = computeStateJacobian(self, state)
            r = norm(state(1:3)); H = zeros(1,6);
            if r > 0, H(1,1:3) = state(1:3)'/r; end
        end
    end
end
