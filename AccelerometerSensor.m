classdef AccelerometerSensor < Sensor
    % Measures model acceleration [ax;ay;az]. Useful as a simulated accelerometer.
    methods
        function self = AccelerometerSensor(ID, samplePeriod, measNoiseCovar)
            self@Sensor(ID, samplePeriod, measNoiseCovar); self.nMeas = 3;
        end
        function z = computeMeasurement(self, state)
            if isempty(self.projectile) || isempty(self.planet)
                error("AccelerometerSensor needs projectile and planet handles from Estimator.")
            end
            dyn = ProjectileDynamics(self.projectile, self.planet);
            dx = dyn.computeStateDeriv(state);
            z = dx(4:6);
        end
    end
end
