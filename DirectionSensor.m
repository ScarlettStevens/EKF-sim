classdef DirectionSensor < Sensor
    % Measures azimuth and elevation from the origin.
    methods
        function self = DirectionSensor(ID, samplePeriod, measNoiseCovar)
            self@Sensor(ID, samplePeriod, measNoiseCovar); self.nMeas = 2;
        end
        function z = computeMeasurement(~, state)
            x=state(1); y=state(2); zpos=state(3);
            rho = hypot(x,y);
            az = atan2(y,x);
            el = atan2(-zpos,rho);
            z = [az; el];
        end
        function H = computeStateJacobian(~, state)
            x=state(1); y=state(2); zpos=state(3);
            rho2=x^2+y^2; rho=sqrt(rho2); r2=rho2+zpos^2;
            H=zeros(2,6);
            if rho2 > 1e-12
                H(1,1:3)=[-y/rho2, x/rho2, 0];
            end
            if rho > 1e-12 && r2 > 1e-12
                H(2,1:3)=[x*zpos/(r2*rho), y*zpos/(r2*rho), -rho/r2];
            end
        end
    end
end
