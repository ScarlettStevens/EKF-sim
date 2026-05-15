classdef Integrator < handle
    % Fixed-step RK4 integrator.
    properties
        stepPeriod = Settings.DEFAULT_STEP_PERIOD
        computeStateDeriv
    end
    methods
        function self = Integrator(stepPeriod)
            if nargin >= 1, self.stepPeriod = stepPeriod; end
        end
        function [nextTime, nextState] = step(self, time, state)
            h = self.stepPeriod;
            f = self.computeStateDeriv;
            k1 = f(state);
            k2 = f(state + 0.5*h*k1);
            k3 = f(state + 0.5*h*k2);
            k4 = f(state + h*k3);
            nextState = state + h*(k1 + 2*k2 + 2*k3 + k4)/6;
            nextTime = time + h;
        end
    end
end
