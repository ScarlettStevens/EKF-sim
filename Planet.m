classdef Planet < handle
    % Base planet/environment model.
    properties
        paramDefs
        params = []
        estimatedParams = []
        estimatedParamCovar = []
        estimatedParamIdxs = []
    end
    properties (SetAccess = private)
        nParams = 0
        nEstimatedParams = 0
    end
    methods
        function self = Planet()
            self.paramDefs.rho0 = ParamDef(1.225);
            self.paramDefs.a0 = ParamDef(340.294);
            self.paramDefs.g = ParamDef(9.80665);
            self.update();
        end
        function update(self)
            self.params = [self.paramDefs.rho0.value; self.paramDefs.a0.value; self.paramDefs.g.value];
            self.nParams = length(self.params);
            self.estimatedParams = [];
            self.estimatedParamCovar = [];
            self.estimatedParamIdxs = [];
            self.nEstimatedParams = 0;
        end
        function g = computeGravity(self)
            g = self.paramDefs.g.value;
        end
        function [rho, a] = computeAtmosphere(self, h)
            rho0 = self.paramDefs.rho0.value;
            a = self.paramDefs.a0.value;
            H = 8500;
            rho = rho0 * exp(-max(h,0)/H);
        end
        function [vWindx, vWindy] = computeWind(~, ~)
            vWindx = 0; vWindy = 0;
        end
    end
end
