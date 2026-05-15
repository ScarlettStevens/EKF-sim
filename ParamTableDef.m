classdef ParamTableDef < handle
    % Table parameter definition for drag coefficient vs. Mach.
    properties
        xValues
        yValues
        yCovars
        yIsEstimated
        nValues
    end
    methods
        function self = ParamTableDef(xValues, yValues, yCovars, yIsEstimated)
            self.xValues = xValues(:);
            self.yValues = yValues(:);
            self.nValues = length(self.yValues);
            if nargin < 3, yCovars = zeros(self.nValues,1); end
            if nargin < 4, yIsEstimated = false(self.nValues,1); end
            self.yCovars = yCovars(:);
            self.yIsEstimated = yIsEstimated(:);
        end
    end
end
