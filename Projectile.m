classdef Projectile < handle
    % 3-DOF point-mass projectile model: [x;y;z;vx;vy;vz].
    properties
        stateDef
        paramDefs
        time = 0
        state = zeros(6,1)
        stateCovar = eye(6)
        params = []
        estimatedParams = []
        estimatedParamCovar = []
        estimatedParamIdxs = []
        aeroModel = "constant"
    end
    properties (SetAccess = private)
        nParams = 0
        nEstimatedParams = 0
        mIdx = 1
        SIdx = 2
        CDIdx = 3
        computeAeroCoeffs
    end
    properties (Constant)
        nStates = 6
        xIdx = 1; yIdx = 2; zIdx = 3
        vxIdx = 4; vyIdx = 5; vzIdx = 6
        DEFAULT_M = 0.145
        DEFAULT_S = 0.004417865
        DEFAULT_CD = 0.15
        DEFAULT_CD_TABLE_X = [0; 1]
        DEFAULT_CD_TABLE_Y = [0.15; 0.15]
        VALID_AERO_MODELS = ["constant", "table"]
    end
    methods
        function self = Projectile(aeroModel)
            if nargin >= 1, self.aeroModel = string(aeroModel); end
            self.stateDef = StateDef();
            self.paramDefs.m = ParamDef(self.DEFAULT_M);
            self.paramDefs.S = ParamDef(self.DEFAULT_S);
            if self.aeroModel == "table"
                self.paramDefs.CD = ParamTableDef(self.DEFAULT_CD_TABLE_X, self.DEFAULT_CD_TABLE_Y);
            else
                self.paramDefs.CD = ParamDef(self.DEFAULT_CD);
            end
            self.update();
        end
        function update(self)
            self.time = self.stateDef.time;
            self.state = self.stateDef.state;
            self.stateCovar = self.stateDef.covar;
            self.updateParams();
            self.updateEstimatedParams();
            switch self.aeroModel
                case "constant"
                    self.computeAeroCoeffs = @self.constantAeroModel;
                case "table"
                    self.computeAeroCoeffs = @self.tableAeroModel;
                otherwise
                    error("Invalid aerodynamics model.")
            end
        end
        function updateParams(self)
            self.params = [];
            self.mIdx = length(self.params)+1; self.params(end+1,1)=self.paramDefs.m.value;
            self.SIdx = length(self.params)+1; self.params(end+1,1)=self.paramDefs.S.value;
            if self.aeroModel == "table"
                self.CDIdx = length(self.params)+1; self.params = [self.params; self.paramDefs.CD.yValues];
            else
                self.CDIdx = length(self.params)+1; self.params(end+1,1)=self.paramDefs.CD.value;
            end
            self.nParams = length(self.params);
        end
        function updateEstimatedParams(self)
            % EKF version is state-only by default; keep fields for structural compatibility.
            self.estimatedParams = [];
            self.estimatedParamCovar = [];
            self.estimatedParamIdxs = [];
            self.nEstimatedParams = 0;
        end
        function CD = constantAeroModel(self, ~)
            CD = self.params(self.CDIdx);
        end
        function CD = tableAeroModel(self, mach)
            CD = interp1(self.DEFAULT_CD_TABLE_X, self.params(self.CDIdx:end), mach, 'linear', 'extrap');
        end
    end
end
