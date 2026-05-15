classdef Estimator < handle
    % Base estimator class. EKF subclass uses the same projectile/sensor model plumbing.
    properties
        projectileModelDynamics
        projectileModel
        planetModel
        integrator
        propagator
        sensorModelArray
        sensorModelIDs
        sensorModelMap
    end
    methods
        function self = Estimator(projectileModelDynamics, sensorModelArray, integrator)
            self.projectileModelDynamics = projectileModelDynamics;
            self.projectileModel = projectileModelDynamics.projectile;
            self.planetModel = projectileModelDynamics.planet;
            if nargin >= 3, self.integrator = integrator; else, self.integrator = Integrator(); end
            self.propagator = Propagator(self.projectileModelDynamics, self.integrator);
            self.sensorModelArray = sensorModelArray;
            self.sensorModelIDs = zeros(length(sensorModelArray),1);
            self.sensorModelMap = containers.Map('KeyType','double','ValueType','any');
            for i=1:length(sensorModelArray)
                sensorModelArray{i}.projectile = self.projectileModel;
                sensorModelArray{i}.planet = self.planetModel;
                self.sensorModelIDs(i)=sensorModelArray{i}.ID;
                self.sensorModelMap(sensorModelArray{i}.ID)=sensorModelArray{i};
            end
        end
    end
    methods (Abstract)
        output = solve(self, measHistory)
    end
end
