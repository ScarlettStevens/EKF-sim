classdef ProjectileDynamics < handle
    % Force model and linearization for the 3-DOF projectile.
    properties
        projectile
        planet
        includeParamSTM = false
        computeStateJacobian
    end
    methods
        function self = ProjectileDynamics(projectile, planet)
            self.projectile = projectile;
            self.planet = planet;
            switch Settings.DEFAULT_STATE_JACOBIAN_METHOD
                case "analytic"
                    self.computeStateJacobian = @self.computeAnalyticStateJacobian;
                otherwise
                    self.computeStateJacobian = @self.computeNumericStateJacobian;
            end
        end
        function F = computeGravityForce(self)
            m = self.projectile.params(self.projectile.mIdx);
            F = [0;0;m*self.planet.computeGravity()]; % z positive downward
        end
        function F = computeAeroForce(self, state)
            z = state(3); v = state(4:6);
            S = self.projectile.params(self.projectile.SIdx);
            h = -z;
            [rho,a] = self.planet.computeAtmosphere(h);
            [wx,wy] = self.planet.computeWind(h);
            vRel = [v(1)-wx; v(2)-wy; v(3)];
            V = norm(vRel);
            if V < eps, F = zeros(3,1); return; end
            mach = V/a;
            CD = self.projectile.computeAeroCoeffs(mach);
            F = -0.5*rho*S*CD*V*vRel;
        end
        function dF_dv = computeAeroForcePartials(self, state)
            z = state(3); v = state(4:6);
            S = self.projectile.params(self.projectile.SIdx);
            h = -z;
            [rho,a] = self.planet.computeAtmosphere(h);
            [wx,wy] = self.planet.computeWind(h);
            vRel = [v(1)-wx; v(2)-wy; v(3)];
            V = norm(vRel);
            if V < 1e-12, dF_dv = zeros(3); return; end
            CD = self.projectile.computeAeroCoeffs(V/a);
            k = -0.5*rho*S*CD;
            dF_dv = k * (V*eye(3) + (vRel*vRel')/V);
        end
        function stateDeriv = computeStateDeriv(self, state)
            m = self.projectile.params(self.projectile.mIdx);
            F = self.computeGravityForce() + self.computeAeroForce(state);
            stateDeriv = [state(4:6); F/m];
        end
        function augStateDeriv = computeAugStateDeriv(self, augState)
            n = self.projectile.nStates;
            state = augState(1:n);
            Phi = reshape(augState(n+1:n+n^2), n, n);
            A = self.computeStateJacobian(state);
            augStateDeriv = [self.computeStateDeriv(state); reshape(A*Phi, [], 1)];
        end
        function A = computeAnalyticStateJacobian(self, state)
            n = self.projectile.nStates;
            m = self.projectile.params(self.projectile.mIdx);
            dF_dv = self.computeAeroForcePartials(state);
            A = zeros(n);
            A(1:3,4:6) = eye(3);
            A(4:6,4:6) = dF_dv/m;
        end
        function A = computeNumericStateJacobian(self, state)
            n = self.projectile.nStates; A = zeros(n);
            for i = 1:n
                delta = 1e-5*(1+abs(state(i)));
                xp = state; xm = state;
                xp(i)=xp(i)+delta; xm(i)=xm(i)-delta;
                A(:,i) = (self.computeStateDeriv(xp)-self.computeStateDeriv(xm))/(2*delta);
            end
        end
    end
end
