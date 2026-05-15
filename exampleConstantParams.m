clear; clc; close all;

% exampleConstantParams.m
% Same general project structure as the original repo, but the estimator path
% is now an Extended Kalman Filter.

rng(1)
finalTime = 10;
stepPeriod = 0.01;

% Truth model
truthProjectile = Projectile("constant");
truthProjectile.stateDef = StateDef(0, [0; 0; 0; 30; 0; -330], zeros(6));
truthProjectile.update();
truthEarth = Earth();
truthDynamics = ProjectileDynamics(truthProjectile, truthEarth);
truthPropagator = Propagator(truthDynamics, Integrator(stepPeriod));

sensorArray = {
    RangeSensor(1, 0.05, 5^2), ...
    DirectionSensor(2, 0.05, diag([0.002; 0.002].^2)), ...
    AccelerometerSensor(3, 0.05, diag([0.5; 0.5; 0.5].^2))};
for i=1:length(sensorArray)
    sensorArray{i}.projectile = truthProjectile;
    sensorArray{i}.planet = truthEarth;
end

[truthTimeHistory, truthStateHistory, measHistory] = truthPropagator.propagateWithSensors(finalTime, sensorArray);

% Estimator model with imperfect initial state/covariance
estProjectile = Projectile("constant");
estProjectile.stateDef = StateDef(0, [0; 0; 0; 35; 5; -325], diag([1 1 1 20 20 20].^2));
estProjectile.update();
estEarth = Earth();
estDynamics = ProjectileDynamics(estProjectile, estEarth);

sensorModelArray = {
    RangeSensor(1, 0.05, 5^2), ...
    DirectionSensor(2, 0.05, diag([0.002; 0.002].^2)), ...
    AccelerometerSensor(3, 0.05, diag([0.5; 0.5; 0.5].^2))};

estimator = ExtendedKalmanEstimator(estDynamics, sensorModelArray, Integrator(stepPeriod));
estimator.processNoiseCovar = diag([0.01;0.01;0.01;0.5;0.5;0.5].^2);
output = estimator.solve(measHistory);

plotResults(truthTimeHistory, truthStateHistory, output)

function plotResults(truthTimeHistory, truthStateHistory, output)
    ekf = output.perIterationData{2};
    ekfStates = ekf.nomStateHistory;
    ekfTimes = ekf.nomTimeHistory;

    figure('Name','EKF Trajectory','Color','w')
    plot3(truthStateHistory(1,:), truthStateHistory(2,:), -truthStateHistory(3,:), 'k-', 'LineWidth', 2); hold on
    plot3(ekfStates(1,:), ekfStates(2,:), -ekfStates(3,:), 'b--', 'LineWidth', 1.5);
    grid on; xlabel('x (m)'); ylabel('y (m)'); zlabel('altitude (m)')
    title('Projectile EKF Estimate vs Truth')
    legend('Truth','EKF estimate')

    truthInterp = Utils.resampleStateHistory(truthTimeHistory, truthStateHistory, ekfTimes);
    err = ekfStates - truthInterp;
    figure('Name','EKF Position Error','Color','w')
    plot(ekfTimes, err(1:3,:), 'LineWidth', 1.25); grid on
    xlabel('time (s)'); ylabel('position error (m)')
    legend('x','y','z')
    title('EKF Position Error')

    res = ekf.measResidualHistory;
    figure('Name','EKF Measurement Residuals','Color','w')
    plot(res(2,:), res(3,:), 'k.'); grid on
    xlabel('time (s)'); ylabel('first component residual')
    title('Measurement Residual History')
end
