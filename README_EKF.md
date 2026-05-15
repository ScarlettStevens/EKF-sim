# simple-projectile-sim EKF structured version

This folder keeps the original repo's class-based structure and file responsibilities, but the estimation path has been changed to use an Extended Kalman Filter.

## What changed

- Added `ExtendedKalmanEstimator.m` as the main estimator.
- Updated `exampleNoParams.m` to instantiate `ExtendedKalmanEstimator`.
- Kept `BatchEstimator.m`, `SequentialEstimator.m`, and `SqrtSequentialEstimator.m` as compatibility wrappers so older example calls still have corresponding files.
- Kept the original model split: projectile definition, planet/environment, dynamics, propagator, sensors, integrator, estimator, utilities, and examples.

## Run

Open MATLAB in this folder and run:

```matlab
exampleNoParams
```

## Notes

The EKF estimates the 6-state point-mass vector:

```matlab
[x; y; z; vx; vy; vz]
```

It does not estimate drag coefficient, mass, or atmosphere parameters unless you extend the state vector.
