# Standalone Usage

Use NumPy without ROS. See [equations](../architecture.md), [tests](standalone_testing.md) and [ROS usage](../ros2-usage.md).


---



## Table of Contents

- [Installation](#installation)
- [Filter API](#filter-api)
- [Important Notes](#important-notes)


---



## Installation

In a fresh shell without ROS sourced, from the repository root with Python 3.10+ and venv available, run

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install ./ekf_localization
```


---



## Filter API

In the same shell, run a one-second straight prediction and one landmark correction.

```bash
python - <<'PY'
from ekf_localization import ExtendedKalmanFilter

ekf = ExtendedKalmanFilter(gate=5.991)
ekf.predict(linear_velocity=1.0, angular_velocity=0.0, dt=1.0)
accepted = ekf.update(landmark=(5.0, 0.0), measured_range=3.5, measured_bearing=0.0)
print(accepted, ekf.state, ekf.covariance)
PY
```

Expect True and x near 1.457 m. The predicted range was 4 m, so the shorter measurement shifts the estimate toward the point. `state` is a length-three array in x, y, yaw order. `covariance` is a 3×3 matrix in the same order. Use `.copy()` for snapshots.

The constructor accepts `initial_pose`, `initial_variance`, `process_variance_rate`, `measurement_variance` and `gate` with the [same units and defaults as the node](../ros2-usage.md#parameters). Prediction requires forward m/s, yaw rad/s and positive elapsed seconds. Invalid parameters or prediction inputs raise `ValueError`. Call `update` once per matched map point with positive range in metres and base-relative bearing in radians. False means the reading was rejected without changing the state.


---



> ## IMPORTANT NOTES
> Pass `integration="euler"` to `ExtendedKalmanFilter` for the original first-order motion update. The default integrates a constant twist exactly.
>
> The caller owns time ordering, frame conversion and data association. Use one filter per robot.
