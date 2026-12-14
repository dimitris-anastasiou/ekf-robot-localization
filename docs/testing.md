# Standalone tests

Check the [Python API](standalone.md) and [equations](architecture.md) without ROS. See [ROS testing](ros2-testing.md) for message transport.

[Run](#run) · [Coverage](#coverage)

## Run

From the repository root in the [standalone environment](standalone.md#installation), reinstall after source changes.

```bash
python -m pip install ./ekf_localization pytest coverage ruff
ruff check .
ruff format --check .
python -m pytest ekf_localization/test/test_core.py
python -m pytest ekf_localization/test/test_core.py -k sequential
python -m pytest ekf_localization/test/test_core.py --collect-only
```

| Test file | Checks |
| --- | --- |
| test_core.py | Closed-form motion, finite-difference Jacobians, invalid inputs, bearing wrap, outlier gating, covariance stability and analytical sequential posterior |

## Coverage

From the same shell, measure statements and branches in the two numerical modules.

```bash
coverage run --branch --include="*/ekf_localization/ekf.py,*/ekf_localization/models.py" -m pytest ekf_localization/test/test_core.py
coverage report -m --fail-under=95
coverage html
python -m webbrowser "file://$PWD/htmlcov/index.html"
```

> **Important** — The 95% CI threshold applies to the numerical core. Passing tests establish specific numerical properties, not field accuracy.
