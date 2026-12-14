# Standalone Testing

Check the [Python API](standalone_usage.md) and [equations](../architecture.md) without ROS. See [ROS testing](../testing.md) for message transport.


---



## Table of Contents

- [Setup](#setup)
- [Software Tests](#software-tests)
- [Coverage](#coverage)
- [Important Notes](#important-notes)


---



## Setup

From the repository root in the [standalone environment](standalone_usage.md#installation), reinstall after source changes.

```bash
python -m pip install ./ekf_localization pytest coverage
```


---



## Software Tests

In the same environment, run the suite, select the sequential correction test or list the cases.

```bash
python -m pytest ekf_localization/test/test_core.py
python -m pytest ekf_localization/test/test_core.py -k sequential
python -m pytest ekf_localization/test/test_core.py --collect-only
```

| Test file | Checks |
| --- | --- |
| `test_core.py` | Closed-form motion, finite-difference Jacobians, invalid inputs, bearing wrap, outlier gating, covariance stability and analytical sequential posterior |


---



## Coverage

From the same shell, measure statements and branches in the installed `ekf.py` and `models.py` modules. The filter excludes the ROS adapter, tests and generated files.

```bash
coverage run --branch --include="*/ekf_localization/ekf.py,*/ekf_localization/models.py" -m pytest ekf_localization/test/test_core.py
coverage report -m
coverage html
python -m webbrowser "file://$PWD/htmlcov/index.html"
```


---



> ## IMPORTANT NOTES
>
> The numerical regressions check the model and its derivatives. ROS transport and field accuracy require separate validation.
