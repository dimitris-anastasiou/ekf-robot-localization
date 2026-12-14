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
python -m pytest ekf_localization/test/unit
python -m pytest ekf_localization/test/unit -k sequential
python -m pytest ekf_localization/test/unit --collect-only
```

Inspect `--setup-show` for fixture setup and `-ra` for skips. An empty selection fails collection. The standalone suite runs only unit tests. Add `-ra --setup-show` to the run to inspect fixtures.

| Test file | Checks |
| --- | --- |
| `unit/test_correction.py` | Sequential updates, rejected observations and gating |
| `unit/test_prediction.py` | Motion, derivatives and covariance propagation |
| `unit/test_configuration.py` | Invalid noise and filter settings |


---



## Coverage

From the same shell, measure statements and branches in the installed `ekf.py` and `models.py` modules. The filter excludes the ROS adapter, tests and generated files.

```bash
coverage run --branch --include="*/ekf_localization/ekf.py,*/ekf_localization/models.py" -m pytest ekf_localization/test/unit
coverage report -m
coverage html
python -m webbrowser "file://$PWD/htmlcov/index.html"
```


---



> ## IMPORTANT NOTES
>
> The numerical regressions check the model and its derivatives. ROS transport and field accuracy require separate validation.
