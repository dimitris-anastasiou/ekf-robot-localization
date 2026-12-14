# ROS 2 tests

Check the [ROS interface](ros2.md) alongside the [numerical tests](testing.md). See [architecture](architecture.md) for state conventions.

[Run](#run) · [Coverage](#coverage)

## Run

After the [Jazzy build](../README.md#build-and-run), use a shell with no active virtual environment and an unused ROS domain. No robot or simulator is required.

```bash
cd ~/ekf_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=47
sudo apt-get install -y python3-pytest python3-coverage
python3 -m pytest -v src/ekf-robot-localization/ekf_localization/test
python3 -m pytest src/ekf-robot-localization/ekf_localization/test/test_node.py -k launch
python3 -m pytest src/ekf-robot-localization/ekf_localization/test --collect-only
```

| Test file | Checks |
| --- | --- |
| test_core.py | Standalone numerical regressions against the installed library |
| test_node.py | DDS discovery, generated messages, timing, pose covariance, TF, namespaces, remapping and launch with custom YAML |

## Coverage

In the same sourced workspace, collect Python coverage in the pytest process.

```bash
python3 -m coverage run --branch --include="*/ekf_localization/ekf.py,*/ekf_localization/models.py,*/ekf_localization/estimator_node.py" -m pytest -v src/ekf-robot-localization/ekf_localization/test
python3 -m coverage report -m
python3 -m coverage html
python3 -m webbrowser "file://$PWD/htmlcov/index.html"
```

> **Important** — The separately launched estimator is verified through topic traffic. Its subprocess is outside this coverage report. An empty selection or discovery timeout is not a passing run.
