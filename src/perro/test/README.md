# test/ — package tests

Run from the workspace after sourcing ROS 2 (pytest needs the package on
`PYTHONPATH`, which `colcon test` sets up):

```bash
cd ~/perro_v2
source /opt/ros/jazzy/setup.bash
colcon test --packages-select perro
colcon test-result --verbose
```

| File | What it checks |
|---|---|
| `test_front_sequence.py` | walk file parsing, rebasing onto hardware home, symmetry helpers |
| `test_copyright.py` | ament copyright (may fail if headers are not present) |
| `test_flake8.py` | style |
| `test_pep257.py` | docstrings |

`test_front_sequence.py` is the one that matters for the gait. The ament
linters are the default Python package stubs.
