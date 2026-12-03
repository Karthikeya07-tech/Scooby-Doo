# src/ — ROS 2 workspace source

This is a standard colcon workspace `src` folder. The only package is
`perro` (`src/perro`).

Build from the workspace root (`~/perro_v2`), not from this folder:

```bash
cd ~/perro_v2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select perro
source install/setup.bash
```

After a successful build, `install/` and `log/` appear next to `src/` at the
workspace root. Recipients rebuild; those directories are not part of the
delivery.

Package layout: `src/perro/README.md`.
