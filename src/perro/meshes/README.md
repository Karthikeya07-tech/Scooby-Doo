# meshes/ — STL parts

Visual and collision meshes referenced by `urdf/perro.urdf.xacro`.

| File | Part |
|---|---|
| `base.stl` | body |
| `servo.stl` | AX-12A housing |
| `leg.stl` | lower leg |
| `ubracket.stl` | U-bracket |
| `holder.stl` | servo holder |
| `connector.stl` | bracket connector |

Do not rename these files without updating the xacro. Gazebo resolves them
through `GZ_SIM_RESOURCE_PATH`, which `sim.launch.py` sets from the installed
package share.
