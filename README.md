# Robot Models

MuJoCo models for experimenting with robot motion and control. Each model lives in its own directory under `models/`, with its MJCF definition in `robot.xml` and an optional simulation environment in `scene.xml`.

## Himoto RallyX E10XRL

Drive an open-chassis, four-wheel-drive RC car around an oval circuit. Use the arrow keys to drive or press **P** for an automatic lap. [Model details and controls](models/himoto_e10xrl/README.md)

From the repository root, launch the demo with `uv` and Python 3.12:

```sh
uv run python models/himoto_e10xrl/drive.py
```

## Use a model in another project

From the root of the consuming repository, add this repository as a Git submodule. The commit records the exact model revision used by your project.

```sh
git submodule add https://github.com/tachyon-w/robot-models.git third_party/robot-models
git commit -m "build: add robot models as a submodule"
```

In the examples below, replace `MODEL_NAME` with a directory name from `models/`. With MuJoCo installed in your project, a script at the repository root can load any model directly:

```python
from pathlib import Path
import mujoco

model_dir = Path(__file__).resolve().parent / "third_party/robot-models/models/MODEL_NAME"
model = mujoco.MjModel.from_xml_path(str(model_dir / "robot.xml"))
```

To load the supplied environment, use `scene.xml` if the model provides one. To place the robot in your own scene, save the following as `world.xml` at the consuming repository root. Loading the robot as a model asset preserves its mesh paths. The empty prefix keeps its joint, actuator, and sensor names available to your controller.

```xml
<mujoco>
  <asset>
    <model name="robot" file="third_party/robot-models/models/MODEL_NAME/robot.xml"/>
  </asset>
  <worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <attach model="robot" prefix=""/>
  </worldbody>
</mujoco>
```

When cloning the consuming repository, use `git clone --recurse-submodules`. For an existing checkout, run `git submodule update --init --recursive` to fetch the recorded revision. In GitHub Actions, set `submodules: recursive` under `with` in the `actions/checkout` step.

## Tests

Run the simulation checks for every model and scene:

```sh
uv run --locked pytest
```
