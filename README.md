# Robot Models

MuJoCo models for experimenting with robot motion and control. Each model lives in its own directory under `models/`, with its MJCF definition in `robot.xml` and an optional simulation environment in `scene.xml`.

## Himoto RallyX E10XRL

Drive an open-chassis, four-wheel-drive RC car around an oval circuit. Use the arrow keys to drive or press **P** for an automatic lap. [Model details and controls](models/himoto_e10xrl/README.md)

From the repository root, launch the demo with `uv` and Python 3.12:

```sh
uv run python models/himoto_e10xrl/drive.py
```

## Tests

Run the simulation checks for every model and scene:

```sh
uv run --locked pytest
```
