from pathlib import Path

import mujoco
import numpy as np
import pytest


MODELS_DIR = Path(__file__).resolve().parents[1] / "models"


def model_files():
    model_dirs = sorted(path for path in MODELS_DIR.iterdir() if path.is_dir())
    if not model_dirs:
        raise ValueError(f"No model directories found in {MODELS_DIR}")

    for model_dir in model_dirs:
        yield model_dir / "robot.xml"
        scene = model_dir / "scene.xml"
        if scene.is_file():
            yield scene


@pytest.mark.parametrize(
    "xml_path", list(model_files()), ids=lambda path: path.relative_to(MODELS_DIR).as_posix()
)
def test_model_simulation(xml_path: Path):
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    steps = 100
    mujoco.mj_step(model, data, nstep=steps)

    assert data.time == pytest.approx(steps * model.opt.timestep)
    assert np.isfinite(data.qpos).all()
    assert np.isfinite(data.qvel).all()
    assert np.isfinite(data.sensordata).all()
    assert not data.warning.number.any()
