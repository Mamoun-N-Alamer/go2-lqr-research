"""Write the model data used by matlab/standing_model.m.

Run from the repository root: python -m models.export_matlab
The file also holds the Python A and B matrices, so that MATLAB can check its
own result against them. SI units.
"""

import json
from pathlib import Path

import numpy as np

from models.go2_params import load_params
from models.standing_model import SAMPLE_TIME, body_inertia, standing_model

DATA_FILE = (Path(__file__).resolve().parents[1]
             / "matlab/standing_model_data.json")


def matlab_data():
    params = load_params()
    planted_inertia, planted_com_map = body_inertia("planted")
    data = {
        "sample_time": SAMPLE_TIME,
        "mass": params.mass,
        "gravity": params.gravity,
        "feet": params.feet,
        "rigid_inertia": params.inertia,
        "planted_inertia": planted_inertia,
        "planted_com_map": planted_com_map,
        "joint_map": standing_model().C[6:18, :6],
    }
    for legs in ("planted", "rigid"):
        for inputs in ("wrench", "forces"):
            system = standing_model(inputs, legs)
            discrete = system.discretize()
            data[f"A_{legs}_{inputs}"] = system.A
            data[f"B_{legs}_{inputs}"] = system.B
            data[f"Ad_{legs}_{inputs}"] = discrete.A
            data[f"Bd_{legs}_{inputs}"] = discrete.B
    return data


if __name__ == "__main__":
    lines = [f'"{name}": {json.dumps(np.asarray(value).tolist())}'
             for name, value in matlab_data().items()]
    DATA_FILE.write_text("{\n" + ",\n".join(lines) + "\n}\n", encoding="utf-8")
    print(f"wrote {len(lines)} entries to {DATA_FILE}")
