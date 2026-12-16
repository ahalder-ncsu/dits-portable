"""Export a Three.js replay from saved simulation truth."""

import json
from pathlib import Path

import numpy as np

from ._browser_page import render_page
from .aircraft_inputs import NB, N_ROTORS, POS_X, POS_Y, ROTOR_AR, ROTOR_D, ROTOR_R, ROTOR_ROT


def _load_track(path):
    with np.load(path, allow_pickle=False) as rows:
        prefix = "mission_" if "mission_t" in rows else ""
        times = rows[prefix + "t"]
        poses = rows[prefix + "state"][:, :6]
        if "pre_state" in rows and "controller_t" in rows:
            times = np.r_[rows["controller_t"][0], times]
            poses = np.vstack((rows["pre_state"][0, :6], poses))
    return {"times": times.tolist(), "poses": poses.tolist()}


def export_html(path, recording, *, ghost=None):
    aircraft = {
        "num_rotors": N_ROTORS,
        "rotor_d": ROTOR_D,
        "c": ROTOR_R / ROTOR_AR,
        "Nb": NB,
        "rotor_rot": ROTOR_ROT,
        "rotor_pos_x": POS_X.tolist(),
        "rotor_pos_y": POS_Y.tolist(),
    }
    data = {"aircraft": aircraft, "flight": _load_track(recording),
            "ghost": _load_track(ghost) if ghost is not None else None}
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(render_page(json.dumps(data, allow_nan=False)), encoding="utf-8")
