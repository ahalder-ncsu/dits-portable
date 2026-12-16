"""Run the reference inner and outer optimizers in their original order."""
from dataclasses import replace

import numpy as np

from .configuration import ControllerSettings
from .inner_optimizer import run_conduit_optimizer
from .outer_optimizer import optimize_envelope_and_outer_loop

OUTER_NAMES = ("KD_POS", "KP_POS", "PILOT_CLIMB_SPEED", "YAW_RATE_MAX")


def optimize(*, spec=None):
    model = None
    if spec is not None:
        from .vehicle_spec import build_aircraft_model

        model = build_aircraft_model(spec)
    inner = run_conduit_optimizer(model=model)
    axes = inner["axes"]
    settings = ControllerSettings(
        K_ROLL=tuple(axes["roll"]["active"]["K"]),
        K_PITCH=tuple(axes["pitch"]["active"]["K"]),
        K_YAW=tuple(axes["yaw"]["active"]["K"]),
        K_ALT=tuple(axes["alt"]["active"]["K"]),
        TAU_ACT=float(inner["plant"]["tau_m"]),
        KP_POS=0.6,
        KD_POS=1.2,
        PILOT_CLIMB_SPEED=1.0,
        YAW_RATE_MAX=np.radians(20.0),
    )
    outer = optimize_envelope_and_outer_loop(settings, inner, model=model)
    return replace(settings, **{name: outer[name] for name in OUTER_NAMES}), inner, outer


def optimizer_summary(inner, outer):
    return {
        "inner_anchor_violations": {
            axis: {
                tier: {name: anchor[name] for name in ("hard_viol", "soft_viol")}
                for tier, anchor in result["anchors"].items()
            }
            for axis, result in inner["axes"].items()
        },
        "outer_zeta_pos": outer["zeta_pos"],
    }
