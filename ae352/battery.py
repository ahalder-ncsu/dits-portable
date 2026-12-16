"""Pack open-circuit voltage, discharge, and cutoff."""

import numpy as np
from .aircraft_inputs import (
    BATT_CAP,
    BATT_EFF,
    BATT_IR,
    BATT_NS,
    DOD_END,
    DT,
    OCV_POLY,
    V_PACK_MIN,
)


def battery_ocv_polynomial(dod, *, model=None):
    poly = OCV_POLY if model is None else model.OCV_POLY
    ns = BATT_NS if model is None else model.BATT_NS
    d = float(np.clip(dod, 0.0, 1.0))
    v_cell = float(np.polyval(poly, 1.0 - d))
    return ns * v_cell


def battery_model(dod, I_batt_total, *, dt=DT, model=None):
    cap = BATT_CAP if model is None else model.BATT_CAP
    eff = BATT_EFF if model is None else model.BATT_EFF
    ir = BATT_IR if model is None else model.BATT_IR
    vmin = V_PACK_MIN if model is None else model.V_PACK_MIN
    dend = DOD_END if model is None else model.DOD_END
    dod_next = min(1.0, max(0.0, dod + I_batt_total * dt / (cap * 3600.0 * eff)))
    v_batt_next = max(0.0, battery_ocv_polynomial(dod_next, model=model) - I_batt_total * ir)
    empty = bool(v_batt_next <= vmin or dod_next >= dend)
    return dod_next, v_batt_next, empty
