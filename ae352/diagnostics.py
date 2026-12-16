"""Reference rotor and integration convergence diagnostics."""

import numpy as np
from .aircraft import (
    KF_HOVER,
    KQ_HOVER,
    MASS,
    PROP_STATE0,
    STATE0,
)
from .aircraft_inputs import (
    BEMT_ITERS,
    DISK_AREA,
    DT,
    G,
    KE,
    KT,
    N_ROTORS,
    RHO,
    RM,
    ROTOR_R,
)
from .controllers import (
    manual_controller_block,
)
from .dynamics import (
    step_6dof_rk4,
)
from .rotor import (
    bemt_coefficients,
)
from .simulation import (
    quadcopter_model_block,
)


def preflight_convergence(settings):
    mu, lc = np.meshgrid(np.linspace(0., .15, 7), np.linspace(-.015, .05, 8))
    ct10, cp10 = bemt_coefficients(mu**2, lc, iterations=BEMT_ITERS)
    ctr, cpr = bemt_coefficients(mu**2, lc, iterations=60)
    valid = ctr > 1e-5
    def max_rel(a, b):
        return 100. * float(np.max(np.abs(a - b) / np.maximum(np.abs(b), 1e-12)))
    rpm10 = np.sqrt(MASS * G / (N_ROTORS * RHO * DISK_AREA * ROTOR_R**2 * ct10[valid]))
    rpmr = np.sqrt(MASS * G / (N_ROTORS * RHO * DISK_AREA * ROTOR_R**2 * ctr[valid]))
    def vm(w, cp):
        return KE * w + RM * cp * RHO * DISK_AREA * ROTOR_R**3 * w * w / KT
    bet_rpm, bet_voltage = max_rel(rpm10, rpmr), max_rel(vm(rpm10, cp10[valid]), vm(rpmr, cpr[valid]))
    dt0, duration = DT, 2.0
    def coupled(dt):
        state, prop, a_hat = STATE0.copy(), PROP_STATE0.copy(), np.zeros(4)
        stride = round(dt0 / dt)
        states, rpms, volts = [], [], []
        for k in range(round(duration / dt)):
            t = k * dt
            cmd = np.array([.4 if t >= .5 else 0., .2 if t >= .5 else 0., -.3, 0., 0., np.radians(8.) if t >= .5 else 0.])
            armed = prop[N_ROTORS + 2] < .5
            d, a_hat = manual_controller_block(settings, cmd, armed, state, prop[N_ROTORS + 1], a_hat, dt=dt)
            state, prop, rpm, _, _ = quadcopter_model_block(state, prop, d, armed, dt=dt)
            if (k + 1) % stride == 0:
                states.append(state.copy())
                rpms.append(rpm.copy())
                volts.append(prop[N_ROTORS + 1])
        return np.array(states), np.array(rpms), np.array(volts), bool(prop[N_ROTORS + 2] > .5)
    def rigid(dt):
        x = STATE0.copy()
        x[2] = -2.
        x[3:6] = np.radians([8., -5., 15.])
        x[6:9] = [1., .4, -.1]
        x[9:12] = [.1, -.12, .08]
        f = np.full(N_ROTORS, MASS * G / N_ROTORS)
        f[0] *= 1.03
        q = f * KQ_HOVER / KF_HOVER
        out, stride = [], round(dt0 / dt)
        for k in range(round(.5 / dt)):
            x = step_6dof_rk4(x, f, q, dt=dt)
            if (k + 1) % stride == 0:
                out.append(x.copy())
        return np.array(out)
    coarse, _, ref = [coupled(dt0 / i) for i in (1, 2, 4)]
    rigid_coarse, rigid_ref = rigid(dt0), rigid(dt0 / 4.)
    def errors(a, b):
        floors = [1., np.radians(1.), 1., np.radians(1.)]
        return [100. * float(np.sqrt(np.mean((a[:, 3 * i:3 * i + 3] - b[:, 3 * i:3 * i + 3])**2))) /
            max(floors[i], float(np.max(np.abs(b[:, 3 * i:3 * i + 3])))) for i in range(4)]
    def relative_rms(a, b):
        return 100. * float(np.sqrt(np.mean((a - b)**2))) / max(1e-12, float(np.sqrt(np.mean(b * b))))
    ce = errors(coarse[0], ref[0])
    re = errors(rigid_coarse, rigid_ref)
    return {"bet_rpm": bet_rpm, "bet_voltage": bet_voltage, "position": ce[0], "attitude": ce[1],
                    "velocity": ce[2], "rates": ce[3], "rk4": max(re),
                    "rpm": relative_rms(coarse[1], ref[1]), "voltage": relative_rms(coarse[2], ref[2])}
