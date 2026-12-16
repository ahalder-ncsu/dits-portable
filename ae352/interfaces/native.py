"""Host-only adapter for the standalone AE352 controller."""
import ctypes
import math
from pathlib import Path
import sys
from time import perf_counter

from .controller import ControllerBackend, ControllerOutput
from ..aircraft_inputs import N_ROTORS


def default_library(build):
    if sys.platform == "win32":
        return Path(build) / "Release" / "ae352_native.dll"
    suffix = ".dylib" if sys.platform == "darwin" else ".so"
    return Path(build) / f"libae352_native{suffix}"


class NativeControllerLibrary:
    def __init__(self, path, expected_version, precision="float"):
        if precision not in ("float", "double"):
            raise ValueError("controller precision must be float or double")
        self.path = Path(path).resolve()
        self.precision = precision
        try:
            self.library = ctypes.CDLL(str(self.path))
            abi = self.library.ae352_controller_abi
            identity = self.library.ae352_configuration_version
            self.step = getattr(self.library, f"ae352_step_{precision}")
        except (OSError, AttributeError) as exc:
            raise ValueError(f"Cannot load native AE352 controller at {self.path}. "
                             f"Build ae352_native first or pass --library. {exc}") from exc
        abi.argtypes, abi.restype = [], ctypes.c_int
        identity.argtypes, identity.restype = [], ctypes.c_char_p
        if abi() != 1:
            raise ValueError("Native AE352 controller ABI mismatch")
        self.version = identity().decode("ascii")
        if self.version != expected_version:
            raise ValueError(f"Native controller configuration mismatch: {self.version} != {expected_version}")
        vector = ctypes.POINTER(ctypes.c_double)
        self.step.argtypes = [vector, vector, ctypes.c_int, ctypes.c_double, vector, vector]
        self.step.restype = None


class NativeController(ControllerBackend):
    def __init__(self, library, n_rotors=None):
        self.library = library
        if n_rotors is None:
            has_prof = getattr(library.library, "ae352_has_runtime_profile", None)
            if has_prof is not None:
                has_prof.argtypes, has_prof.restype = [], ctypes.c_int
                prof_n = int(has_prof())
                n_rotors = prof_n if prof_n > 0 else N_ROTORS
            else:
                n_rotors = N_ROTORS
        self.n_rotors = int(n_rotors)
        self.reset()

    def reset(self):
        self._estimate = (ctypes.c_double * 4)()

    def step(self, inp):
        start = perf_counter()
        state = (*inp.position_ned, *inp.attitude_rad, *inp.velocity_ned, *inp.body_rates_rad_s)
        if (len(state) != 12 or len(inp.mission_cmd) != 6
                or not all(map(math.isfinite, (*state, *inp.mission_cmd, inp.v_batt)))
                or inp.v_batt < 0 or (inp.armed and inp.v_batt == 0)):
            raise ValueError("Invalid native controller state, command, or voltage")
        out = (ctypes.c_double * (6 + self.n_rotors))()
        self.library.step((ctypes.c_double * 12)(*state), (ctypes.c_double * 6)(*inp.mission_cmd),
                          int(inp.armed), inp.v_batt, self._estimate, out)
        return ControllerOutput(
            seq_id=inp.seq_id, roll_cmd_rad=out[0], pitch_cmd_rad=out[1], thrust_cmd_n=out[2],
            moments_nm=tuple(out[3:6]), throttles=tuple(out[6:]), a_hat=tuple(self._estimate),
            exec_time_s=perf_counter() - start, saturation_flags=frozenset(),
        )
