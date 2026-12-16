"""Extensible multi-rotor / eVTOL vehicle specification and environment model."""

from dataclasses import asdict, dataclass, field
import importlib.util
import math
from pathlib import Path
from typing import Any

import numpy as np

from . import aircraft_inputs as ai

EARTH_RADIUS_M = 6378137.0


@dataclass(frozen=True)
class WingConfig:
    """Optional aerodynamic lifting-surface extension hook for future winged eVTOLs."""

    name: str = "main_wing"
    area_m2: float = 0.0
    span_m: float = 0.0
    cl_alpha_per_rad: float = 5.2
    cl0: float = 0.25
    cd0: float = 0.02
    oswald_e: float = 0.80
    incidence_rad: float = 0.0


@dataclass(frozen=True)
class TiltScheduleConfig:
    """Optional nacelle tilt schedule for future tiltrotor / transition eVTOLs."""

    tilt_rotor_indices: tuple[int, ...] = ()
    min_tilt_rad: float = 0.0
    max_tilt_rad: float = math.pi / 2.0
    cruise_speed_mps: float = 18.0


@dataclass(frozen=True)
class EnvironmentConfig:
    """Geographic origin, wind field, and 3D scene/terrain configuration."""

    lat0_deg: float = 35.7796
    lon0_deg: float = -78.6382
    alt0_msl: float = 100.0
    mag_decl_deg: float = -9.0
    wind_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    turbulence_mps: float = 0.0
    scene_mode: str = "flat_grid"  # "flat_grid" | "offline_dem" | "online_3d_map"
    terrain_seed: int = 1
    dem_path: str | None = None

    def wind_at(self, xyz_ned: np.ndarray | tuple[float, float, float], t: float = 0.0) -> np.ndarray:
        """Evaluate local NED wind velocity at position and time."""
        base = np.asarray(self.wind_ned, dtype=float)
        if self.turbulence_mps <= 0.0:
            return base
        x, y, z = float(xyz_ned[0]), float(xyz_ned[1]), float(xyz_ned[2])
        gust = self.turbulence_mps * np.array([
            math.sin(0.9 * t + 0.17 * x + 0.07 * self.terrain_seed),
            math.cos(0.7 * t + 0.13 * y + 0.11 * self.terrain_seed),
            0.35 * math.sin(1.1 * t + 0.09 * (x - y)),
        ], dtype=float)
        return base + gust

    def ground_height(self, x_north: float, y_east: float) -> float:
        """Return NED ground height (<= 0 means elevated hill, 0.0 = flat origin)."""
        if self.scene_mode == "flat_grid":
            return 0.0
        # Gentle deterministic low-poly hill profile outside flat 6 m landing pad.
        r = math.hypot(x_north, y_east)
        if r <= 6.0:
            return 0.0
        blend = min(1.0, (r - 6.0) / 14.0)
        hill = -1.8 * blend * (
            0.6 * math.sin(0.06 * x_north + 0.3 * self.terrain_seed)
            * math.cos(0.05 * y_east)
            + 0.4 * max(0.0, math.sin(0.035 * (x_north + y_east)))
        )
        return min(0.0, hill)

    def ned_to_lla(self, xyz_ned: np.ndarray | tuple[float, float, float]) -> tuple[float, float, float]:
        """Convert local NED meters to WGS84 (lat_deg, lon_deg, alt_msl)."""
        cos_lat = max(1e-6, math.cos(math.radians(self.lat0_deg)))
        dlat = math.degrees(float(xyz_ned[0]) / EARTH_RADIUS_M)
        dlon = math.degrees(float(xyz_ned[1]) / (EARTH_RADIUS_M * cos_lat))
        return (self.lat0_deg + dlat, self.lon0_deg + dlon, self.alt0_msl - float(xyz_ned[2]))

    def lla_to_ned(self, lat_deg: float, lon_deg: float, alt_msl: float) -> tuple[float, float, float]:
        """Convert WGS84 (lat_deg, lon_deg, alt_msl) to local NED meters."""
        cos_lat = max(1e-6, math.cos(math.radians(self.lat0_deg)))
        x = math.radians(lat_deg - self.lat0_deg) * EARTH_RADIUS_M
        y = math.radians(lon_deg - self.lon0_deg) * EARTH_RADIUS_M * cos_lat
        z = self.alt0_msl - alt_msl
        return (x, y, z)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "EnvironmentConfig":
        raw = dict(data)
        if "wind_ned" in raw:
            raw["wind_ned"] = tuple(float(v) for v in raw["wind_ned"])
        return cls(**{k: v for k, v in raw.items() if k in cls.__dataclass_fields__})


@dataclass(frozen=True)
class VehicleSpec:
    """Complete parameter specification for any multirotor or extensible eVTOL."""

    name: str = "DITS Calibrated 45V (+10%)"
    airframe_type: str = "multirotor"  # "multirotor" | "winged_evtol"
    mass_kg: float = float(ai.MASS_INPUT)
    ixx: float = float(ai.IXX_INPUT)
    iyy: float = float(ai.IYY_INPUT)
    izz: float = float(ai.IZZ_INPUT)
    rotor_pos: tuple[tuple[float, float], ...] = tuple((float(r[0]), float(r[1])) for r in ai.ROTOR_POS)
    rotor_rot: tuple[int, ...] = tuple(int(s) for s in ai.ROTOR_ROT)
    # Per-rotor ESC throttle response, normalized so the strongest ESC is 1.0. A value of 0.8 means
    # that ESC produces the response of 80% of the commanded throttle. The controller output stage
    # divides by this scale, so these ESCs reach equivalent throttle 0.8 at full command.
    esc_throttle_scale: tuple[float, ...] = (0.8, 1.0, 0.8, 1.0, 0.8, 1.0, 1.0, 1.0)
    # One BEMT calibration pair shared by all identical props, set by the 1B ground-test fit.
    # Hidden from the 1A editor: raw BEMT = 1.0.
    bemt_thrust_calibration: float = float(np.max(ai.ROTOR_CT_SCALE))
    bemt_torque_calibration: float = float(np.max(ai.ROTOR_CP_SCALE))

    batt_ns: int = int(ai.BATT_NS)
    cell_v_max: float = float(ai.CELL_V_MAX)
    cell_v_min: float = float(ai.CELL_V_MIN)
    batt_e_density: float = float(ai.BATT_E_DENSITY)
    batt_mass: float = float(ai.BATT_MASS)
    batt_c_rate: float = float(ai.BATT_C_RATE)
    batt_eff: float = float(ai.BATT_EFF)
    cell_ir: float = float(ai.CELL_IR)
    # Per-cell open-circuit voltage [V] as a polynomial of state of charge (SOC = 1 - depth of
    # discharge, 0..1). np.polyval order: highest power first.
    cell_ocv_vs_soc_poly: tuple[float, ...] = tuple(float(v) for v in ai.OCV_POLY)

    esc_eff: float = float(ai.ESC_EFF)
    esc_i_max: float = float(ai.ESC_I_MAX)
    esc_phase_i_max: float = float(ai.ESC_PHASE_I_MAX)
    esc_throttle_cutoff: float = float(ai.ESC_THROTTLE_CUTOFF)
    mixer_throttle_min: float = float(ai.MIXER_THROTTLE_MIN)

    motor_kv: float = float(ai.MOTOR_KV)
    motor_eff: float = float(ai.MOTOR_EFF)
    motor_i_max: float = float(ai.MOTOR_I_MAX)
    motor_i_idle: float = float(ai.MOTOR_I_IDLE)

    rotor_d: float = float(ai.ROTOR_D)
    rotor_pitch: float = float(ai.ROTOR_PITCH)
    nb: int = int(ai.NB)
    blade_mass: float = float(ai.BLADE_MASS)
    rotor_ar: float = float(ai.ROTOR_AR)
    rotor_cla: float = float(ai.ROTOR_CLA)
    rotor_cd0: float = float(ai.ROTOR_CD0)
    rotor_k: float = float(ai.ROTOR_K)
    bemt_iters: int = int(ai.BEMT_ITERS)
    mu_max: float = float(ai.MU_MAX)
    lambda_climb_max: float = float(ai.LAMBDA_CLIMB_MAX)

    lift_to_drag: float = float(ai.LIFT_TO_DRAG)
    drag_ref_speed: float = float(ai.DRAG_REF_SPEED)
    pilot_xy_speed: float = float(ai.PILOT_XY_SPEED)
    tilt_max_deg: float = float(np.degrees(ai.TILT_MAX))
    low_rpm: float = float(ai.LOW_RPM)
    tau_slide: float = float(ai.TAU_SLIDE)
    rho: float = float(ai.RHO)
    g: float = float(ai.G)
    dt: float = float(ai.DT)
    m_tip_max: float = float(ai.M_TIP_MAX)
    a_sound: float = float(ai.A_SOUND)

    alpha_roll: float = float(ai.ALPHA_ROLL)
    alpha_pitch: float = float(ai.ALPHA_PITCH)
    alpha_yaw: float = float(ai.ALPHA_YAW)
    alpha_alt: float = float(ai.ALPHA_ALT)
    ctrl_delay_s: float = float(ai.CTRL_DELAY_S)
    vib_freq_hz: float = float(ai.VIB_FREQ_HZ)
    vib_gyro_amp: float = float(ai.VIB_GYRO_AMP)
    disk_margin_min: float = float(ai.DISK_MARGIN_MIN)
    drp_max_db: float = float(ai.DRP_MAX_DB)
    damping_min: float = float(ai.DAMPING_MIN)
    damping_max: float = float(ai.DAMPING_MAX)
    thr_env_max: float = float(ai.THR_ENV_MAX)
    batt_i_env_frac: float = float(ai.BATT_I_ENV_FRAC)
    tilt_env_frac: float = float(ai.TILT_ENV_FRAC)
    pos_step_ref_m: float = float(ai.POS_STEP_REF_M)
    zeta_pos_min: float = float(ai.ZETA_POS_MIN)

    wings: tuple[WingConfig, ...] = ()
    tilt_schedule: TiltScheduleConfig | None = None

    def validate(self) -> None:
        n = len(self.rotor_pos)
        if n < 3 or len(self.rotor_rot) != n:
            raise ValueError(f"Expected matching rotor_pos/rotor_rot (N>=3), got {n} and {len(self.rotor_rot)}")
        if len(self.esc_throttle_scale) != n:
            raise ValueError("esc_throttle_scale must have one entry per rotor")
        if any(not (0.0 < v <= 1.0) for v in self.esc_throttle_scale) or not math.isclose(max(self.esc_throttle_scale), 1.0, abs_tol=1e-9):
            raise ValueError("esc_throttle_scale entries must be in (0, 1] with the strongest ESC at exactly 1.0")
        if self.bemt_thrust_calibration <= 0 or self.bemt_torque_calibration <= 0:
            raise ValueError("BEMT calibration factors must be positive")
        if any(d not in (-1, 1) for d in self.rotor_rot):
            raise ValueError("rotor_rot values must be +1 or -1")
        if self.mass_kg <= 0 or min(self.ixx, self.iyy, self.izz) <= 0:
            raise ValueError("Mass and moments of inertia must be positive")
        if self.lift_to_drag <= 0 or self.drag_ref_speed <= 0:
            raise ValueError("lift_to_drag and drag_ref_speed must be positive")

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "VehicleSpec":
        raw = dict(data)
        if "rotor_pos" in raw:
            raw["rotor_pos"] = tuple((float(p[0]), float(p[1])) for p in raw["rotor_pos"])
        for k in ("rotor_rot",):
            if k in raw:
                raw[k] = tuple(int(v) for v in raw[k])
        # Migrate saved projects written before per-rotor ESC scales and renamed OCV polynomial.
        if "rotor_ct_scale" in raw or "rotor_cp_scale" in raw:
            ct = [float(v) for v in raw.pop("rotor_ct_scale", [])]
            cp = [float(v) for v in raw.pop("rotor_cp_scale", [])]
            if ct:
                raw.setdefault("bemt_thrust_calibration", max(ct))
                raw.setdefault("esc_throttle_scale", tuple(round(v / max(ct), 4) for v in ct))
            if cp:
                raw.setdefault("bemt_torque_calibration", max(cp))
        if "ocv_poly" in raw:
            raw.setdefault("cell_ocv_vs_soc_poly", raw.pop("ocv_poly"))
        if "esc_throttle_scale" in raw:
            scale = [float(v) for v in raw["esc_throttle_scale"]]
            top = max(scale) if scale else 1.0
            raw["esc_throttle_scale"] = tuple(v / top if top > 0 else v for v in scale)
        elif "rotor_rot" in raw and len(raw["rotor_rot"]) != len(cls.__dataclass_fields__["esc_throttle_scale"].default):
            raw["esc_throttle_scale"] = (1.0,) * len(raw["rotor_rot"])
        if "cell_ocv_vs_soc_poly" in raw:
            raw["cell_ocv_vs_soc_poly"] = tuple(float(v) for v in raw["cell_ocv_vs_soc_poly"])
        if "wings" in raw and raw["wings"]:
            raw["wings"] = tuple(WingConfig(**w) if isinstance(w, dict) else w for w in raw["wings"])
        if "tilt_schedule" in raw and isinstance(raw["tilt_schedule"], dict):
            ts = dict(raw["tilt_schedule"])
            if "tilt_rotor_indices" in ts:
                ts["tilt_rotor_indices"] = tuple(int(i) for i in ts["tilt_rotor_indices"])
            raw["tilt_schedule"] = TiltScheduleConfig(**ts)
        return cls(**{k: v for k, v in raw.items() if k in cls.__dataclass_fields__})

    @classmethod
    def default_calibrated(cls) -> "VehicleSpec":
        return cls()

    @classmethod
    def default_original(cls) -> "VehicleSpec":
        orig_path = Path(__file__).with_name("aircraft_inputs_original.py")
        spec = importlib.util.spec_from_file_location("ae352._aircraft_inputs_orig", orig_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        n = len(mod.ROTOR_ROT)
        return cls(
            name="DITS Original Stage-1 Nominal",
            mass_kg=float(mod.MASS_INPUT),
            ixx=float(mod.IXX_INPUT),
            iyy=float(mod.IYY_INPUT),
            izz=float(mod.IZZ_INPUT),
            rotor_pos=tuple((float(r[0]), float(r[1])) for r in mod.ROTOR_POS),
            rotor_rot=tuple(int(s) for s in mod.ROTOR_ROT),
            esc_throttle_scale=(1.0,) * n,
            bemt_thrust_calibration=1.0,
            bemt_torque_calibration=1.0,
            cell_v_min=float(mod.CELL_V_MIN),
            ctrl_delay_s=float(mod.CTRL_DELAY_S),
        )

    @classmethod
    def preset_quad(cls) -> "VehicleSpec":
        arm = 0.35
        d = arm / math.sqrt(2.0)
        return cls(
            name="Benchmark X-Quad (4 Rotors)",
            mass_kg=4.2,
            ixx=0.16,
            iyy=0.16,
            izz=0.28,
            rotor_pos=((d, d), (d, -d), (-d, d), (-d, -d)),
            rotor_rot=(-1, 1, 1, -1),
            esc_throttle_scale=(1.0,) * 4,
            bemt_thrust_calibration=1.0,
            bemt_torque_calibration=1.0,
            batt_ns=8,
            batt_mass=1.8,
            rotor_d=15.0 * 0.0254,
            rotor_pitch=5.0 * 0.0254,
            motor_kv=340.0,
        )

    @classmethod
    def preset_hex(cls) -> "VehicleSpec":
        r = 0.55
        angles = [math.radians(a) for a in (30, -30, 90, -90, 150, -150)]
        pos = tuple((round(r * math.cos(a), 4), round(r * math.sin(a), 4)) for a in angles)
        return cls(
            name="Heavy Hexacopter (6 Rotors)",
            mass_kg=16.5,
            ixx=1.45,
            iyy=1.60,
            izz=2.85,
            rotor_pos=pos,
            rotor_rot=(-1, 1, 1, -1, -1, 1),
            esc_throttle_scale=(1.0,) * 6,
            bemt_thrust_calibration=1.25,
            bemt_torque_calibration=1.45,
            batt_ns=12,
            batt_mass=3.8,
        )


@dataclass(frozen=True)
class AircraftModel:
    """Derived physical parameters, mixer geometry, hover trim, and static limits."""

    spec: VehicleSpec
    MASS: float
    IXX: float
    IYY: float
    IZZ: float
    N_ROTORS: int
    POS_X: np.ndarray
    POS_Y: np.ndarray
    ROT_DIR: np.ndarray
    ARM_LENGTHS: np.ndarray
    ROTOR_D: float
    ROTOR_PITCH: float
    ROTOR_R: float
    DISK_AREA: float
    NB: int
    BLADE_MASS: float
    ROTOR_AR: float
    ROTOR_CLA: float
    ROTOR_CD0: float
    ROTOR_K: float
    ROTOR_CT_SCALE: np.ndarray
    ROTOR_CP_SCALE: np.ndarray
    ESC_THROTTLE_SCALE: np.ndarray
    BEMT_ITERS: int
    MU_MAX: float
    LAMBDA_CLIMB_MAX: float
    BATT_NS: int
    V_PACK_NOM: float
    V_PACK_MAX: float
    V_PACK_MIN: float
    BATT_CAP: float
    BATT_EFF: float
    BATT_IR: float
    BATT_I_MAX: float
    OCV_POLY: np.ndarray
    DOD_START: float
    DOD_END: float
    DOD_NOM: float
    ESC_EFF: float
    I_MAX_MOTOR: float
    I_MAX_ESC_INPUT: float
    ESC_THROTTLE_CUTOFF: float
    MIXER_THROTTLE_MIN: float
    KE: float
    KT: float
    RM: float
    MOTOR_I_IDLE: float
    I_ROTOR: float
    OMEGA_LOW: float
    OMEGA_TIP_LIMIT: float
    RPM_TIP_LIMIT: float
    M_TIP_MAX: float
    RHO: float
    G: float
    DT: float
    DRAG_K: float
    TAU_SLIDE: float
    PILOT_XY_SPEED: float
    TILT_MAX: float
    ALPHA_ROLL: float
    ALPHA_PITCH: float
    ALPHA_YAW: float
    ALPHA_ALT: float
    CTRL_DELAY_S: float
    VIB_FREQ_HZ: float
    VIB_GYRO_AMP: float
    DISK_MARGIN_MIN: float
    DRP_MAX_DB: float
    DAMPING_MIN: float
    DAMPING_MAX: float
    THR_ENV_MAX: float
    THR_ENV_MIN: float
    BATT_I_ENV_FRAC: float
    TILT_ENV_FRAC: float
    POS_STEP_REF_M: float
    ZETA_POS_MIN: float
    OMEGA_MAX_STATIC: float
    MAX_LIMIT_NAME: str
    RPM_MAX_STATIC: float
    VX_MAX: float
    VY_MAX: float
    VZ_MAX: float
    YAW_ACCEL_MAX: float
    CT_HOVER: np.ndarray
    CP_HOVER: np.ndarray
    KF_HOVER: np.ndarray
    KQ_HOVER: np.ndarray
    MIXER_B: np.ndarray
    MIXER_PINV: np.ndarray
    OMEGA_HOVER: np.ndarray
    THROTTLE_HOVER: float
    OMEGA_ARM: np.ndarray
    THROTTLE_ARM: float
    RPM_HOVER: float
    RPM_ARM: float
    STATE0: np.ndarray
    PROP_STATE0: np.ndarray

    def constants_dict(self) -> dict[str, Any]:
        """Return JSON-ready uppercase aircraft constant mapping matching configuration.py."""
        from .configuration import json_ready

        raw = {}
        # Preserve exact full set of configuration aircraft keys when octocopter matches defaults.
        for key in (
            "MASS", "IXX", "IYY", "IZZ", "N_ROTORS", "POS_X", "POS_Y", "ROT_DIR",
            "ARM_LENGTHS", "ROTOR_D", "ROTOR_PITCH", "ROTOR_R", "DISK_AREA", "NB",
            "ROTOR_AR", "ROTOR_CLA", "ROTOR_CD0", "ROTOR_K", "ROTOR_CT_SCALE",
            "ROTOR_CP_SCALE", "ESC_THROTTLE_SCALE", "BEMT_ITERS", "MU_MAX", "LAMBDA_CLIMB_MAX",
            "BATT_NS", "V_PACK_NOM", "V_PACK_MAX", "V_PACK_MIN", "BATT_CAP",
            "BATT_EFF", "BATT_IR", "BATT_I_MAX", "OCV_POLY", "DOD_START",
            "DOD_END", "DOD_NOM", "ESC_EFF", "I_MAX_MOTOR", "I_MAX_ESC_INPUT",
            "ESC_THROTTLE_CUTOFF", "MIXER_THROTTLE_MIN", "KE", "KT", "RM",
            "MOTOR_I_IDLE", "I_ROTOR", "OMEGA_LOW", "OMEGA_TIP_LIMIT",
            "RPM_TIP_LIMIT", "M_TIP_MAX", "RHO", "G", "DT", "DRAG_K",
            "TAU_SLIDE", "PILOT_XY_SPEED", "TILT_MAX", "OMEGA_MAX_STATIC",
            "MAX_LIMIT_NAME", "RPM_MAX_STATIC", "VX_MAX", "VY_MAX", "VZ_MAX",
            "YAW_ACCEL_MAX", "CT_HOVER", "CP_HOVER", "KF_HOVER", "KQ_HOVER",
            "MIXER_B", "MIXER_PINV", "OMEGA_HOVER", "THROTTLE_HOVER",
            "OMEGA_ARM", "THROTTLE_ARM", "RPM_HOVER", "RPM_ARM",
        ):
            raw[key] = json_ready(getattr(self, key))
        return raw


def _bemt_raw(mu_sq, lambda_c, spec: VehicleSpec, n_rotors: int, rotor_r: float, disk_area: float):
    mu_sq = np.clip(np.asarray(mu_sq, dtype=float), 0.0, spec.mu_max**2)
    sigma = spec.nb / (np.pi * spec.rotor_ar)
    theta_75 = np.arctan(0.42 * spec.rotor_pitch / spec.rotor_d)
    a = 0.5 * sigma * spec.rotor_cla * theta_75 / 3.0 * (1.0 + 1.5 * mu_sq)
    b = 0.25 * sigma * spec.rotor_cla
    hover_i = 2.0 * a / (b + np.sqrt(b * b + 8.0 * a))
    lc = np.clip(lambda_c, -0.5 * hover_i, spec.lambda_climb_max)
    a_eff = np.maximum(0.0, a - b * lc)
    lo = np.zeros_like(a_eff)
    hi = a_eff / b
    li = np.minimum(hover_i, hi)
    for _ in range(spec.bemt_iters):
        total = lc + li
        speed = np.sqrt(np.maximum(mu_sq + total**2, 1e-16))
        f = 2.0 * li * speed + b * li - a_eff
        df = 2.0 * speed + 2.0 * li * total / speed + b
        lo = np.where(f < 0.0, li, lo)
        hi = np.where(f > 0.0, li, hi)
        candidate = li - f / np.maximum(df, 1e-12)
        li = np.where(
            np.abs(f) < 1e-13,
            li,
            np.where((candidate >= lo) & (candidate <= hi), candidate, 0.5 * (lo + hi)),
        )
    ct = np.maximum(0.0, a_eff - b * li)
    cp = np.maximum(
        0.0,
        spec.rotor_k * li * ct + lc * ct + sigma * spec.rotor_cd0 / 8.0 * (1.0 + 4.65 * mu_sq),
    )
    if ct.ndim == 1 and ct.shape[0] == n_rotors:
        ct = ct * spec.bemt_thrust_calibration
        cp = cp * spec.bemt_torque_calibration
    return ct, cp


def build_aircraft_model(spec: VehicleSpec) -> AircraftModel:
    """Validate VehicleSpec and derive all propulsion, mixer, limit, and trim constants."""
    spec.validate()
    pos = np.asarray(spec.rotor_pos, dtype=float)
    pos_x = pos[:, 0].copy()
    pos_y = pos[:, 1].copy()
    rot_dir = np.asarray(spec.rotor_rot, dtype=float)
    arm_lengths = np.hypot(pos_x, pos_y)
    n_rotors = len(rot_dir)
    rotor_r = spec.rotor_d / 2.0
    disk_area = float(np.pi * rotor_r**2)

    v_pack_nom = spec.batt_ns * 3.6
    v_pack_max = spec.batt_ns * spec.cell_v_max
    v_pack_min = spec.batt_ns * spec.cell_v_min
    batt_cap = (spec.batt_e_density * spec.batt_mass) / v_pack_nom
    batt_i_max = spec.batt_c_rate * batt_cap
    batt_ir = spec.batt_ns * spec.cell_ir

    i_rotor = spec.nb / 3.0 * spec.blade_mass * rotor_r**2
    i_max_motor = min(spec.motor_i_max, spec.esc_phase_i_max)
    i_max_esc_input = spec.esc_i_max
    omega_low = spec.low_rpm * 2.0 * np.pi / 60.0
    omega_tip_limit = spec.m_tip_max * spec.a_sound / rotor_r
    rpm_tip_limit = omega_tip_limit * 60.0 / (2.0 * np.pi)
    drag_k = spec.mass_kg * spec.g / (spec.lift_to_drag * spec.drag_ref_speed**2)
    ke = 60.0 / (2.0 * np.pi * spec.motor_kv)
    kt = ke
    rm = v_pack_max * (1.0 - spec.motor_eff) / spec.motor_i_max
    tilt_max = float(np.radians(spec.tilt_max_deg))

    ocv_poly = np.asarray(spec.cell_ocv_vs_soc_poly, dtype=float)
    soc_grid = np.linspace(0.0, 1.0, 10001)
    ocv_grid = np.polyval(ocv_poly, soc_grid)
    if np.any(np.diff(ocv_grid) <= 0) or not (ocv_grid[0] <= spec.cell_v_min < spec.cell_v_max <= ocv_grid[-1]):
        raise ValueError("Battery voltage window must lie within the monotonic OCV fit")
    dod_start = float(1.0 - np.interp(spec.cell_v_max, ocv_grid, soc_grid))
    dod_end = float(1.0 - np.interp(spec.cell_v_min, ocv_grid, soc_grid))
    dod_nom = float(1.0 - np.interp(np.clip(v_pack_nom / spec.batt_ns, spec.cell_v_min, spec.cell_v_max), ocv_grid, soc_grid))

    ct0, cp0 = _bemt_raw(np.zeros(n_rotors), np.zeros(n_rotors), spec, n_rotors, rotor_r, disk_area)

    def speed_constraints(cp_i: float):
        kq = max(float(cp_i) * spec.rho * disk_area * rotor_r**3, 1e-15)
        v = max(float(v_pack_max), 1e-6)

        def motor_values(w):
            i = spec.motor_i_idle * np.tanh(w / 5.0) + kq * w * w / kt
            vm = ke * w + rm * i
            return i, vm

        def solve(predicate):
            lo, hi = 0.0, max(omega_tip_limit, v_pack_max / ke)
            while predicate(hi) and hi < 1e7:
                hi *= 2.0
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if predicate(mid):
                    lo = mid
                else:
                    hi = mid
            return lo

        def loaded_voltage_ok(w):
            i, vm = motor_values(w)
            power = n_rotors * vm * i / spec.esc_eff
            disc = v_pack_max**2 - 4.0 * batt_ir * power
            if disc < 0.0:
                return False
            terminal = (v_pack_max + np.sqrt(disc)) / 2.0
            return vm <= terminal and terminal >= v_pack_min

        def loaded_ib(w):
            i, vm = motor_values(w)
            power = n_rotors * vm * i / spec.esc_eff
            disc = v_pack_max**2 - 4.0 * batt_ir * power
            if disc < 0.0:
                return np.inf
            return (power / n_rotors) / ((v_pack_max + np.sqrt(disc)) / 2.0)

        return [
            (omega_tip_limit, f"M_tip={spec.m_tip_max:.1f}"),
            (solve(lambda w: motor_values(w)[0] <= i_max_motor), "Motor/phase current"),
            (solve(loaded_voltage_ok), "Loaded voltage/cutoff"),
            (solve(lambda w: loaded_ib(w) <= i_max_esc_input), "ESC input current"),
            (solve(lambda w: n_rotors * loaded_ib(w) <= batt_i_max), "Pack current"),
        ]

    omega_max_static, max_limit_name = min(
        (min(speed_constraints(float(cp0[i])), key=lambda x: x[0]) for i in range(n_rotors)),
        key=lambda x: x[0],
    )
    rpm_max_static = omega_max_static * 60.0 / (2.0 * np.pi)

    q_max = spec.rho * disk_area * (omega_max_static * rotor_r) ** 2
    f_max = ct0 * q_max
    q_torq_max = cp0 * q_max * rotor_r
    t_max_total = float(np.sum(f_max))
    f_horiz = min(spec.mass_kg * spec.g * np.tan(tilt_max), np.sqrt(max(0.0, t_max_total**2 - (spec.mass_kg * spec.g)**2)))
    vx_max = vy_max = float(np.sqrt(f_horiz / drag_k))
    vz_max = float(np.sqrt(max(0.0, t_max_total - spec.mass_kg * spec.g) / drag_k))
    yaw_accel_max = float(0.5 * np.sum(q_torq_max) / spec.izz)

    kf_hover = ct0 * spec.rho * disk_area * rotor_r**2
    kq_hover = cp0 * spec.rho * disk_area * rotor_r**3
    mixer_b = np.vstack([np.ones(n_rotors), -pos_y, pos_x, rot_dir * kq_hover / kf_hover])
    if np.linalg.matrix_rank(mixer_b) < 4:
        raise ValueError("Rotor layout cannot independently control all four axes")
    mixer_pinv = np.linalg.pinv(mixer_b)
    t_per_rotor = np.maximum(0.0, mixer_pinv[:, 0] * (spec.mass_kg * spec.g))
    omega_hover = np.sqrt(t_per_rotor / kf_hover)
    q_hover = kq_hover * omega_hover**2
    v_motor_req = ke * omega_hover + (q_hover / kt) * rm
    throttle_hover = float(np.mean(v_motor_req / v_pack_max))
    omega_arm = np.minimum(omega_hover, omega_max_static)
    q_arm = kq_hover * omega_arm**2
    v_motor_arm = ke * omega_arm + (q_arm / kt) * rm
    throttle_arm = float(np.mean(np.clip(v_motor_arm / v_pack_max, 0.0, 1.0)))

    v_ocv0 = float(spec.batt_ns * np.polyval(ocv_poly, 1.0 - np.clip(dod_start, 0.0, 1.0)))
    state0 = np.zeros(12)
    prop_state0 = np.concatenate([omega_arm, [dod_start, v_ocv0, 0.0]])

    return AircraftModel(
        spec=spec,
        MASS=float(spec.mass_kg),
        IXX=float(spec.ixx),
        IYY=float(spec.iyy),
        IZZ=float(spec.izz),
        N_ROTORS=n_rotors,
        POS_X=pos_x,
        POS_Y=pos_y,
        ROT_DIR=rot_dir,
        ARM_LENGTHS=arm_lengths,
        ROTOR_D=float(spec.rotor_d),
        ROTOR_PITCH=float(spec.rotor_pitch),
        ROTOR_R=float(rotor_r),
        DISK_AREA=disk_area,
        NB=int(spec.nb),
        BLADE_MASS=float(spec.blade_mass),
        ROTOR_AR=float(spec.rotor_ar),
        ROTOR_CLA=float(spec.rotor_cla),
        ROTOR_CD0=float(spec.rotor_cd0),
        ROTOR_K=float(spec.rotor_k),
        ROTOR_CT_SCALE=np.full(n_rotors, spec.bemt_thrust_calibration, dtype=float),
        ROTOR_CP_SCALE=np.full(n_rotors, spec.bemt_torque_calibration, dtype=float),
        ESC_THROTTLE_SCALE=np.asarray(spec.esc_throttle_scale, dtype=float),
        BEMT_ITERS=int(spec.bemt_iters),
        MU_MAX=float(spec.mu_max),
        LAMBDA_CLIMB_MAX=float(spec.lambda_climb_max),
        BATT_NS=int(spec.batt_ns),
        V_PACK_NOM=float(v_pack_nom),
        V_PACK_MAX=float(v_pack_max),
        V_PACK_MIN=float(v_pack_min),
        BATT_CAP=float(batt_cap),
        BATT_EFF=float(spec.batt_eff),
        BATT_IR=float(batt_ir),
        BATT_I_MAX=float(batt_i_max),
        OCV_POLY=ocv_poly,
        DOD_START=dod_start,
        DOD_END=dod_end,
        DOD_NOM=dod_nom,
        ESC_EFF=float(spec.esc_eff),
        I_MAX_MOTOR=float(i_max_motor),
        I_MAX_ESC_INPUT=float(i_max_esc_input),
        ESC_THROTTLE_CUTOFF=float(spec.esc_throttle_cutoff),
        MIXER_THROTTLE_MIN=float(spec.mixer_throttle_min),
        KE=float(ke),
        KT=float(kt),
        RM=float(rm),
        MOTOR_I_IDLE=float(spec.motor_i_idle),
        I_ROTOR=float(i_rotor),
        OMEGA_LOW=float(omega_low),
        OMEGA_TIP_LIMIT=float(omega_tip_limit),
        RPM_TIP_LIMIT=float(rpm_tip_limit),
        M_TIP_MAX=float(spec.m_tip_max),
        RHO=float(spec.rho),
        G=float(spec.g),
        DT=float(spec.dt),
        DRAG_K=float(drag_k),
        TAU_SLIDE=float(spec.tau_slide),
        PILOT_XY_SPEED=float(spec.pilot_xy_speed),
        TILT_MAX=tilt_max,
        ALPHA_ROLL=float(spec.alpha_roll),
        ALPHA_PITCH=float(spec.alpha_pitch),
        ALPHA_YAW=float(spec.alpha_yaw),
        ALPHA_ALT=float(spec.alpha_alt),
        CTRL_DELAY_S=float(spec.ctrl_delay_s),
        VIB_FREQ_HZ=float(spec.vib_freq_hz),
        VIB_GYRO_AMP=float(spec.vib_gyro_amp),
        DISK_MARGIN_MIN=float(spec.disk_margin_min),
        DRP_MAX_DB=float(spec.drp_max_db),
        DAMPING_MIN=float(spec.damping_min),
        DAMPING_MAX=float(spec.damping_max),
        THR_ENV_MAX=float(spec.thr_env_max),
        THR_ENV_MIN=float(max(0.25, spec.mixer_throttle_min + 0.03)),
        BATT_I_ENV_FRAC=float(spec.batt_i_env_frac),
        TILT_ENV_FRAC=float(spec.tilt_env_frac),
        POS_STEP_REF_M=float(spec.pos_step_ref_m),
        ZETA_POS_MIN=float(spec.zeta_pos_min),
        OMEGA_MAX_STATIC=float(omega_max_static),
        MAX_LIMIT_NAME=max_limit_name,
        RPM_MAX_STATIC=float(rpm_max_static),
        VX_MAX=vx_max,
        VY_MAX=vy_max,
        VZ_MAX=vz_max,
        YAW_ACCEL_MAX=yaw_accel_max,
        CT_HOVER=ct0,
        CP_HOVER=cp0,
        KF_HOVER=kf_hover,
        KQ_HOVER=kq_hover,
        MIXER_B=mixer_b,
        MIXER_PINV=mixer_pinv,
        OMEGA_HOVER=omega_hover,
        THROTTLE_HOVER=throttle_hover,
        OMEGA_ARM=omega_arm,
        THROTTLE_ARM=throttle_arm,
        RPM_HOVER=float(np.mean(omega_hover) * 60.0 / (2.0 * np.pi)),
        RPM_ARM=float(np.mean(omega_arm) * 60.0 / (2.0 * np.pi)),
        STATE0=state0,
        PROP_STATE0=prop_state0,
    )


DEFAULT_SPEC = VehicleSpec.default_calibrated()
DEFAULT_MODEL = build_aircraft_model(DEFAULT_SPEC)
