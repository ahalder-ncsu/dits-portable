"""Save/load workspace store (.ditsproj) across all 7 Digital Twin steps."""

from dataclasses import asdict, dataclass, field
import hashlib
import json
from pathlib import Path
import shutil
import time
from typing import Any

from ae352.configuration import ControllerSettings, json_ready
from ae352.optimization import optimizer_summary
from ae352.vehicle_spec import EnvironmentConfig, VehicleSpec


SCHEMA_VERSION = 1


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


@dataclass
class StepStatus:
    """Completion and artifact metadata tracked per step."""

    completed: bool = False
    passed: bool = False
    summary: str = ""
    updated_at: float = 0.0
    artifacts: dict[str, str] = field(default_factory=dict)


@dataclass
class ProjectState:
    """Complete serializable state for a Digital Twin project workspace."""

    name: str = "DITS Project"
    current_step: int = 1
    vehicle: dict[str, Any] = field(default_factory=lambda: VehicleSpec.default_calibrated().to_dict())
    environment: dict[str, Any] = field(default_factory=lambda: EnvironmentConfig().to_dict())
    tuning: dict[str, Any] = field(default_factory=lambda: {
        "alphas": [0.5, 0.5, 0.5, 0.5],
        "xy_max": 3.0,
        "climb_max": 1.409521484375,
        "yaw_max_deg": 31.8017578125,
        "tilt_max_deg": 25.0,
        "autoland_v": 36.0,
        "bms_src": 0,
    })
    controller_config_path: str = ""
    controller_config_version: str = ""
    sitl_vectors_dir: str = ""
    firmware_px4_path: str = ""
    firmware_build_sha: str = ""
    motor_mapping: dict[str, Any] = field(default_factory=lambda: {
        "props_removed_signed": False,
        "channels": list(range(1, 9)),
        "directions_verified": [False] * 8,
    })
    load_cell_calibration: dict[str, Any] = field(default_factory=lambda: {
        "rig_confirmed": False,
        "leg_positions_m": [[0.65, 0.45], [0.65, -0.45], [-0.65, 0.45], [-0.65, -0.45]],
        "tare_counts": [0.0, 0.0, 0.0, 0.0],
        "scale_n_per_unit": [1.0, 1.0, 1.0, 1.0],
    })
    steps: dict[str, dict[str, Any]] = field(
        default_factory=lambda: {str(i): asdict(StepStatus()) for i in range(1, 8)}
    )


class ProjectStore:
    """Reads and writes atomic `.ditsproj` project directories."""

    def __init__(self, root: Path | None = None):
        self.root = Path(root) if root is not None else None
        self.state = ProjectState()

    @property
    def manifest_path(self) -> Path | None:
        return (self.root / "manifest.json") if self.root is not None else None

    def vehicle_spec(self) -> VehicleSpec:
        return VehicleSpec.from_dict(self.state.vehicle)

    def environment_config(self) -> EnvironmentConfig:
        return EnvironmentConfig.from_dict(self.state.environment)

    def mark_step(self, step: int, *, passed: bool, summary: str, artifacts: dict[str, Path | str] | None = None) -> None:
        key = str(step)
        copied: dict[str, str] = {}
        if artifacts:
            for label, src in artifacts.items():
                src_path = Path(src)
                if self.root is not None and src_path.exists() and src_path.is_file():
                    dest_dir = self.root / f"step{step}"
                    dest_dir.mkdir(parents=True, exist_ok=True)
                    dest = dest_dir / src_path.name
                    if src_path.resolve() != dest.resolve():
                        shutil.copy2(src_path, dest)
                    copied[label] = str(dest.relative_to(self.root))
                else:
                    copied[label] = str(src_path)
        prev = self.state.steps.get(key, {})
        merged = {**prev.get("artifacts", {}), **copied}
        self.state.steps[key] = asdict(StepStatus(
            completed=True,
            passed=bool(passed),
            summary=summary,
            updated_at=time.time(),
            artifacts=merged,
        ))
        if self.root is not None:
            self.save(self.root)

    def save(self, target_dir: Path | str | None = None) -> Path:
        dest = Path(target_dir) if target_dir is not None else self.root
        if dest is None:
            raise ValueError("Specify a project directory to save")
        dest.mkdir(parents=True, exist_ok=True)
        self.root = dest
        payload = {
            "schema_version": SCHEMA_VERSION,
            "saved_at": time.time(),
            "state": json_ready(asdict(self.state)),
        }
        canonical = json.dumps(payload["state"], sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        payload["state_sha256"] = hashlib.sha256(canonical).hexdigest()
        tmp = dest / "manifest.json.tmp"
        tmp.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n")
        tmp.replace(dest / "manifest.json")
        return dest

    @classmethod
    def load(cls, project_dir: Path | str) -> "ProjectStore":
        root = Path(project_dir)
        manifest = root / "manifest.json"
        if not manifest.is_file():
            raise ValueError(f"Missing project manifest: {manifest}")
        doc = json.loads(manifest.read_text())
        if doc.get("schema_version") != SCHEMA_VERSION:
            raise ValueError("Unsupported .ditsproj schema version")
        raw_state = doc.get("state")
        if not isinstance(raw_state, dict):
            raise ValueError("Malformed project manifest state")
        canonical = json.dumps(raw_state, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        if hashlib.sha256(canonical).hexdigest() != doc.get("state_sha256"):
            raise ValueError("Project manifest checksum mismatch (corrupted or modified file)")
        store = cls(root)
        valid = {k: v for k, v in raw_state.items() if k in ProjectState.__dataclass_fields__}
        store.state = ProjectState(**valid)
        # Validate vehicle & environment immediately on load.
        store.vehicle_spec().validate()
        store.environment_config()
        return store

    def save_optimized_config(self, settings: ControllerSettings, inner: dict, outer: dict) -> Path:
        if self.root is None:
            raise ValueError("Save project folder first before exporting optimized configuration")
        step1_dir = self.root / "step1"
        step1_dir.mkdir(parents=True, exist_ok=True)
        cfg_path = step1_dir / "ae352_config.v1.json"
        # The exported document embeds the full vehicle spec (including ESC scales) and derived constants.
        spec = self.vehicle_spec()
        from ae352.vehicle_spec import build_aircraft_model
        model = build_aircraft_model(spec)
        payload = {
            "schema_version": SCHEMA_VERSION,
            "vehicle_spec": spec.to_dict(),
            "aircraft": model.constants_dict(),
            "controller": json_ready(asdict(settings)),
        }
        ver = hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
        doc = {**payload, "configuration_version": ver, "optimizer_diagnostics": json_ready(optimizer_summary(inner, outer))}
        cfg_path.write_text(json.dumps(doc, indent=2, sort_keys=True, allow_nan=False) + "\n")
        self.state.controller_config_path = str(cfg_path)
        self.state.controller_config_version = ver
        n = len(spec.rotor_rot)
        self.state.motor_mapping["channels"] = list(range(1, n + 1))
        if len(self.state.motor_mapping.get("directions_verified", [])) != n:
            self.state.motor_mapping["directions_verified"] = [False] * n
        self.mark_step(1, passed=True, summary=f"Optimized {spec.name} ({n} rotors)", artifacts={"config": cfg_path})
        return cfg_path

    def cache_firmware_artifact(self, px4_path: Path | str, build_sha: str) -> Path:
        src = Path(px4_path)
        if not src.is_file():
            raise ValueError(f"Firmware file not found: {src}")
        self.state.firmware_build_sha = build_sha
        if self.root is not None:
            dest_dir = self.root / "firmware"
            dest_dir.mkdir(parents=True, exist_ok=True)
            dest = dest_dir / src.name
            if src.resolve() != dest.resolve():
                shutil.copy2(src, dest)
            self.state.firmware_px4_path = str(dest)
            (dest_dir / "firmware.sha256").write_text(f"{_sha256_file(dest)}  {dest.name}\nbuild_sha={build_sha}\n")
            self.save()
            return dest
        self.state.firmware_px4_path = str(src)
        return src
