"""Preflight without importing ONNX Runtime or opening serial devices."""
import hashlib
import math
from pathlib import Path
from delivery_base.slip import SCHEMA


def validate_export(model_type, model_path, scaler, track_width_m, wheel_radius_m, skid_steer_chi, dt):
    if model_type not in ("narx", "gru"):
        raise ValueError("Unsupported model type")
    if scaler.get("data_source") != "real" or scaler.get("label_schema") != SCHEMA:
        raise ValueError("Live estimation requires a real-data v2 export. Placeholder rejected.")
    expected = scaler.get("model_sha256", {}).get(model_type)
    if hashlib.sha256(Path(model_path).read_bytes()).hexdigest() != expected:
        raise ValueError("Model and scaler hash mismatch")
    for key, value in (("track_width_m", track_width_m), ("wheel_radius_m", wheel_radius_m),
                       ("skid_steer_chi", skid_steer_chi), ("dt", dt)):
        if not (value > 0 and math.isfinite(value) and math.isclose(scaler[key], value, rel_tol=1e-6)):
            raise ValueError(f"Deployment geometry or sample time mismatch: {key}")
