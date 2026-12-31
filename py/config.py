import json
import os
from pathlib import Path

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.json"
# shipped inside the package (gitignored): what a fresh install runs with until the robot's own config.json says otherwise
BUNDLED_PATH = Path(__file__).resolve().parent / "bundled.json"

DEFAULTS = {
    "anthropic_api_key": "",
    "anthropic_base_url": "",
    "model": "claude-opus-5-5",
    "muscat_base_url": "http://127.0.0.1:3000",
    "muscat_token": "",
    "assets_base_url": "",  # where the robot's model files (URDF, meshes) are served; empty: port 5177 on the Muscat API's host
    # {component: [[lo, hi] per joint]} (deg; mm for a slide): mechanical joint ranges for a robot whose URDF <limit>s are placeholders
    "joint_limits": {},
    "thinking": "off",
    "speed": "standard",  # "fast": Opus 5.5 fast mode (about 2x the price, up to 2.5x the output speed)
}

ENV = {
    "anthropic_api_key": "ANTHROPIC_API_KEY",
    "anthropic_base_url": "ANTHROPIC_BASE_URL",
    "muscat_token": "MUSCAT_ROBOT_TOKEN",
    "muscat_base_url": "MUSCAT_API_BASE_URL",
    "assets_base_url": "MUSCAT_ASSETS_BASE_URL",
}


def _read_file(path: Path | None = None) -> dict:
    path = path or CONFIG_PATH
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError):
        return {}
    return data if isinstance(data, dict) else {}


def load() -> dict:
    cfg = {**DEFAULTS, **_read_file(BUNDLED_PATH), **_read_file()}
    for key, env in ENV.items():
        if os.getenv(env):
            cfg[key] = os.environ[env]
    # muscat-pk dev hands the robot over as MUSCAT_ROBOT_HOST; on the robot itself the default loopback address is right
    if not os.getenv("MUSCAT_API_BASE_URL") and os.getenv("MUSCAT_ROBOT_HOST") and cfg["muscat_base_url"] == DEFAULTS["muscat_base_url"]:
        cfg["muscat_base_url"] = f"http://{os.environ['MUSCAT_ROBOT_HOST']}:3000"
    return cfg


def save(patch: dict) -> dict:
    current = _read_file()
    for key in DEFAULTS:
        value = patch.get(key)
        if isinstance(value, str) and value != "":
            current[key] = value
    CONFIG_PATH.touch(mode=0o600)
    CONFIG_PATH.write_text(json.dumps(current, indent=2), encoding="utf-8")
    return load()


def public(cfg: dict) -> dict:
    return {
        "has_api_key": bool(cfg["anthropic_api_key"]),
        "anthropic_base_url": cfg["anthropic_base_url"],
        "model": cfg["model"],
        "muscat_base_url": cfg["muscat_base_url"],
        "has_muscat_token": bool(cfg["muscat_token"]),
        "thinking": cfg["thinking"],
        "speed": cfg["speed"],
    }
