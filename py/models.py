"""The robot's kinematic model for reach.py, put together from what Muscat already has for every robot:

- which URDF it is, each component's joint order and TCP joint: the link map (program.robot_info: urdf, joints, tcp_joints)
- the URDF and its collision meshes: the files the 3D view loads, <robot>:5177/models/<urdf>/<urdf>.urdf (assets server)
- joint ranges: the URDF's <limit> (the mechanical range), narrowed by the limit the operator saved on each controller
  (read_limits: call_config_robotarm's Joint Kinematic Limit) — the controller applies both. A URDF whose limits are
  placeholders can be corrected per robot with config.json's joint_limits {component: [[lo, hi], ...]}.

Nothing is bundled per robot. The spheres covering the collision meshes are made once per URDF and kept on disk.
"""

import hashlib
import json
import os
import posixpath
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Callable
from pathlib import Path

import collision
import reach

ASSETS_PORT = 5177  # rb-assets: serves /models next to the Muscat API
# the plugin kit's public copy of the models (what its preview host loads): the last resort when the robot serves none
KIT_MODELS = "https://rainbow-deploy.s3.ap-northeast-2.amazonaws.com/muscat-plugin-kit/models"
CACHE = Path(os.getenv("RB_PLUGIN_DATA_DIR") or Path(__file__).resolve().parent.parent) / "models"
RETRY_S = 60  # a robot that did not answer (no URDF, no joint ranges) is asked again after this long, not on every call

_lock = threading.Lock()
_models: dict = {}  # what the robot is (model, URDF, components) -> reach.Model
_asked: dict = {}  # the same, or (that, component) -> when it last failed to answer
_dead: dict = {}  # source -> when it last could not be reached: skipped for RETRY_S, so 20 meshes do not each wait on it


def sources(cfg: dict) -> list[str]:
    """Where model files are looked for, in order: a local folder (MUSCAT_MODELS_DIR, or the plugin kit's cache on a
    development PC), the robot's assets server (assets_base_url, else port 5177 on the Muscat API's host; from inside a
    bridge-networked container that is the Docker host, not loopback), then the kit's public copy."""
    local = [d for d in (os.getenv("MUSCAT_MODELS_DIR"), str(Path.home() / ".muscat-pk" / "models")) if d and Path(d).is_dir()]
    host = urllib.parse.urlsplit(cfg.get("muscat_base_url") or "").hostname or "127.0.0.1"
    served = [cfg["assets_base_url"]] if cfg.get("assets_base_url") else [f"http://{h}:{ASSETS_PORT}" for h in dict.fromkeys((host, "host.docker.internal"))]
    return [*local, *(s.rstrip("/") + "/models" for s in served), KIT_MODELS]


def fetch(srcs: list[str], rel: str, timeout: float = 20) -> bytes:
    """The model file at rel (e.g. "rby2c/rby2c.urdf") from the first source that has it."""
    rel = posixpath.normpath(rel)
    if rel.startswith(("..", "/")):
        raise FileNotFoundError(rel)
    for src in srcs:
        if time.time() - _dead.get(src, 0) < RETRY_S:
            continue
        try:
            if "://" not in src:
                return (Path(src) / rel).read_bytes()
            with urllib.request.urlopen(f"{src}/{urllib.parse.quote(rel)}", timeout=timeout) as r:  # noqa: S310 (the robot's own assets server)
                if not (r.headers.get("content-type") or "").startswith("text/html"):  # a web server may answer a missing file with its index page
                    return r.read()
        except urllib.error.HTTPError:  # the server is there, the file is not
            continue
        except (OSError, ValueError):
            if "://" in src:
                _dead[src] = time.time()
            continue
    raise FileNotFoundError(f"{rel} (looked in {', '.join(srcs)})")


def _shapes(name: str, urdf: str, srcs: list[str], log) -> tuple[dict | None, dict | None]:
    """The spheres and surface points covering the URDF's collision meshes (collision.spheres), from disk when this URDF
    was done before. No mesh to be had: (None, None) — the robot is then planned without the self-collision check."""
    # ponytail: keyed by the URDF's text; a mesh replaced without touching the URDF needs the cache file removed
    path = CACHE / f"{name}-{hashlib.sha1(urdf.encode()).hexdigest()[:12]}.json"  # noqa: S324 (a cache key)
    try:
        saved = json.loads(path.read_text())
        return saved["spheres"], saved["points"]
    except (OSError, ValueError, KeyError):
        pass

    def read(filename: str) -> bytes:
        try:
            return fetch(srcs, f"{name}/{filename}")
        except FileNotFoundError:  # some URDFs name the mesh folder loosely; the files sit in meshes/collision
            return fetch(srcs, f"{name}/meshes/collision/{posixpath.basename(filename)}")
    t0 = time.time()
    spheres, points = collision.spheres(urdf, read, lambda m: log(f"{name}: {m}"))
    if not spheres:
        log(f"{name}: no collision meshes to be had: planned without the self-collision check")
        return None, None
    log(f"{name}: collision spheres for {len(spheres)} links in {time.time() - t0:.1f}s")
    try:
        CACHE.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".part")
        tmp.write_text(json.dumps({"spheres": spheres, "points": points}, separators=(",", ":")))
        tmp.replace(path)
    except OSError as e:
        log(f"{name}: collision spheres not kept ({e})")
    return spheres, points


def _drops() -> dict:
    try:
        got = json.loads((CACHE.parent / "mount.json").read_text())
        return got if isinstance(got, dict) else {}
    except (OSError, ValueError):
        return {}


def set_drop(m: reach.Model, mm: float) -> None:
    """Keep how far under its mounting surface the arm may go (a pedestal), per component."""
    m.drop = max(0.0, float(mm)) / 1000
    CACHE.parent.mkdir(parents=True, exist_ok=True)
    (CACHE.parent / "mount.json").write_text(json.dumps({**_drops(), **{a.component: m.drop * 1000 for a in m.arms.values()}}))


def kinematics(robot: dict, cfg: Callable[[], dict], read_limits: Callable[[str], list] | None = None, log=print) -> reach.Model | None:
    """The model of the robot program.robot_info describes; None when it has no arm to plan (no URDF named, no component
    with a TCP) or its URDF cannot be had right now. Built once per robot; joint ranges the controllers did not give yet
    are asked for again on later calls."""
    comps = {c: v for c, v in (robot.get("components") or {}).items() if isinstance(v, dict)}
    name = robot.get("urdf")
    if not name or not any(v.get("tcp_joints") for v in comps.values()):
        return None
    key = json.dumps([robot.get("robot_model"), name, {c: [v.get("joints"), v.get("tcp_joints"), v.get("alias"), v.get("be_service")] for c, v in comps.items()}], sort_keys=True)
    with _lock:
        m = _models.get(key)
        if m is None:
            if time.time() - _asked.get(key, 0) < RETRY_S:
                return None
            try:
                srcs = sources(cfg())
                urdf = fetch(srcs, f"{name}/{name}.urdf", timeout=5).decode()
                spheres, points = _shapes(name, urdf, srcs, log)
                given = cfg().get("joint_limits")
                m = _models[key] = reach.Model(urdf, robot, spheres, points, given if isinstance(given, dict) else None, log=lambda s: log(f"[ai-program] {s}"))
                if m.mounted:
                    m.drop = float(_drops().get(next(iter(m.arms.values())).component) or 0) / 1000
                log(f"[ai-program] kinematic model {name}: arms {list(m.arms)}, carried by {list(m.carriers)}, base {m.base}")
            except Exception as e:  # noqa: BLE001
                _asked[key] = time.time()
                log(f"[ai-program] no kinematic model for {robot.get('robot_model')} ({name}): {e}")
                return None
        for cid in {a.component for a in m.arms.values()} | {c["component"] for c in m.carriers.values()}:
            if read_limits and cid not in m.user and time.time() - _asked.get((key, cid), 0) >= RETRY_S:
                try:
                    lims = [r for r in read_limits(cid)]
                    if not any(lo < hi for lo, hi in lims):
                        raise ValueError(f"no ranges in {lims}")
                    m.set_user_limits(cid, lims)
                    log(f"[ai-program] {cid} operator joint limits from its controller: {lims}")
                except Exception as e:  # noqa: BLE001
                    _asked[key, cid] = time.time()
                    log(f"[ai-program] {cid} operator joint limits not read ({e}): planned inside the mechanical ranges for now")
        return m
