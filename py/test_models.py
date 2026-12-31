import json
import struct

import numpy as np

import models
import reach
import testdata

CUBE = [(x, y, z) for x in (0, .1) for y in (0, .1) for z in (0, .1)]
QUADS = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
TRIS = [(q[0], q[1], q[2]) for q in QUADS] + [(q[0], q[2], q[3]) for q in QUADS]
STL = b"\0" * 80 + struct.pack("<I", len(TRIS)) + b"".join(struct.pack("<12fH", 0, 0, 0, *CUBE[a], *CUBE[b], *CUBE[c], 0) for a, b, c in TRIS)


def _site(tmp_path, monkeypatch, meshes=()):
    """A models folder as the assets server lays it out, with rb5_850e_7axis in it; the cache goes to a folder of its own."""
    src = tmp_path / "models" / "rb5_850e_7axis"
    src.mkdir(parents=True)
    (src / "rb5_850e_7axis.urdf").write_text((testdata.MODELS / "rb5_850e_7axis" / "rb5_850e_7axis.urdf").read_text())
    for rel in meshes:
        (src / rel).parent.mkdir(parents=True, exist_ok=True)
        (src / rel).write_bytes(STL)
    monkeypatch.setattr(models, "sources", lambda cfg: [str(tmp_path / "models")])
    monkeypatch.setattr(models, "CACHE", tmp_path / "cache")
    monkeypatch.setattr(models, "_models", {})
    monkeypatch.setattr(models, "_asked", {})


def test_the_model_is_built_from_the_served_urdf_and_the_controller_ranges(tmp_path, monkeypatch):
    # the URDF names its meshes ./collision/linkN.stl; the files sit in meshes/collision (as on the real server)
    _site(tmp_path, monkeypatch, meshes=[f"meshes/collision/link{i}.stl" for i in (0, 3)])
    said, asked = [], []
    def limits(component):
        asked.append(component)
        if len(asked) == 1:
            raise TimeoutError("No reply before timeout=3.0")
        return [(-360.0, 360.0), (-360.0, 360.0), (-360.0, 360.0), (-150.0, 150.0), (-360.0, 360.0), (-360.0, 360.0), (-360.0, 360.0), (0.0, 0.0)]
    robot = testdata.robot("rb5_850e_7axis")
    m = models.kinematics(robot, dict, limits, said.append)
    assert m is not None and list(m.arms) == ["C500920"] and sorted(m.spheres) == ["link0", "link3"]
    assert m.user == {} and any("joint limits not read" in s for s in said)  # the controller did not answer: the URDF's ranges for now
    assert models.kinematics(robot, dict, limits, said.append) is m and asked == ["C500920"]  # the same model; not asked again right away
    monkeypatch.setattr(models, "_asked", {})
    assert models.kinematics(robot, dict, limits, said.append) is m and m.user["C500920"][3] == (-150.0, 150.0)
    assert m.facts()["arms"]["C500920"]["elbow_deg"] == 150  # the operator's limit, inside the URDF's 360
    assert abs(m.limit("base")[1] - m.by_name["base"]["lim"][1]) < 1e-3  # ±360 saved on the controller leaves the URDF's range as it is
    # a robot whose URDF limits are placeholders: its mechanical ranges come from config.json, and the operator's limit still narrows them
    monkeypatch.setattr(models, "_models", {})
    fixed = models.kinematics(robot, lambda: {"joint_limits": {"C500920": [[-400, 400], [-90, 90], [-360, 360], [-170, 170]]}}, limits, said.append)
    assert [round(float(np.degrees(fixed.limit(v)[1]))) for v in ("base", "shoulder", "elbow")] == [360, 90, 150]
    # the spheres were kept: a restart reads them back instead of the meshes
    kept = list((tmp_path / "cache").glob("rb5_850e_7axis-*.json"))
    assert len(kept) == 1 and sorted(json.loads(kept[0].read_text())["spheres"]) == ["link0", "link3"]
    monkeypatch.setattr(models, "_models", {})
    for f in (tmp_path / "models").rglob("*.stl"):
        f.unlink()
    assert sorted(models.kinematics(robot, dict, None, said.append).spheres) == ["link0", "link3"]


def test_robots_without_an_arm_or_a_urdf_get_no_model(tmp_path, monkeypatch):
    _site(tmp_path, monkeypatch)
    said = []
    amr = {"robot_model": "QD", "urdf": "d400", "components": {"QD": {"be_service": "amr", "joints": [], "tcp_joints": []}}}
    assert models.kinematics(amr, dict, None, said.append) is None and not said  # nothing to plan: not even looked up
    assert models.kinematics({**testdata.robot("rb5_850e_7axis"), "urdf": ""}, dict, None, said.append) is None
    gone = {**testdata.robot("rb5_850e_7axis"), "urdf": "nowhere"}
    assert models.kinematics(gone, dict, None, said.append) is None and len(said) == 1 and "nowhere" in said[0]
    assert models.kinematics(gone, dict, None, said.append) is None and len(said) == 1  # not looked for again on every call
    bare = models.kinematics(testdata.robot("rb5_850e_7axis"), dict, None, said.append)  # no meshes served: planned without the self-collision check
    assert bare is not None and bare.spheres == {} and not list((tmp_path / "cache").glob("*.json"))


def test_model_files_come_from_the_first_source_that_has_them(tmp_path):
    (tmp_path / "a" / "x").mkdir(parents=True)
    (tmp_path / "b" / "x").mkdir(parents=True)
    (tmp_path / "b" / "x" / "x.urdf").write_text("<robot/>")
    assert models.fetch([str(tmp_path / "a"), "http://127.0.0.1:9/models", str(tmp_path / "b")], "x/x.urdf", timeout=0.2) == b"<robot/>"
    for bad in ("../secret", "/etc/passwd", "x/../../y"):
        try:
            models.fetch([str(tmp_path / "b")], bad)
            raise AssertionError(bad)
        except FileNotFoundError:
            pass
    # the robot's assets server, the Docker host's (the plugin runs in a bridge-networked container on a dev PC), then the kit's copy
    assert models.sources({"muscat_base_url": "http://10.0.2.7:3000"})[-3:] == ["http://10.0.2.7:5177/models", "http://host.docker.internal:5177/models", models.KIT_MODELS]
    assert models.sources({"muscat_base_url": "http://10.0.2.7:3000", "assets_base_url": "https://rb-1.local/rb-assets/"})[-2:] == ["https://rb-1.local/rb-assets/models", models.KIT_MODELS]
    # a source that cannot be reached is skipped for a while rather than waited on for every file
    models._dead.clear()
    dead = "http://127.0.0.1:9/models"
    models.fetch([dead, str(tmp_path / "b")], "x/x.urdf", timeout=0.2)
    assert dead in models._dead
    try:
        models.fetch([dead], "x/x.urdf")
        raise AssertionError("a dead source was asked again")
    except FileNotFoundError as e:
        assert "looked in" in str(e)
    models._dead.clear()


def test_pedestal_height_is_remembered(tmp_path, monkeypatch):
    monkeypatch.setattr(models, "CACHE", tmp_path / "models")
    models.set_drop(testdata.load("rb5_850e_7axis"), 700)
    assert models._drops() == {"C500920": 700}
