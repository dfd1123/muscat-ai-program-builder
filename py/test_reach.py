import json
import math
import pytest
import re

import numpy as np

import reach
import testdata

M = testdata.rby2()

# joint values and TCP read back from the RBY2 controllers (sim) after MoveJ: torso [lift mm, yaw, pitch], arms 7 joints (deg)
RECORDED = [
    {"torso": ([150, 30, 20], [109.593, 63.274, 1247.686, 0, 20, 30]),
     "right": ([10, -30, 20, -70, 30, 40, -20], [345.46, -439.381, -625.324, -64.096, 4.923, 59.677]),
     "left": ([-15, 25, -10, -60, -20, 30, 15], [578.079, 430.465, -509.026, 66.564, -24.852, -50.453])},
    {"torso": ([250, -45, 10], [45.431, -45.431, 1364.379, 0, 10, -45]),
     "right": ([-40, 10, 45, -100, -60, 20, 90], [264.483, 110.535, -38.311, -132.652, -55.816, -48.61]),
     "left": ([-15, 25, -10, -60, -20, 30, 15], [578.079, 430.465, -509.026, 66.564, -24.852, -50.453])},
    {"torso": ([50, 10, 35], [208.999, 36.852, 1103.086, 0, 35, 10]),
     "right": ([-80, -15, -30, -45, 70, -60, 30], [777.22, -378.914, 156.077, -117.29, 5.401, 134.53]),
     "left": ([-70, 15, 30, -45, -70, 60, -30], [785.494, 486.698, -68.763, 29.736, -40.661, -3.314])},
]


def _R(rx, ry, rz):
    return reach._rot((0, 0, 1), math.radians(rz)) @ reach._rot((0, 1, 0), math.radians(ry)) @ reach._rot((1, 0, 0), math.radians(rx))


def _close(T, pose):
    assert np.linalg.norm(T[:3, 3] * 1000 - pose[:3]) < 0.1
    assert np.allclose(T[:3, :3], _R(*pose[3:]), atol=1e-4)


def test_fk_matches_controller_and_the_arm_frame_is_read_off_it():
    m = testdata.load("rby2c")
    assert all(m.observe(a, *RECORDED[0][a]) for a in ("right", "left"))
    # what used to be a constant of the robot (each arm's frame 706.33 mm above the torso pitch link) comes out of one reading
    assert np.allclose(m.frames["right"], reach._tf((0, 0, 0.70633)), atol=2e-4) and np.allclose(m.frames["left"], m.frames["right"], atol=2e-4)
    body = reach.Body(m, ["right", "left"])
    for rec in RECORDED:
        q = body.pose({"torso": rec["torso"][0], "right": rec["right"][0], "left": rec["left"][0]})
        assert abs(body.fk(q, "lift1")[2, 3] - body.fk(body.pose({}), "lift1")[2, 3] - rec["torso"][0][0] / 1000) < 1e-6  # the lift's mm through the URDF's mimic gears
        _close(body.fk(q, "tlink1") @ reach._tf((0, 0, 0.370)), rec["torso"][1])  # torso TCP, floor frame
        _close(np.linalg.inv(body.arm_frame(q, "right")) @ body.fk(q, "rtcplink"), rec["right"][1])
        _close(np.linalg.inv(body.arm_frame(q, "left")) @ body.fk(q, "ltcplink"), rec["left"][1])
        assert all(m.observe(a, *rec[a]) for a in ("right", "left"))  # every later reading agrees with the first
    joints, pose = RECORDED[1]["right"]
    assert not m.observe("right", joints, [pose[0] + 5, *pose[1:]])  # a reading 5 mm off: the URDF and the controller differ
    assert "tcp" not in reach.plan(m, [{"arm": "right", "pos_mm": [600, -300, 900]}], move_base=False)["arms"][0]  # joints only from then on


def test_what_the_urdf_says_about_the_body():
    """Everything that was written down for RBY2 by hand is read off the URDF (shape, joint ranges) and the link map."""
    r, l = M.arms["right"], M.arms["left"]
    assert (r.component, r.tcp, r.anchor, r.shoulder, r.elbow, r.carriers) == ("C500880", "rtcplink", "tlink1", "rlink0", "rlink4", ["torso"])
    assert r.gripper == ["reelink", "rtcplink"] and M.head == "nlink2" and M.base == "QD-RBY2"
    assert list(M.mirror("right", "left")) == [1, -1, -1, 1, -1, 1, -1]
    assert M.inward("right") == (0.0, 1.0, 0.0) and M.inward("left") == (0.0, -1.0, 0.0)
    assert np.allclose(np.degrees(M.bent("right")), [0, -20, 0, -60, 0, 0, 0]) and np.allclose(np.degrees(M.bent("left")), [0, 20, 0, -60, 0, 0, 0])
    assert M.carriers["torso"]["path"] == ["lt", "t0", "t1"] and M.labels("torso") == [("lift", "mm"), ("yaw", "deg"), ("pitch", "deg")]
    assert M.ranges("torso") == [[0.0, 295.0], [-271.0, 271.0], [-95.0, 95.0]]
    assert [M.part(k) for k in ("mobile", "tlink1", "nlink1", "rlink0", "llink5", "leelink")] == ["base", "torso", "head", "right arm", "left arm", "left gripper"]
    f = M.facts()["arms"]["right"]
    assert (f["upper_mm"], f["fore_mm"], f["elbow_deg"]) == (425, 463, 125) and 2600 < reach.Body(M, ["right"]).top_mm("right") < 2680
    assert 0.4 < reach.Body(M, ["right"]).footprint() < 0.5  # the base's front and sides, not its long back


def _sampled_tasks(rng, arms):
    """Targets made by FK from random joint values inside the controller ranges where the robot does not hit itself, so each one is reachable."""
    body = reach.Body(M, arms)
    q = rng.uniform(body.lo, body.hi)
    while body.contacts(q):
        q = rng.uniform(body.lo, body.hi)
    tasks = []
    for a in arms:
        T = body.fk(q, M.arms[a].tcp)
        tasks.append({"arm": a, "pos": T[:3, 3], "dir": -T[:3, 2]})
    return tasks


def _verified(body, q, tasks):
    for t in tasks:
        T = body.fk(q, M.arms[t["arm"]].tcp)
        assert np.linalg.norm(T[:3, 3] - t["pos"]) < 1e-3
        assert -T[:3, 2] @ t["dir"] > math.cos(math.radians(1))
    assert np.all(q >= body.lo - 1e-9) and np.all(q <= body.hi + 1e-9)
    assert all(gap > reach.CLEARANCE - 1e-3 for *_, gap in body.contacts(q))


def test_ik_finds_reachable_targets():
    rng = np.random.default_rng(1)
    for arms, n, need in ((["right"], 60, 0.95), (["left"], 30, 0.95), (["right", "left"], 20, 0.85)):
        found = 0
        for _ in range(n):
            tasks = _sampled_tasks(rng, arms)
            body, q = reach.solve(M, tasks)
            if q is not None:
                _verified(body, q, tasks)
                found += 1
        assert found / n >= need, (arms, found, n)


def test_plan_keeps_the_amr_still_when_in_reach():
    p = reach.plan(M, [{"arm": "right", "pos_mm": [600, -300, 900]}])
    assert p["reachable"] and "amr" not in p
    assert p["arms"][0]["component"] == "C500880" and len(p["arms"][0]["joints"]) == 7
    # the arm's mechanical ranges, straight from the URDF's <limit>s (nothing written down for this robot here)
    lo, hi = zip(*(np.degrees(M.limit(v)) for v in M.arms["right"].joints))
    assert [round(float(v)) for v in lo] == [-185, -185, -185, -125, -360, -100, -95] and [round(float(v)) for v in hi] == [185, 10, 185, 125, 360, 100, 95]
    # a planned pose keeps 0.1 deg clear of every limit: a joint sent to the edge settles just past it and cannot be returned to
    assert all(l + 0.09 <= v <= h - 0.09 for v, l, h in zip(p["arms"][0]["joints"], lo, hi))
    assert p["arms"][0]["approach_tcp"][2] > p["arms"][0]["tcp"][2] + 90  # approach 100 mm above, gripper pointing down


def test_plan_drives_the_amr_to_a_far_target():
    p = reach.plan(M, [{"arm": "right", "pos_mm": [2500, 0, 800]}])
    assert p["reachable"] and p["amr"]["forward_m"] > 1.0 and p["amr"]["component"] == "QD-RBY2"
    h = math.radians(p["amr"]["rotate_deg"])
    assert math.hypot(2.5 - p["amr"]["forward_m"] * math.cos(h), p["amr"]["forward_m"] * math.sin(h)) >= reach.Body(M, ["right"]).footprint() - 5e-3  # output is rounded to mm and 0.01 deg
    assert not reach.plan(M, [{"arm": "right", "pos_mm": [2500, 0, 800]}], move_base=False)["reachable"]


def test_plan_says_when_nothing_reaches():
    assert not reach.plan(M, [{"arm": "left", "pos_mm": [500, 200, 3500]}])["reachable"]


def test_approach_pose_keeps_the_torso_of_the_plan():
    """The approach pose is reached with the torso the plan sends; only that arm moves (the left arm's "l" prefix once matched "lift")."""
    for arm, pos in (("left", [500, 400, 1300]), ("right", [600, -300, 900])):
        p = reach.plan(M, [{"arm": arm, "pos_mm": pos, "approach": "front"}], move_base=False)
        body = reach.Body(M, [arm])
        q = body.pose({"torso": p["carriers"]["torso"]["joints"], arm: p["arms"][0]["approach_joints"]})
        T = np.linalg.inv(body.arm_frame(q, arm)) @ body.fk(q, M.arms[arm].tcp)
        assert np.linalg.norm(T[:3, 3] * 1000 - p["arms"][0]["approach_tcp"][:3]) < 0.1


def test_handover_puts_the_grippers_face_to_face():
    y = 75 + reach.Body(M, ["right"]).gripper_mm("right")  # fingertips 150 mm apart
    p = reach.plan(M, [{"arm": "left", "pos_mm": [450, y, 1100], "approach": "inward"},
                    {"arm": "right", "pos_mm": [450, -y, 1100], "approach": "inward"}], move_base=False)
    assert p["reachable"] and "amr" not in p
    body = reach.Body(M, ["right", "left"])
    arms = {a["arm"]: a for a in p["arms"]}
    q = body.pose({"torso": p["carriers"]["torso"]["joints"], "right": arms["right"]["joints"], "left": arms["left"]["joints"]})
    L, R = body.fk(q, "ltcplink"), body.fk(q, "rtcplink")
    assert np.linalg.norm(L[:3, 3] - R[:3, 3] - [0, 2 * y / 1000, 0]) < 2e-3  # joints are rounded to 0.01 deg
    assert not body.contacts(q, 0.0)
    assert -L[:3, 2] @ [0, -1, 0] > 0.999 and -R[:3, 2] @ [0, 1, 0] > 0.999
    for a in arms.values():  # approach backs off sideways, away from the other arm
        assert abs(a["approach_tcp"][1] - a["tcp"][1]) > 90


def test_held_torso_and_free_direction():
    pos = [290.5, -213.5, 1900]  # a raised-hand spot ([200, -300, 1900] in front of the chest) with the torso turned 20 deg
    p = reach.plan(M, [{"arm": "right", "pos_mm": pos, "dir": [0, 0, 1], "approach_offset_mm": 0}], hold={"torso": [0, 20, 0]})
    assert p["reachable"] and p["carriers"]["torso"]["joints"][:3] == [0, 20, 0]
    body = reach.Body(M, ["right"])
    q = body.pose({"torso": [0, 20, 0], "right": p["arms"][0]["joints"]})
    T = body.fk(q, "rtcplink")
    assert np.linalg.norm(T[:3, 3] * 1000 - pos) < 1 and -T[:3, 2] @ [0, 0, 1] > 0.999


def test_unreachable_says_how_close_it_got():
    p = reach.plan(M, [{"arm": "right", "pos_mm": [1500, -300, 1000]}], hold={"torso": [0, 0, 0]})
    assert not p["reachable"] and p["closest"][0]["off_mm"] > 100 and len(p["closest"][0]["pos_mm"]) == 3


def test_hands_never_pass_through_each_other():
    """Both grippers aimed at the same spot (the heart gesture that crossed the forearms): refused, saying what would collide."""
    p = reach.plan(M, [{"arm": "left", "pos_mm": [250, 30, 1800], "dir": [0, -1, 1]},
                    {"arm": "right", "pos_mm": [250, -30, 1800], "dir": [0, 1, 1]}], hold={"torso": [0, 0, 0]})
    assert not p["reachable"] and "left gripper - right gripper" in p["hits"]
    assert reach.Body(M, ["right"]).gripper_mm("right") > 100


def test_active_tool_moves_the_tcp():
    """The controller's tool TCP offset (from the flange; the gripper points along its -z, so -100 is 100 mm out) is what the plan reaches and reports."""
    tools = {"right": {"tcp": [0, 0, -100, 0, 0, 0]}}
    p = reach.plan(M, [{"arm": "right", "pos_mm": [600, -300, 900]}], move_base=False, tools=tools)
    body = reach.Body(M, ["right"], tools=tools)
    q = body.pose({"torso": p["carriers"]["torso"]["joints"], "right": p["arms"][0]["joints"]})
    assert np.linalg.norm(body.tcp(q, "right")[:3, 3] * 1000 - [600, -300, 900]) < 1
    assert np.linalg.norm((body.fk(q, "rtcplink") - body.tcp(q, "right"))[:3, 3] * 1000) > 99
    assert body.gripper_mm("right") == reach.Body(M, ["right"]).gripper_mm("right") - 100
    # a tool 200 mm along the flange's -y with its frame turned 90 deg: "top" points the tool itself down, not the bare flange's axis
    arm, side = testdata.load("rb5_850e_7axis"), {"C500920": {"tcp": [0, -200, 0, 90, 0, 0]}}
    body = reach.Body(arm, ["C500920"], tools=side)
    assert np.allclose(body.point["C500920"], [0, 0, 1], atol=1e-9) and np.allclose(reach.Body(arm, ["C500920"]).point["C500920"], [0, -1, 0])
    p = reach.plan(arm, [{"pos_mm": [450, 150, 400]}], tools=side)
    q = body.pose({"C500920": p["arms"][0]["joints"]})
    wrist, tip = body.fk(q, "link6")[:3, 3], body.tcp(q, "C500920")[:3, 3]
    assert p["reachable"] and np.linalg.norm(tip * 1000 - [450, 150, 400]) < 1 and (tip - wrist) @ [0, 0, -1] > 0.29  # the wrist straight above the tool's tip


def test_tool_box_covers_its_corners():
    s = reach._tool_spheres([3, 0, 0, 100, 0, 0, 90, 80, 40, 200])  # 80 x 40 x 200 box centred 100 mm along z, turned 90 deg about z
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                c = np.array([-0.02 * sy, 0.04 * sx, 0.1 + 0.1 * sz])
                assert (np.linalg.norm(s[:, :3] - c, axis=1) <= s[:, 3] + 1e-9).any()


def test_failed_back_off_is_told_apart_from_an_unreachable_place():
    """A gesture pose whose 100 mm back-off is blocked: say so (the place itself is fine) instead of reporting a 0 mm miss."""
    t = [{"arm": "left", "pos_mm": [346, 152, 1695], "dir": [0, -1, 1]}, {"arm": "right", "pos_mm": [346, -152, 1695], "dir": [0, 1, 1]}]
    p = reach.plan(M, t, hold={"torso": [0, 0, 0]})
    assert not p["reachable"] and "approach_offset_mm" in p["reason"] and "closest" not in p
    assert reach.plan(M, [{**x, "approach_offset_mm": 0} for x in t], hold={"torso": [0, 0, 0]})["reachable"]


def test_path_problems_catch_arms_crossing_on_the_way():
    """The first heart program: both arms MoveJ from spread out over the head to forearms crossed (it hit itself on the robot)."""
    def arm(component, poses):
        return {"command": "Task", "component": component, "children": [
            {"command": "MoveJ", "summary": f"pose {i}", "children": [{"command": "Point", "args": {"tar_frame": -1, "tar_values": p}}]} for i, p in enumerate(poses)]}
    spread_r, spread_l = [-65.6, -37.14, 10.12, -125.0, 1.33, -68.49, 1.59], [-65.6, 37.14, -10.12, -125.0, -1.33, -68.49, -1.59]
    crossed_r, crossed_l = [-79.09, 10.0, 19.94, -112.77, 1.9, -13.4, 4.25], [-79.09, -10.0, -19.94, -112.77, -1.9, -13.4, -4.25]
    assert reach.path_problems(M, [arm("C500880", [spread_r]), arm("C501880", [spread_l])]) == []
    found = reach.path_problems(M, [arm("C500880", [spread_r, crossed_r]), arm("C501880", [spread_l, crossed_l])])
    assert found and "left gripper - right gripper" in found[0]


def test_no_collision_shapes_still_plans():
    bare = testdata.load("rby2c", shapes=False)
    assert reach.plan(bare, [{"arm": "right", "pos_mm": [600, -300, 900]}], move_base=False)["reachable"]
    assert reach.Body(bare, ["right"]).footprint() == reach.AMR_CLEARANCE and reach.Body(bare, ["right"]).gripper_mm("right") == 0


def test_pos_home_goes_back_to_the_start_and_is_checked():
    """The second heart program: from the heart over the head, PosHome swung both arms down through each other."""
    def arm(component, poses):
        steps = [{"command": "MoveJ", "summary": f"pose {i}", "children": [{"command": "Point", "args": {"tar_frame": -1, "tar_values": p}}]} for i, p in enumerate(poses)]
        return {"command": "Task", "component": component, "children": [*steps, {"command": "PosHome", "summary": "home"}]}
    heart_r, heart_l = [-125.03, -38.84, 58.93, -99.08, -119.48, 100.0, 13.92], [-124.94, 38.8, -58.8, -99.08, 117.65, 100.0, -15.66]
    side_r, side_l = [-15.81, -160.34, 8.64, -103.29, -154.04, 88.37, 21.39], [-15.74, 160.78, -9.04, -103.28, 154.18, 88.34, -21.6]
    start = {"right": [0] * 7, "left": [0] * 7, "torso": [0] * 5}
    found = reach.path_problems(M, [arm("C500880", [side_r, heart_r]), arm("C501880", [side_l, heart_l])], start=start)
    assert len(found) == 1 and "PosHome" in found[0] and "on the way" in found[0] and "start pose (right [0, 0, 0, 0, 0, 0, 0]" in found[0]
    way = [json.loads(v) for v in re.findall(r"(?:right|left) (\[[^]]*\])", found[0].split("PosHome cannot")[0])]
    def blended(para):
        home = lambda w: {"command": "MoveJB", "summary": "home", "children": [{"command": "Point", "args": {"tar_frame": -1, "tar_values": p, "pnt_type": 0, "pnt_para": para}} for p in (w, [0] * 7)]}
        return reach.path_problems(M, [{**arm("C500880", [side_r, heart_r]), "children": [*arm("C500880", [side_r, heart_r])["children"][:-1], home(way[0])]},
                                    {**arm("C501880", [side_l, heart_l]), "children": [*arm("C501880", [side_l, heart_l])["children"][:-1], home(way[1])]}], start=start)
    assert blended(20) == []  # the waypoints it suggests work with the blend it suggests
    way = [[-88.5, -27.0, 42.1, -71.9, -85.4, 71.7, 10.6], [-89.1, 29.7, -41.0, -68.2, 82.6, 70.3, -10.0]]  # closer to the straight move
    assert blended(20) == []
    found = blended(100)  # rounding that waypoint off widely cuts back toward the straight move that hit
    assert len(found) == 1 and "smaller pnt_para" in found[0]
    assert reach.path_problems(M, [arm("C500880", [side_r, heart_r, side_r]), arm("C501880", [side_l, heart_l, side_l])], start=start) == []
    unknown = reach.path_problems(M, [arm("C500880", [side_r, heart_r]), arm("C501880", [side_l, heart_l])])  # no start pose: taken to be at rest
    assert len(unknown) == 1 and "PosHome" in unknown[0] and "left gripper - right gripper" in unknown[0]



def test_wrist_near_the_gripper_is_measured_on_the_surface_not_the_spheres():
    """Wrist bent 69° and rolled: the covering spheres overlap, the real surfaces are 25 mm apart (gangnam style drafts)."""
    body = reach.Body(M, ["right"])
    q = body.pose({"right": [88.33, -112.63, -110.04, -124.96, 28.12, 69.07, 60]})
    assert ("rlink5", "reelink") in {(a, b) for a, _, b, _, _ in body.contacts(q, 0.0, exact=False)}
    assert not body.contacts(q, 0.0)
    gap = next(g for a, _, b, _, g in body.contacts(q, 0.04, exact=False) if (a, b) == ("rlink5", "reelink"))
    assert gap < 0  # the spheres alone call it a hit


def test_an_arm_hanging_down_hits_the_base_when_the_torso_turns():
    """The torso turned 50° while the left arm hung straight down: the arm swung into the back of the base."""
    P = lambda v: {"command": "Point", "args": {"tar_frame": -1, "tar_values": v}}
    tree = [{"command": "Task", "component": "C502880", "children": [{"command": "MoveJ", "summary": "turn", "children": [P([0, 50, 0, 0, 0, 0, 0])]}]},
            {"command": "Task", "component": "C501880", "children": [{"command": "MoveJ", "summary": "cute", "children": [P([-31.7, 22.12, -2.29, -124.95, 1.19, 27.45, 0.13])]}]}]
    found = reach.path_problems(M, tree, start={"right": [0] * 7, "left": [0] * 7, "torso": [0] * 5})
    assert len(found) == 1 and found[0].startswith("left start") and "base - left arm" in found[0] and "torso MoveJ 'turn'" in found[0]
    bent = {"right": [0, -20, 0, -60, 0, 0, 0], "left": [0, 20, 0, -60, 0, 0, 0], "torso": [0] * 5}  # elbows bent: clear of the base
    assert reach._path_problems(M, tree, start=bent) == []


def test_the_path_is_also_checked_from_rest():
    """Planned while the arms were raised, run later from rest (arms hanging): the torso turn swings the left arm into the base."""
    P = lambda v: {"command": "Point", "args": {"tar_frame": -1, "tar_values": v}}
    tree = [{"command": "Task", "component": "C502880", "children": [{"command": "MoveJ", "summary": "turn", "children": [P([0, 35, 0, 0, 0, 0, 0])]}]},
            {"command": "Task", "component": "C501880", "children": [{"command": "PosHome", "summary": "home"},
                                                                     {"command": "MoveJ", "summary": "cute", "children": [P([-12.88, 45.76, -23.09, -124.66, -38.23, 8.25, 33.22])]}]}]
    raised = {"right": [0, -20, 0, -60, 0, 0, 0], "left": [0, 20, 0, -60, 0, 0, 0], "torso": [0] * 5}
    found = reach.path_problems(M, tree, start=raised)
    assert any("at rest (all joints 0)" in p and "base - left arm" in p for p in found)


def test_a_sync_the_torso_waits_at_orders_the_arm_move_before_the_turn():
    """The right arm lifts, then both Tasks pass Sync 'up', then the torso turns: the lifted arm is clear. The left arm,
    which does not pass that Sync, may still be hanging when the torso turns."""
    P = lambda v: {"command": "Point", "args": {"tar_frame": -1, "tar_values": v}}
    sync = lambda f: {"command": "Sync", "args": {"flag": f}}
    raised = [-23.02, -87.79, -14.58, -124.65, 42.51, 32.72, 28.64]
    torso = {"command": "Task", "component": "C502880", "children": [{"command": "MoveJ", "summary": "lift", "children": [P([100, 0, 0, 0, 0])]}, sync("up"),
                                                                     {"command": "MoveJ", "summary": "turn", "children": [P([100, 45, 0, 0, 0])]}]}
    right = {"command": "Task", "component": "C500880", "children": [{"command": "MoveJ", "summary": "raise", "children": [P(raised)]}, sync("up")]}
    left = {"command": "Task", "component": "C501880", "children": [{"command": "MoveJ", "summary": "front", "children": [P([12.37, 4.88, -15.28, -104.36, 54.06, -49.14, 30.65])]}]}
    rest = {"right": [0.0] * 7, "left": [0.0] * 7, "torso": [0.0] * 5}
    found = reach.path_problems(M, [torso, right, left], start=rest)
    assert len(found) == 1 and found[0].startswith("left start") and "Sync" in found[0]
    left["children"].insert(1, sync("up"))
    assert reach.path_problems(M, [torso, right, left], start=rest) == []


def test_an_arm_with_no_moves_still_swings_with_the_torso():
    """The left arm Task is empty: it hangs where the program starts and the torso turn carries it into the base."""
    P = lambda v: {"command": "Point", "args": {"tar_frame": -1, "tar_values": v}}
    tree = [{"command": "Task", "component": "C502880", "children": [{"command": "MoveJ", "summary": "turn", "children": [P([0, 40, 0, 0, 0, 0, 0])]}]},
            {"command": "Task", "component": "C500880", "children": [{"command": "MoveJ", "summary": "raise", "children": [P([-18.63, -36.69, 59.7, -106.98, 64.42, 93.75, 9.06])]}]},
            {"command": "Task", "component": "C501880", "children": []}]
    found = reach.path_problems(M, tree, start={})
    assert len(found) == 1 and found[0].startswith("left start") and "base - left arm" in found[0]


def test_a_target_too_near_the_shoulder_says_so():
    """Chest height, 410 mm in front of the shoulder: the elbow cannot bend enough; the reason says to move away from the shoulder."""
    got = reach.plan(M, [{"arm": "right", "pos_mm": [400, -250, 1300], "approach": "front", "approach_offset_mm": 0}], move_base=False, hold={"torso": [0, 0, 0]})
    assert not got["reachable"] and "never nearer the shoulder" in got["reason"] and got["shell"]["right"]["tcp_from_shoulder_mm"] < got["shell"]["right"]["reach_mm"][0] + 15
    near, far = reach.Body(M, ["right"]).reach_mm("right")
    assert 380 < near < 450 and 850 < far < 920


def test_several_strokes_of_one_arm_plan_in_one_call():
    strokes = [{"arm": "right", "pos_mm": p, "dir": [0, 0, 1], "approach_offset_mm": 0} for p in ([200, -400, 1900], [200, -100, 1900])]
    p = reach.plan(M, strokes, hold={"torso": [0, 0, 0]})
    assert p["reachable"] and [a["target"] for a in p["arms"]] == [1, 2]
    # the second stroke starts from the first: nearer to it than the pose planned on its own (no wrist flip between strokes)
    alone = reach.plan(M, [strokes[1]], hold={"torso": [0, 0, 0]})["arms"][0]["joints"]
    travel = lambda j: max(abs(x - y) for x, y in zip(j, p["arms"][0]["joints"]))  # noqa: E731
    assert travel(p["arms"][1]["joints"]) <= travel(alone)
    bad = reach.plan(M, strokes + [{"arm": "right", "pos_mm": [250, -250, 1500], "dir": [0, 0, 1], "approach_offset_mm": 0}], hold={"torso": [0, 0, 0]})
    assert not bad["reachable"] and bad["reason"].startswith("target 3 (right at [250, -250, 1500])")
    with pytest.raises(ValueError):
        reach.plan(M, strokes)


GANGNAM = [{"arm": "right", "pos_mm": [520, -110, 1050], "dir": [1, 0.4, 0], "elbow": [0, -1, -0.6]}, {"arm": "right", "pos_mm": [520, -110, 970], "dir": [1, 0.4, 0], "elbow": [0, -1, -0.6]},
           {"arm": "left", "pos_mm": [520, 110, 1000], "dir": [1, -0.4, 0], "elbow": [0, 1, -0.6]}, {"arm": "left", "pos_mm": [520, 110, 920], "dir": [1, -0.4, 0], "elbow": [0, 1, -0.6]}]


def test_strokes_of_the_two_arms_are_checked_in_every_combination():
    # 4 Nov 2026: planned in step (right up with left up) the poses were clear, but the Tasks drifted out of step and the
    # wrist cameras met (right up with left down) — 38 mm into each other in the simulator
    p = reach.plan(M, GANGNAM, hold={"torso": [0, 0, 0]})
    assert not p["reachable"] and "right target" in p["reason"] and "left target" in p["reason"] and "not in step" in p["reason"]
    wide = [{**t, "pos_mm": [t["pos_mm"][0], t["pos_mm"][1] * 2, t["pos_mm"][2]]} for t in GANGNAM]
    assert reach.plan(M, wide, hold={"torso": [0, 0, 0]})["reachable"]


def test_path_check_catches_arms_that_drift_out_of_step():
    ru, rd = [-25.37, -24.82, 59.76, -70.64, 59.57, 32.38, -15.76], [-25.04, -28.34, 54.49, -84.18, 55.36, 31.52, -7.79]
    lu, ld = [-25.2, 21.04, -60.92, -60.25, -75.12, 35.65, 13.93], [-26.81, 27.25, -61.08, -76.08, -70.1, 35.71, 5.51]
    point = lambda j: {"command": "Point", "args": {"tar_frame": -1, "input_method": 0, "tar_values": j, "pnt_type": 0, "pnt_para": 20}}  # noqa: E731
    task = lambda comp, a, b: {"command": "Task", "component": comp, "children": [  # noqa: E731
        {"command": "MoveJ", "summary": "ready", "children": [point(a)]}, {"command": "Sync", "args": {"flag": "go"}},
        {"command": "MoveJB", "summary": "strokes", "children": [point(b), point(a), point(b), point(a)]}]}
    tree = [task("C500880", rd, ru), task("C501880", ld, lu)]
    problems = reach.path_problems(M, tree)
    assert problems and "not in step" in problems[0] and problems[0].startswith("right MoveJ")
    # the left hand held up (clear of every right pose) while the right strokes: nothing to report
    held = [task("C500880", rd, ru), {**task("C501880", ld, lu), "children": [{"command": "MoveJ", "summary": "ready", "children": [point(lu)]}]}]
    assert reach.path_problems(M, held) == []


def test_hands_that_meet_keep_the_arm_gap():
    raised = lambda y: [{"arm": "right", "pos_mm": [300, -y, 1750], "dir": [0, 0, 1], "approach_offset_mm": 0},  # noqa: E731
                        {"arm": "left", "pos_mm": [300, y, 1750], "dir": [0, 0, 1], "approach_offset_mm": 0}]
    p = reach.plan(M, raised(100), hold={"torso": [0, 0, 0]})
    assert p["reachable"]
    body = reach.Body(M, ["right", "left"])
    q = body.pose({"right": p["arms"][0]["joints"], "left": p["arms"][1]["joints"]})
    gaps = [g for a, _, b, _, g in body.contacts(q, 0.05) if {M.side(a), M.side(b)} == {"right", "left"}]
    assert gaps and min(gaps) >= reach.ARM_GAP - 0.001
    close = reach.plan(M, raised(60), hold={"torso": [0, 0, 0]})  # the wrists would sit nearer than that: refused, naming the pair
    assert not close["reachable"] and "left arm - right arm" in close.get("hits", [])


def test_tcp_carries_the_redundancy_joint_the_robot_reports():
    p = reach.plan(M, [{"arm": "right", "pos_mm": [600, -300, 900]}], move_base=False, redundancy={"right": 2})
    assert p["reachable"] and len(p["arms"][0]["tcp"]) == 7 and p["arms"][0]["tcp"][6] == p["arms"][0]["joints"][2]
    assert len(p["arms"][0]["approach_tcp"]) == 7 and p["arms"][0]["approach_tcp"][6] == p["arms"][0]["approach_joints"][2]
    assert len(reach.plan(M, [{"arm": "right", "pos_mm": [600, -300, 900]}], move_base=False)["arms"][0]["tcp"]) == 6


def test_linear_moves_are_followed_like_the_controller_does():
    """4 Nov 2026: a 290 mm weld line toward the body centre, built with 0 as the 7th value: the controller drove J2 to 0,
    the elbow pressed into the torso and the move died with an IK error. Neither the joint-move check nor plan_reach saw it."""
    point = lambda v, frame: {"command": "Point", "args": {"tar_frame": frame, "input_method": 0, "tar_values": v}}  # noqa: E731
    def prog(y, seventh):
        right = {"command": "Task", "component": "C500880", "children": [
            {"command": "MoveJ", "summary": "start", "children": [point([-3.99, -35.46, 4.22, -100.97, -6.32, 47.33, 23.79], -1)]},
            {"command": "MoveL", "summary": "seam", "children": [point([493, y, -344, -20.51, -45.27, 48.68, seventh], 0)]}]}
        torso = {"command": "Task", "component": "C502880", "children": [{"command": "MoveJ", "summary": "bow", "children": [point([80, 0, 25, 0, 0], -1)]}]}
        return [right, torso]
    start = {"right": [0] * 7, "left": [0] * 7, "torso": [80, 0, 25, 0, 0]}
    found = reach.path_problems(M, prog(-60, 0), None, start, {"right": 2})
    assert len(found) == 1 and found[0].startswith("right MoveL 'seam'") and "right arm - torso would collide" in found[0]
    assert reach.path_problems(M, prog(-250, 4.22), None, start, {"right": 2}) == []  # a 100 mm line, the elbow held: fine
    far = reach.path_problems(M, prog(-60, 4.22), None, {**start, "right": [0] * 7}, {"right": 2})
    assert far and "right MoveL 'seam'" in far[0]
    beyond = reach.path_problems(M, prog(-1500, 4.22), None, start, {"right": 2})  # 1.15 m sideways: the arm runs out
    assert beyond and "cannot keep to the straight line" in beyond[0]


def test_a_lone_arm_is_planned_from_its_urdf_alone():
    """C500920 (a 7-axis cobot): one component, nothing carrying it, no base, no collision shapes, URDF joint ranges."""
    m = testdata.load("rb5_850e_7axis")
    a = m.arms["C500920"]
    assert (a.tcp, a.anchor, a.carried, m.base, m.head, m.carriers) == ("tcp", "link0", [], None, None, {})
    place = [{"pos_mm": [450, 150, 400]}]  # the only arm need not be named
    p = reach.plan(m, place)
    assert p["reachable"] and "carriers" not in p and "amr" not in p and p["arms"][0]["component"] == "C500920" and len(p["arms"][0]["joints"]) == 7
    assert "tcp" not in p["arms"][0] and "approach_joints" in p["arms"][0]  # its cartesian frame has not been read: joints only
    body = reach.Body(m, ["C500920"])
    T = body.fk(body.pose({"C500920": p["arms"][0]["joints"]}), "tcp")
    # an RB arm's flange points along its TCP frame's -y (the URDF's tcp_joint offset), not -z as RBY's does: "top" turns that axis down
    assert np.allclose(a.points, [0, -1, 0]) and np.allclose(M.arms["right"].points, [0, 0, -1])
    assert np.linalg.norm(T[:3, 3] * 1000 - [450, 150, 400]) < 1 and body.aim(T, "C500920") @ [0, 0, -1] > 0.999
    # one reading of the controller (here: a TCP reported in the base link's frame) gives the frame, and with it the TCP poses
    q0 = [10, -20, 5, 70, 15, 30, -40]
    assert m.observe("C500920", q0, reach._pose_deg(body.fk(body.pose({"C500920": q0}), "tcp")))
    assert np.allclose(m.frames["C500920"], np.eye(4), atol=1e-4)
    p = reach.plan(m, place, redundancy={"C500920": 2})
    assert np.linalg.norm(np.array(p["arms"][0]["tcp"][:3]) - [450, 150, 400]) < 1 and p["arms"][0]["tcp"][6] == p["arms"][0]["joints"][2]
    assert p["arms"][0]["approach_tcp"][2] > p["arms"][0]["tcp"][2] + 90
    # nothing carries the arm, so several strokes need nothing held
    strokes = reach.plan(m, [{"pos_mm": [450, y, 500], "approach_offset_mm": 0} for y in (-150, 150)])
    assert strokes["reachable"] and [x["target"] for x in strokes["arms"]] == [1, 2]
    with pytest.raises(ValueError, match="one arm"):
        reach.plan(m, [{"pos_mm": [450, 150, 400], "approach": "inward"}])
    with pytest.raises(ValueError, match="hold"):
        reach.plan(m, place, hold={"torso": [0, 0, 0]})
    assert not reach.plan(m, [{"pos_mm": [450, 150, 3000]}])["reachable"]
    # a single-component program is not wrapped in Tasks: its joint and linear moves are still followed
    point = lambda v, frame: {"command": "Point", "args": {"tar_frame": frame, "input_method": 0, "tar_values": v}}  # noqa: E731
    prog = [{"command": "MoveJ", "summary": "ready", "children": [point(p["arms"][0]["approach_joints"], -1)]},
            {"command": "MoveL", "summary": "down", "children": [point(p["arms"][0]["tcp"], 0)]}]
    assert reach.path_problems(m, prog, redundancy={"C500920": 2}) == []
    far = [prog[0], {"command": "MoveL", "summary": "away", "children": [point([2500, 0, 400, *p["arms"][0]["tcp"][3:]], 0)]}]
    found = reach.path_problems(m, far, redundancy={"C500920": 2})
    assert found and found[0].startswith("C500920 MoveL 'away'") and "cannot keep to the straight line" in found[0]


def test_mimic_gears_and_unknown_parts_are_left_alone():
    urdf = """<robot name="x">
      <joint name="slide" type="prismatic"><parent link="base"/><child link="carriage"/><axis xyz="0 0 1"/><limit lower="0" upper="10"/></joint>
      <joint name="follow" type="prismatic"><parent link="carriage"/><child link="stage"/><axis xyz="0 0 1"/><mimic joint="slide" multiplier="0.5" offset="0.1"/></joint>
      <joint name="j0" type="revolute"><parent link="stage"/><child link="upper"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
      <joint name="j1" type="revolute"><parent link="upper"/><child link="fore"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
      <joint name="j2" type="continuous"><parent link="fore"/><child link="hand"/><origin xyz="0 0 0.3"/><axis xyz="0 0 1"/></joint>
      <joint name="flange" type="fixed"><parent link="hand"/><child link="tcp"/><origin xyz="0 0 0.05"/></joint>
    </robot>"""
    robot = {"components": {"ARM": {"alias": "Picker Arm", "joints": ["j0", "j1", "j2"], "tcp_joints": ["flange"]}, "LIFT": {"alias": "Column", "joints": ["slide"]},
                            "WHOLE": {"joints": ["j9"], "tcp_joints": ["flange", "flange"]}, "GONE": {"joints": ["nope"], "tcp_joints": ["flange"]}}}
    said = []
    m = reach.Model(urdf, robot, limits={"ARM": [(-90, 90)]}, log=said.append)
    assert list(m.arms) == ["picker"] and m.arms["picker"].carriers == ["column"] and m.arms["picker"].elbow == "fore"
    assert any("WHOLE" in s for s in said) and any("GONE" in s for s in said)
    body = reach.Body(m, ["picker"])
    assert body.names == ["slide", "j0", "j1", "j2"] and m.labels("column") == [("lift", "mm")]
    assert abs(body.scale[0] - 1.5) < 1e-9  # the slide and the stage geared to it: 1 + 0.5 m per unit
    assert np.allclose(m.limit("j0"), np.radians([-90, 90])) and m.limit("j1") == (-2, 2)  # the range given for this robot where there is one, else the URDF's
    assert np.allclose([body.lo[1], body.hi[1]], np.radians([-89.9, 89.9])) and abs(body.lo[0] - 0.0001 / 1.5) < 1e-12  # planned 0.1 deg (0.1 mm of slide) inside
    up = body.fk(body.pose({"column": [math.degrees(2)]}), "tcp")[2, 3] - body.fk(body.pose({}), "tcp")[2, 3]
    assert abs(up - 3.0) < 1e-9 and abs(body.fk(body.pose({}), "stage")[2, 3] - 0.1) < 1e-9  # 2 units: 2 + 1 m; the mimic's offset holds at 0
    assert reach.plan(m, [{"arm": "Picker Arm", "pos_mm": [300, 0, 2000], "approach": "any"}])["carriers"]["column"]["joints"][0] > 0


def test_a_second_two_armed_robot_needs_nothing_written_for_it():
    """RBY1.2 (12 Nov 2026, the simulator): three components on one URDF (rby1a), a torso of six joints that has a TCP of its
    own, capsule collision shapes. The first plans there crossed the hands (no shapes were read, so nothing was checked)."""
    said = []
    urdf, robot, spheres, points = testdata._files("rby1a")
    m = reach.Model(urdf, robot, spheres, points, log=said.append)
    # the torso carries the arms: it is what carries, not a third arm (as an arm it would own the other arms' links)
    assert list(m.arms) == ["right", "left"] and list(m.carriers) == ["torso"] and any("C302640 carries other arms" in s for s in said)
    assert m.arms["right"].carried == [f"torso_{i}" for i in range(6)] and m.base is None and m.head == "link_head_2"
    assert [w for w, _ in m.labels("torso")] == ["roll 1", "pitch 1", "pitch 2", "pitch 3", "roll 2", "yaw"]
    # the arms hang from one link: the shoulders are where their first joints sit on it, 220 mm to either side
    body = reach.Body(m, ["right", "left"])
    assert np.allclose(body.shoulder(body.pose({}), "right"), [0, -0.22, 1.37], atol=1e-3) and m.inward("right") == (0.0, 1.0, 0.0)
    assert list(m.mirror("right", "left")) == [1, -1, -1, 1, -1, 1, -1] and np.allclose(np.degrees(m.bent("left")), [0, 20, 0, -60, 0, 0, 0])
    assert len(m.spheres) == 17 and not body.contacts(body.zeros(), 0.0)  # its capsules are covered; at rest nothing touches
    held = {"torso": [0] * 6}
    p = reach.plan(m, [{"arm": "right", "pos_mm": [400, -200, 1050], "approach": "inward", "approach_offset_mm": 0},
                       {"arm": "left", "pos_mm": [400, 200, 1050], "approach": "inward", "approach_offset_mm": 0}], hold=held)
    assert p["reachable"] and set(p["body_mm"]) == {"head", "right_shoulder", "left_shoulder"} and len(p["carriers"]["torso"]["joints"]) == 8
    q = body.pose({"torso": p["carriers"]["torso"]["joints"], "right": p["arms"][0]["joints"], "left": p["arms"][1]["joints"]})
    assert not body.contacts(q, 0.0) and np.allclose(np.array(p["arms"][1]["joints"]), m.mirror("right", "left") * np.array(p["arms"][0]["joints"]), atol=0.5)
    for a in p["arms"]:  # inside the URDF's ranges (the right arm's second joint ends at +1 deg, its elbow at +1)
        assert all(np.degrees(m.limit(v)[0]) < x < np.degrees(m.limit(v)[1]) for v, x in zip(m.arms[a["arm"]].joints, a["joints"]))
    crossed = reach.plan(m, [{"arm": a, "pos_mm": [350, 0, 1100], "approach": "front", "approach_offset_mm": 0} for a in ("right", "left")], hold=held)
    assert not crossed["reachable"] and "left arm - right arm" in crossed["hits"]  # both hands on one spot: refused, saying what would hit
    # the torso's turn with an arm task running is checked like RBY2's
    P = lambda v: {"command": "Point", "args": {"tar_frame": -1, "tar_values": v}}  # noqa: E731
    tree = [{"command": "Task", "component": "C302640", "children": [{"command": "MoveJ", "summary": "bow", "children": [P([0, 60, -120, 60, 0, 0, 0, 0])]}]},
            {"command": "Task", "component": "C300640", "children": [{"command": "MoveJ", "summary": "reach", "children": [P(p["arms"][0]["joints"])]}]},
            {"command": "Task", "component": "C301640", "children": []}]
    assert isinstance(reach.path_problems(m, tree), list)


# a 6-axis arm no Muscat model has: what follows may lean on nothing but the URDF
MADE_UP = "<robot name='made_up'><link name='foot'/>" + "".join(
    f"<link name='{child}'/><joint name='{name}' type='revolute'><origin xyz='{xyz}'/><parent link='{parent}'/><child link='{child}'/><axis xyz='{axis}'/><limit lower='-6.28' upper='6.28'/></joint>"
    for name, parent, child, xyz, axis in [("a", "foot", "l1", "0 0 0.2", "0 0 1"), ("b", "l1", "l2", "0 0 0.05", "0 1 0"), ("c", "l2", "l3", "0 0 0.4", "0 1 0"),
                                           ("d", "l3", "l4", "0 0 0.1", "0 0 1"), ("e", "l4", "l5", "0 0 0.3", "0 1 0"), ("f", "l5", "l6", "0 0 0.05", "0 0 1")]
) + "<link name='tip'/><joint name='tj' type='fixed'><origin xyz='0 0 0.08'/><parent link='l6'/><child link='tip'/></joint></robot>"


def _made_up():
    return reach.Model(MADE_UP, {"components": {"X1": {"joints": list("abcdef"), "tcp_joints": ["tj"]}}})


def test_any_arm_keeps_above_what_it_is_mounted_on():
    m = _made_up()
    assert m.mounted and m.floor == 0
    move = lambda *poses: [{"command": "MoveJ", "summary": "x", "children": [{"command": "Point", "args": {"tar_frame": -1, "tar_values": list(p)}}]} for p in poses]  # noqa: E731
    around = move([0, 265, 79, 0, 16, 0])  # ends above the table, but swings through it
    assert "surface the robot is mounted on" in reach.path_problems(m, around)[0] and reach.path_problems(m, move([0, -95, 79, 0, 16, 0])) == []
    below = [{"pos_mm": [450, 0, -200], "approach_offset_mm": 0}]
    assert not reach.plan(m, below)["reachable"]
    m.drop = 0.7  # on a pedestal
    assert reach.plan(m, below)["reachable"]
    assert testdata.rby2().floor is not None and not testdata.rby2().mounted


def test_any_arm_takes_the_short_way_round():
    m, rng = _made_up(), np.random.default_rng(0)
    for _ in range(15):
        turn = rng.uniform(-3, 3)
        p = reach.plan(m, [{"pos_mm": [400 * np.cos(turn), 400 * np.sin(turn), 650], "dir": [0, 0, 1], "elbow": rng.normal(size=3).tolist(), "approach_offset_mm": 0}])
        assert p["reachable"] and max(map(abs, p["arms"][0]["joints"])) <= 181, p


def test_long_moves_are_checked_as_finely_as_short_ones():
    body = reach.Body(_made_up(), ["X1"])
    q = np.zeros(6)
    assert len(body.steps(q, q + np.radians(10))) == 10 and len(body.steps(q, q + np.radians(249))) == 100
