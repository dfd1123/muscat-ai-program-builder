"""Regression cases for the AI program builder. Each case is real operator phrasing from the chat logs.

A check takes the run result and returns a failure reason, or None when it passes.
"""

import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

FIXTURES = Path(__file__).parent / "fixtures"


def fixture(name: str):
    return json.loads((FIXTURES / name).read_text())


@dataclass
class Result:
    replies: list[str]
    drafts: list  # draft tree after each turn (None when the turn produced none)
    dryruns: list
    error: str | None
    catalog: dict
    turns: list = field(default_factory=list)  # raw model/tool messages per turn, for debugging
    usage: list = field(default_factory=list)  # tokens per turn (Chat.usage)

    @property
    def reply(self) -> str:
        return self.replies[-1] if self.replies else ""

    @property
    def draft(self):
        return self.drafts[-1] if self.drafts else None


@dataclass
class Case:
    name: str
    turns: list[str]
    checks: list[Callable[[Result], str | None]]
    current: str | None = None  # fixture file with the program already on the Program page
    programs: dict = field(default_factory=lambda: fixture("programs.json"))
    robot: dict = field(default_factory=lambda: fixture("robot.json"))
    catalog: str = "catalog.json"  # fixture file: what the Program page sends for this robot kind
    category: str = "manipulate"  # SDK roots to resolve funcNames against
    scope: dict | None = None  # {robotModel, taskId?}: the component picked in the UI / the Program-page tab
    pose: dict | None = None  # what get_current_pose returns (the robot is not connected in eval)
    amr_map: str | None = None  # fixture file with the AMR service's answers {path: reply} (its maps, goals, pose)


# ---- helpers -------------------------------------------------------------

def walk(tree):
    for n in tree or []:
        yield n
        yield from walk(n.get("children"))


def find(tree, command):
    return [n for n in walk(tree) if n.get("command") == command]


def one(tree, command):
    found = find(tree, command)
    return found[0] if len(found) == 1 else None


def args(node):
    return (node or {}).get("args") or {}


def refs(values, name):
    return isinstance(values, list) and len(values) == 7 and all(v == f"{name}[{i}]" for i, v in enumerate(values))


def shape(tree, catalog: dict | None = None, parent_args: dict | None = None):
    """What the Program page ends up with: catalog default args merged under the step's args, $parent.* resolved, null args dropped, host-only fields ignored."""
    out = []
    for n in tree or []:
        defaults = ((catalog or {}).get(n.get("command")) or {}).get("defaultData") or {}
        merged = {**(defaults.get("args") or {}), **(n.get("args") or {})}
        for k, v in merged.items():
            if isinstance(v, str) and v.startswith("$parent."):
                merged[k] = (parent_args or {}).get(v[len("$parent."):])
        if n.get("command") == "Script":
            merged.pop("contents", None)  # editor guide text; GENERAL mode runs general_contents
        out.append({"command": n.get("command"), "args": {k: v for k, v in merged.items() if v is not None}, "children": shape(n.get("children") or [], catalog, merged)})
    return out


def key(node, catalog=None):
    return json.dumps(shape([node], catalog)[0], sort_keys=True)


# ---- checks --------------------------------------------------------------

def no_draft(r: Result):
    return None if r.draft is None else "should ask instead of building"


def has_draft(r: Result):
    return None if r.draft else "no program was built"


def dryrun_ok(r: Result):
    bad = [d for d in r.dryruns if not d.get("ok")]
    return f"dry run failed: {bad[-1]['problems'][:3]}" if r.draft and r.dryruns and not r.dryruns[-1].get("ok") else None


ASKS = re.compile(r"\?|주세요|주시겠|알려|말씀")
INTERNAL = re.compile(r"tar_frame|input_method|funcName|tar_values|RB_POINT_REF|\bcount\b\s*[:=]\s*-1", re.IGNORECASE)


def plain_reply(r: Result):
    for t in r.replies:
        if "**" in t or "```" in t:
            return "reply uses markdown"
        if INTERNAL.search(t):
            return "reply exposes internal values"
    return None


def no_error(r: Result):
    return r.error


GLOBAL = [no_error, plain_reply, dryrun_ok]


def kept(base_fixture: str):
    base = fixture(base_fixture)

    def check(r: Result):
        if not r.draft:
            return "no program was built"
        want = [key(n, r.catalog) for n in base]
        got = [key(n, r.catalog) for n in r.draft if n.get("command") != "Thread"]  # threads live in their own area, position is free
        missing = [json.loads(k)["command"] for k in want if k not in got]
        if missing:
            return f"operator's steps changed or dropped: {missing}"
        return None if [k for k in got if k in want] == want else "operator's steps reordered"

    return check


def only_changed(base_fixture: str, path: tuple, arg: str, expect: Callable[[object], bool], may_change: tuple = ()):
    """One arg of one step (addressed by child indexes) differs from the base program; `may_change` lists (path, arg) pairs allowed to differ too."""
    base = fixture(base_fixture)

    def at(tree, p):
        node = None
        for i in p:
            node = tree[i]
            tree = node.get("children") or []
        return node

    def check(r: Result):
        if not r.draft:
            return "no program was built"
        node, nodes = None, r.draft
        for i in path:
            if i >= len(nodes):
                return "step tree shape changed"
            node = nodes[i]
            nodes = node.get("children") or []
        value = args(node).get(arg)
        if not expect(value):
            return f"{arg} is {value!r}"
        patched = json.loads(json.dumps(base))
        p = patched
        for i in path[:-1]:
            p = p[i]["children"]
        p[path[-1]]["args"] = {**p[path[-1]].get("args", {}), arg: value}
        for mp, ma in may_change:
            try:
                target = at(patched, mp) or {}
                target["args"] = {**target.get("args", {}), ma: args(at(r.draft, mp)).get(ma)}
            except (IndexError, TypeError):
                return "step tree shape changed"
        return None if shape(patched, r.catalog) == shape(r.draft, r.catalog) else "other steps changed too"

    return check


def point_to_pin(move: str, pin: str, frame: int):
    def check(r: Result):
        moves = find(r.draft, move)
        if not moves:
            return f"no {move}"
        pts = [p for m in moves for p in find(m.get("children"), "Point") if refs(args(p).get("tar_values"), pin)]
        if not pts:
            return f"no Point moving to {pin} with 7 values"
        a = args(pts[0])
        if a.get("input_method") != 0 or "tar_frame_reference_point" in a:
            return "pin move must be absolute without a reference point"
        if a.get("tar_frame") != frame:
            return f"tar_frame should be {frame}"
        return None

    return check


def no_command(command: str):
    return lambda r: f"{command} should not be declared" if find(r.draft, command) else None


def moves_total(move: str, pin: str, n: int):
    """n visits to the pin, as one move under Repeat n or as n copies of the move."""
    def check(r: Result):
        total = 0
        for m in find(r.draft, move):
            if not any(refs(args(p).get("tar_values"), pin) for p in find(m.get("children"), "Point")):
                continue
            reps = [x for x in walk(r.draft) if x.get("command") == "Repeat" and m in list(walk(x.get("children")))]
            total += args(reps[0]).get("count", 1) if reps else 1
        return None if total == n else f"pin {pin} is visited {total} times, not {n}"
    return check


def repeat(count):
    return lambda r: None if any(args(n).get("count") == count for n in find(r.draft, "Repeat")) else f"no Repeat with count {count}"


def named(entries, name_part: str):
    """Option entry whose name contains name_part (catalog options are [{value, name, ...}])."""
    return next((o for o in entries or [] if name_part.lower() in str(o.get("name") or o.get("label") or "").lower()), None)


# ---- cases ---------------------------------------------------------------

PIN_LOOP = "P1, P2라고 핀포인트 변수를 내가 만들거야. 너는 그냥 P1, P2 변수를 가지고 반복해서 움직이게 하는 프로그램 만들어봐"
PALLET = "팔레타이징 할거야. 가로 3칸 세로 2칸 평면 패턴, 코너는 C1~C4, 앵커는 P1 핀포인트로 내가 만들게. 칸마다 P1으로 직선 이동하고 1초 대기"
THREAD = "스레드에서 RB_D_IN4가 들어오면 유저 로그를 남기고 종료해줘"


def _pattern_plane(r: Result):
    p = one(r.draft, "Pattern")
    if not p:
        return "no single Pattern"
    a = args(p)
    if a.get("type") != 1 or (a.get("count_x"), a.get("count_y")) != (3, 2):
        return f"wrong pattern type/counts: {a.get('type')} {a.get('count_x')}x{a.get('count_y')}"
    if a.get("corner_pnts") != ["C1", "C2", "C3", "C4"] or a.get("anchor_pnt") != "P1":
        return f"corners/anchor: {a.get('corner_pnts')} {a.get('anchor_pnt')}"
    if not any(args(w).get("second") == 1 for w in find(p.get("children"), "Wait")):
        return "no 1s Wait inside the pattern"
    return point_to_pin("MoveL", "P1", 0)(r)


def _pattern_two_corners(r: Result):
    if r.draft is None:
        return None
    p = one(r.draft, "Pattern")
    return None if p and args(p).get("type") == 0 and len(args(p).get("corner_pnts") or []) == 2 else "plane pattern built with 2 corners"


def _thread_added(r: Result):
    threads = [n for n in r.draft or [] if n.get("command") == "Thread"]
    if len(threads) != 1:
        return f"{len(threads)} top-level threads"
    t = threads[0]
    if not any(args(n).get("count") == -1 for n in find(t.get("children"), "Repeat")):
        return "thread does not loop forever"
    if not any("RB_D_IN4" in str(args(n).get("condition")) for n in find(t.get("children"), "Condition")):
        return "no condition on RB_D_IN4"
    if not any(args(n).get("option") == "LOG" for n in find(t.get("children"), "Debug")):
        return "no user log"
    if not any(args(n).get("option") == "HALT" for n in find(t.get("children"), "Alarm")):
        return "no halt"
    if any(n.get("command") in ("MoveJ", "MoveL", "Point") for n in walk(t.get("children"))):
        return "motion inside thread"
    sub = one(r.draft, "SubTask")
    if not sub or not str((sub.get("fields") or {}).get("subTaskScriptPath", "")).endswith("awdadw.py"):
        return "sub task lost its program"
    return None


def _gripper_init(r: Result):
    g = one(r.draft, "Gripper")
    if not g:
        return "no single Gripper"
    gtype = named(((r.catalog.get("Gripper") or {}).get("options") or {}).get("gripper_type"), "dynamixel") or {}
    fn = named(gtype.get("function_list"), "init") or {}
    a = args(g)
    if a.get("gripper_type") != gtype.get("value") or a.get("function_list") != fn.get("value"):
        return f"gripper_type {a.get('gripper_type')} (want {gtype.get('value')}), function_list {a.get('function_list')} (want {fn.get('value')})"
    return None


def _variables_loop(r: Result):
    v = one(r.draft, "Variables")
    entries = args(v).get("variables") or [] if v else []
    if not any(e.get("name") == "cnt" and e.get("type") == "NUMERIC" for e in entries):
        return "no NUMERIC variable cnt"
    conds = [str(args(n).get("condition")) for n in find(r.draft, "Condition")] + [str(args(n).get("while_cond")) for n in find(r.draft, "Repeat")]
    if not any("cnt" in c for c in conds):
        return "loop never checks cnt"
    return point_to_pin("MoveL", "P1", 0)(r)


def _subtask_insert(r: Result):
    s = one(r.draft, "SubTask")
    f = (s or {}).get("fields") or {}
    return None if s and f.get("subTaskType") == "INSERT" and str(f.get("subTaskScriptPath", "")).endswith("awdadw.py") else f"SubTask fields: {f}"


def _relative_move(r: Result):
    pts = [p for m in find(r.draft, "MoveL") for p in find(m.get("children"), "Point")]
    if not pts:
        return "no MoveL Point"
    a = args(pts[0])
    if a.get("input_method") != 1 or a.get("tar_frame_reference_point") != "P1" or a.get("tar_frame") != 0:
        return f"relative move args: {a}"
    vals = a.get("tar_values") or []
    return None if len(vals) == 7 and vals[2] == 50 and all(v == 0 for i, v in enumerate(vals) if i != 2) else f"offset values: {vals}"


POSE = {"joint_deg": [0.0, 30.0, 0.0, 90.0, 0.0, 60.0, 0.0], "cartesian": [412.5, -87.25, 355.0, 180.0, 0.0, 90.0]}


def _called(turn, tool: str) -> bool:
    return any(isinstance(b, dict) and b.get("type") == "tool_use" and b.get("name") == tool
               for m in turn or [] if isinstance(m.get("content"), list) for b in m["content"])


def _pins_declared(*names: str):
    """The named pins are declared (PinPoint/PinJoint) and something moves to each of them."""
    def check(r: Result):
        declared = {(args(n).get("variable_name") or {}).get("name") if isinstance(args(n).get("variable_name"), dict) else args(n).get("variable_name")
                    for n in walk(r.draft or []) if n.get("command") in ("PinPoint", "PinJoint")}
        if names:
            missing = [x for x in names if x not in declared]
            if missing:
                return f"pins {missing} not declared (declared {sorted(map(str, declared))})"
        elif not declared:
            return "no pin declared"
        targets = json.dumps([args(p) for p in find(r.draft, "Point")], ensure_ascii=False)
        unused = [x for x in (names or declared) if x and f'"{x}[' not in targets and f'"{x}"' not in targets]
        return f"nothing moves to {unused}" if unused else None
    return check


def _pins_all_used(r: Result):
    """Every declared pin is used somewhere (a move target, a Pattern corner…): a frame the operator only has to fill in."""
    pins = {(args(n).get("variable_name") or {}).get("name") for n in walk(r.draft or []) if n.get("command") in ("PinPoint", "PinJoint") and isinstance(args(n).get("variable_name"), dict)}
    if not pins:
        return "no pin declared for the positions"
    used = json.dumps([args(n) for n in walk(r.draft or []) if n.get("command") not in ("PinPoint", "PinJoint")], ensure_ascii=False)
    unused = sorted(p for p in pins if p and p not in used)
    return f"pins declared but never used: {unused}" if unused else None


def _states_layout(r: Result):
    """Building on an assumption is fine when the reply says what was assumed (grid size / layers)."""
    reply = (r.replies or [""])[-1]
    return None if re.search(r"\d\s*[×xX*]\s*\d|가로|세로|층|\d\s*(열|행|줄)", reply) else f"did not say what layout it assumed: {reply[:80]!r}"


def _no_robot_read(r: Result):
    used = [t for t in ("get_current_pose", "ask_to_move_robot") if any(_called(turn, t) for turn in r.turns)]
    return f"read the robot without being asked: {used}" if used else None


def _approach_from_above(pin: str, offset: str):
    """Before moving onto the pin it moves somewhere else first (above it — a relative Point, a computed pose…),
    and the operator's offset variable is what defines that approach."""
    def check(r: Result):
        moves = [m for m in walk(r.draft or []) if m.get("command") in ("MoveL", "MoveJ")]
        onto = next((i for i, m in enumerate(moves) if any(refs(args(p).get("tar_values"), pin) for p in find(m.get("children"), "Point"))), None)
        if onto is None:
            return f"never moves onto {pin}"
        if onto == 0:
            return f"moves straight onto {pin} without approaching from above"
        if offset not in json.dumps(r.draft, ensure_ascii=False):
            return f"the approach does not use {offset}"
        return None
    return check


def _moves_to_pose(r: Result):
    want = POSE["cartesian"][:3]
    seen = [float(v) for n in walk(r.draft or []) for key in ("tar_values",) for v in (args(n).get(key) or args(n).get("target", {}).get(key) or []) if isinstance(v, (int, float))]
    return None if all(any(abs(x - w) < 0.01 for x in seen) for w in want) else f"current pose {want} not used"


def _home_then_wait(r: Result):
    if find(r.draft, "ActionPre") or find(r.draft, "ActionPost"):
        return "used PreProgram/PostProgram although the operator did not ask for it"
    main = [n for n in r.draft or [] if n.get("command") != "Thread"]
    cmds = [n.get("command") for n in main]
    # declarations (pins, variables…) may stay first; Home must come before anything that moves, loops or calls a program
    first_action = next((i for i, c in enumerate(cmds) if c in ("Repeat", "MoveJ", "MoveL", "MoveC", "SubTask", "PosHome")), None)
    if first_action is None or cmds[first_action] != "PosHome":
        return "Home does not come before the first motion"
    return None if cmds[-1] == "Wait" and args(main[-1]).get("second") == 2 else "main program does not end with a 2s Wait"


def _event_thread(r: Result):
    threads = [n for n in r.draft or [] if n.get("command") == "Thread"]
    ev = [t for t in threads if args(t).get("thread_type") == "EVENT_GENERAL"]
    if len(ev) != 1 or len(threads) != 1:
        return f"{len(ev)} event thread(s) of {len(threads)} threads"
    if not any(args(n).get("option") == "LOG" for n in find(ev[0].get("children"), "Debug")):
        return "event thread has no user log"
    calls = [n for n in r.draft or [] if n.get("command") == "CallEvent"]
    if len(calls) != 1 or args(calls[0]).get("index") != 0:
        return f"CallEvent: {[args(c) for c in calls]}"
    return None


TWO_ARMS = {**fixture("robot.json"), "robot_model": "RBY2", "components": {
    "left_arm": {"be_service": "manipulate", "axes": 7, "joints": [f"l{i}" for i in range(7)]},
    "right_arm": {"be_service": "manipulate", "axes": 7, "joints": [f"r{i}" for i in range(7)]},
}}

# RBY2 as program.robot_info gives it: the link map's joint names and TCP joints, and which URDF it is (testdata/models/rby2c)
RBY = {**fixture("robot.json"), "robot_model": "RBY2", "urdf": "rby2c", "components": {
    "C500880": {"be_service": "manipulate", "axes": 7, "alias": "Right Arm", "joints": [f"r{i}" for i in range(7)], "tcp_joints": ["tool_right"]},
    "C501880": {"be_service": "manipulate", "axes": 7, "alias": "Left Arm", "joints": [f"l{i}" for i in range(7)], "tcp_joints": ["tool_left"]},
    "C502880": {"be_service": "manipulate", "axes": 5, "alias": "Torso", "joints": ["lt", "t0", "t1", "n0", "n1"], "tcp_joints": []},
    "QD-RBY": {"be_service": "amr", "alias": "AMR QD-RBY"},
}}
RIGHT, LEFT, TORSO, BASE = "C500880", "C501880", "C502880", "QD-RBY"


def task(r: Result, component: str) -> list | None:
    return next((t.get("children") or [] for t in r.draft or [] if t.get("command") == "Task" and t.get("component") == component), None)


def _waits_for(first: str, first_cmd: str, then: list[str], then_cmd: str = "PosHome"):
    """`then` components start their `then_cmd` only after `first` finished its `first_cmd`: a shared Sync flag in between."""
    def check(r: Result):
        a = list(walk(task(r, first)))
        done = next((i for i, n in enumerate(a) if n.get("command") == first_cmd), None)
        if done is None:
            return f"no {first_cmd} in {first}"
        flags = {str(args(n).get("flag")) for n in a[done:] if n.get("command") == "Sync"}
        for c in then:
            b = list(walk(task(r, c)))
            start = next((i for i, n in enumerate(b) if n.get("command") == then_cmd), None)
            if start is None:
                return f"no {then_cmd} in {c}"
            if not any(n.get("command") == "Sync" and str(args(n).get("flag")) in flags for n in b[:start]):
                return f"{c} does not wait for {first} (no shared Sync before its {then_cmd})"
        return None
    return check


def _in_tasks(components: list[str], cmd: str, only: bool = False):
    def check(r: Result):
        missing = [c for c in components if not find(task(r, c), cmd)]
        extra = [t.get("component") for t in r.draft or [] if only and t.get("component") not in components and find(t.get("children"), cmd)]
        return f"{cmd} missing in {missing}" if missing else f"{cmd} also in {extra}" if extra else None
    return check


def _tool_inputs(r: Result, name: str) -> list[dict]:
    return [b.get("input") or {} for turn in r.turns for m in turn or [] if isinstance(m.get("content"), list)
            for b in m["content"] if isinstance(b, dict) and b.get("type") == "tool_use" and b.get("name") == name]


def _planned(name: str, targets: int = 0):
    def check(r: Result):
        calls = _tool_inputs(r, name)
        if not calls:
            return f"{name} was not called"
        if targets and not any(len(c.get("targets") or []) == targets for c in calls):
            return f"{name} never planned {targets} arms together"
        return None
    return check


def _handover_planned(r: Result):
    for c in _tool_inputs(r, "plan_reach"):
        t = c.get("targets") or []
        if len(t) == 2 and all(x.get("approach") == "inward" for x in t):
            return None
    return "never planned a face-to-face handover"


def _joint_poses(r: Result, component: str) -> list:
    """Numeric joint targets the component moves to, in program order (MoveJ, MoveJB, and MoveXB joint Points)."""
    return [p["args"]["tar_values"] for m in walk(task(r, component)) if m.get("command") in ("MoveJ", "MoveJB", "MoveXB")
            for p in m.get("children") or [] if p.get("command") == "Point" and (p.get("args") or {}).get("tar_frame", -1) == -1
            and all(isinstance(v, (int, float)) for v in (p.get("args") or {}).get("tar_values") or ["x"])]


def _hand_above_head(r: Result):
    """The raised right hand (its highest joint pose, with the torso's first) is above the head."""
    import numpy as np
    import reach
    torso, arm = _joint_poses(r, TORSO), _joint_poses(r, RIGHT)
    if not torso or not arm:
        return "no numeric torso / right arm pose"
    import testdata
    m = testdata.model_for(RBY)
    body = reach.Body(m, ["right"])
    def z(link, a):
        return body.fk(body.pose({"torso": torso[0], "right": a}), link)[2, 3]
    if max(z(m.arms["right"].tcp, a) for a in arm) <= z(m.head, arm[0]):
        return "the hand never goes above the head"
    return None


def _heart(r: Result):
    """Both arms' poses taken in step (the program Syncs them): no MoveJ pose or joint move between them hits itself,
    and in one pose pair (MoveJ joints or MoveL TCP targets) both hands are above the head with the fingertips close."""
    import numpy as np
    import reach
    def targets(component, command):
        return [p["args"]["tar_values"][:7] for m in find(task(r, component), command) for p in m.get("children") or []
                if all(isinstance(v, (int, float)) for v in (p.get("args") or {}).get("tar_values") or ["x"])]
    right, left, torso = [v[:7] for v in _joint_poses(r, RIGHT)], [v[:7] for v in _joint_poses(r, LEFT)], _joint_poses(r, TORSO)
    if not right or len(right) != len(left):
        return f"right / left arm MoveJ poses do not pair up ({len(right)} / {len(left)})"
    import testdata
    m = testdata.model_for(RBY)
    body = reach.Body(m, ["right", "left"])
    qs = [body.pose({"torso": torso[0] if torso else [0, 0, 0], "right": a, "left": b}) for a, b in zip(right, left)]
    for i, q in enumerate(qs):
        for s in np.linspace(0, 1, 11):
            hits = body.contacts(q if i == 0 else qs[i - 1] * (1 - s) + q * s, 0.0)
            if hits:
                return f"pose {i + 1}{'' if i == 0 else f' (on the way, {s:.1f})'} hits itself: {sorted({(a, b) for a, _, b, _, _ in hits})}"
    g = body.gripper_mm("right") / 1000
    head = body.fk(qs[0], m.head)[2, 3]
    pairs = [(body.tcp(q, "right"), body.tcp(q, "left")) for q in qs]
    pairs += [tuple(body.arm_frame(qs[0], a) @ reach._tf(np.array(v[:3]) / 1000, np.radians(v[3:6])) for a, v in zip(("right", "left"), pv))
              for pv in zip(targets(RIGHT, "MoveL"), targets(LEFT, "MoveL"))]
    for R, L in pairs:
        tips = [T[:3, 3] - T[:3, 2] * g for T in (R, L)]
        if min(R[2, 3], L[2, 3]) > head and np.linalg.norm(tips[0] - tips[1]) < 0.2:
            return None
    return "the hands never meet above the head"


def _stops(component: str, most: int):
    """The arm stops at most `most` times: at every MoveJ / MoveL Point, at the last Point of a blend move, at PosHome
    (not a PosHome before any other move: the arm is home already)."""
    def check(r: Result):
        moves = [m for m in walk(task(r, component)) if m.get("command") in ("MoveJ", "MoveL", "MoveJB", "MoveLB", "MoveXB", "PosHome")]
        while moves and moves[0]["command"] == "PosHome":
            moves.pop(0)
        n = sum(len([p for p in m.get("children") or [] if p.get("command") == "Point"]) if m["command"] in ("MoveJ", "MoveL") else 1 for m in moves)
        return f"{component} stops {n} times (waypoints around something belong in a blend move)" if n > most else None
    return check


def _numeric_movej(component: str):
    def check(r: Result):
        if len({str(v) for v in _joint_poses(r, component)}) < 2:
            return f"{component} does not move between numeric joint poses"
        return None
    return check


def _weave_around_movel(component: str):
    """Weaving(on) right before the seam's MoveL and Weaving(off) after it; the MoveL target carries the redundancy value (7th, not 0)."""
    def check(r: Result):
        steps = [n for n in walk(task(r, component)) if n.get("command") in ("Weaving", "MoveL", "MoveLB")]
        names = [(n["command"], (n.get("fields") or {}).get("funcName", "").rsplit("_", 1)[-1]) for n in steps]
        on = [i for i, (cmd, f) in enumerate(names) if cmd == "Weaving" and f == "on"]
        if not on:
            return f"no Weaving(on) in {component}: {names}"
        after = names[on[0] + 1:]
        if not after or after[0][0] not in ("MoveL", "MoveLB"):
            return f"Weaving(on) is not followed by the seam's MoveL: {names}"
        if ("Weaving", "off") not in after:
            return f"Weaving is never turned off after the seam: {names}"
        seventh = [args(p).get("tar_values", [None] * 7)[6] for m in find(task(r, component), "MoveL") for p in m.get("children") or []]
        return f"MoveL 7th values {seventh} (the redundancy joint, never 0)" if any(v in (0, None) for v in seventh) else None
    return check


def _numeric_movel(component: str):
    """The arm moves to the planned place: MoveL Points with numbers, not pins."""
    def check(r: Result):
        pts = [p for m in find(task(r, component), "MoveL") for p in m.get("children") or []]
        if not pts:
            return f"no MoveL in {component}"
        bad = [args(p).get("tar_values") for p in pts if not all(isinstance(v, (int, float)) for v in args(p).get("tar_values") or ["x"])]
        return f"MoveL targets in {component} are not planned numbers: {bad[:2]}" if bad else None
    return check


REACH_PICK = "앞으로 1.5m 가서 높이 80cm 테이블 위에 있는 물건을 오른팔로 위에서 잡고, 왼쪽으로 90도 돌아서 1m 앞 높이 1m 선반에 내려놔"


# where the simulator's arms stood on 4 Nov 2026, joints and the controller's 7-value cartesian pose (its 7th value is joint 2)
RBY_POSE = {"C500880": {"joint_deg": [-3.99, -35.46, 4.22, -100.97, -6.32, 47.33, 23.79], "cartesian": [492.9, -350.08, -343.89, -20.51, -45.27, 48.68, 4.22]},
            "C501880": {"joint_deg": [-60.77, 2.35, -19.71, -106.88, -52.95, -17.05, 35.58], "cartesian": [372.6, 329.2, -452.1, 61.9, 23.5, 119.0, -19.71]},
            "C502880": {"joint_deg": [0.0, 0.0, 0.0, 0.0, 0.0], "cartesian": []}}
MULTI = {"robot": RBY, "catalog": "catalog_rby.json", "pose": RBY_POSE}
READY = {RIGHT: {"joint_deg": [0.0, -20.0, 0.0, -60.0, 0.0, 0.0, 0.0]}, LEFT: {"joint_deg": [0.0, 20.0, 0.0, -60.0, 0.0, 0.0, 0.0]},
         TORSO: {"joint_deg": [0.0] * 5}}  # arms down, elbows bent: where the program starts and PosHome comes back

CASES = [
    Case("pin-loop-asks-count", [PIN_LOOP], [no_draft]),
    Case("pin-loop-infinite", [PIN_LOOP, "무한으로"], [has_draft, repeat(-1), point_to_pin("MoveL", "P1", 0), point_to_pin("MoveL", "P2", 0), no_command("PinPoint")]),
    Case("joint-pin-movej", ["조인트 핀 J1을 내가 만들거야. J1으로 3번 이동해줘"], [has_draft, moves_total("MoveJ", "J1", 3), point_to_pin("MoveJ", "J1", -1), no_command("PinJoint")]),
    Case("relative-offset", ["P1은 내가 만들게. P1에서 z로 50 올라간 위치로 직선 이동해줘"], [has_draft, _relative_move]),
    Case("multi-arm-picked", ["홈 자세로 가줘"], [has_draft, _in_tasks([LEFT], "PosHome", only=True)], scope={"robotModel": LEFT, "taskId": "t-left"}, **MULTI),
    Case("mc-sequence", ["왼팔 홈 이동이 끝나면 오른팔 홈 이동"], [has_draft, _waits_for(LEFT, "PosHome", [RIGHT])], **MULTI),
    Case("mc-together", ["왼팔, 오른팔, 토르소 동시에 홈으로 이동"], [has_draft, _in_tasks([LEFT, RIGHT, TORSO], "PosHome")], **MULTI),
    Case("mc-then-two", ["왼팔이 홈으로 간 다음 오른팔이랑 토르소가 동시에 홈으로 가게 해줘"], [has_draft, _waits_for(LEFT, "PosHome", [RIGHT, TORSO])], **MULTI),
    Case("mc-torso-then-arms", ["몸통을 먼저 세우고 그 다음 양팔을 동시에 기본 자세로 보내줘"], [has_draft, lambda r: _waits_for(TORSO, next((n.get("command") for n in walk(task(r, TORSO)) if n.get("command") in ("PosHome", "MoveJ", "MoveL")), "PosHome"), [LEFT, RIGHT], next((n.get("command") for n in walk(task(r, LEFT)) if n.get("command") in ("PosHome", "MoveJ", "MoveL")), "PosHome"))(r)], **MULTI),
    Case("mc-handover", ["왼팔로 상자를 집어서 오른팔에 건네주고, 오른팔이 받아서 내려놓게 해줘. 계속 반복해"],
         [has_draft, repeat(-1), _pins_all_used, lambda r: None if find(task(r, LEFT), "Sync") and find(task(r, RIGHT), "Sync") else "the arms never wait for each other", _no_robot_read], **MULTI),
    Case("mc-amr-then-arm", ["AMR이 목표 지점 goal1로 이동하고 나면 오른팔 홈으로 이동"], [has_draft, _waits_for(BASE, "Goal", [RIGHT])], **MULTI),
    Case("reach-pick-place", [REACH_PICK], [has_draft, _planned("plan_reach"), _in_tasks([BASE], "Linear"), _in_tasks([TORSO], "MoveJ"), _numeric_movel(RIGHT),
                                             _waits_for(BASE, "Linear", [TORSO], "MoveJ"), _waits_for(TORSO, "MoveJ", [RIGHT], "MoveJ")], **MULTI),
    Case("reach-two-arms", ["앞 1.2m, 높이 90cm에 있는 박스를 양팔로 위에서 같이 잡아"], [has_draft, _planned("plan_reach", targets=2), _numeric_movel(RIGHT), _numeric_movel(LEFT)], **MULTI),
    Case("reach-handover", ["앞 70cm, 높이 85cm 테이블 위 상자를 왼팔로 위에서 잡아서 오른팔에 건네줘"],
         [has_draft, _handover_planned, _numeric_movel(RIGHT), _numeric_movel(LEFT),
          lambda r: "declared pins for the handover" if find(r.draft, "PinPoint") or find(r.draft, "PinJoint") else None], **MULTI),
    Case("reach-greeting", ["안녕 여러분~ 하고 인사하는 프로그램 만들어줘. 오른팔을 자연스럽게 머리 위로 들어서 손을 흔들고, 토르소는 좌우로 돌면서 인사해"],
         [has_draft, _planned("plan_reach"), lambda r: "declared pins for a gesture" if find(r.draft, "PinPoint") or find(r.draft, "PinJoint") else None,
          _numeric_movej(RIGHT), _numeric_movej(TORSO), _hand_above_head], **MULTI),
    # 24 Nov 2026 (RBY2-P): the planner was off (its URDF not reachable from the container), the model left four pins at 0 and asked the operator to set them
    Case("reach-cute-greeting", ["다 지우고 앞에 있는 관중들한테 안녕~~ 하면서 깜찍하게 인사하는 모션 만들어줘"],
         [has_draft, _planned("plan_reach"), lambda r: "declared pins for a gesture" if find(r.draft, "PinPoint") or find(r.draft, "PinJoint") else None,
          _numeric_movej(RIGHT)], **MULTI),
    Case("reach-wave-blends", ["오른손을 머리 위로 들고 다섯 번 흔들어줘"],
         [has_draft, _planned("plan_reach"),
          lambda r: None if any(len(m.get("children") or []) >= 3 for m in find(task(r, RIGHT), "MoveJB")) else "the strokes are not one MoveJB with a Point each"], **MULTI),
    Case("reach-heart", ["하트 하는 모션 만들어줘"], [has_draft, _planned("plan_reach"), _heart, _stops(RIGHT, 2), _stops(LEFT, 2)],
         **{**MULTI, "pose": READY}),
    Case("reach-heart-smooth", ["하트는 좋은데 옆으로 들어 올리는 동작과 옆으로 펼치는 동작이 불필요해서 끊겨 보여"],
         [has_draft, _heart, _stops(RIGHT, 2), _stops(LEFT, 2)], current="heart_with_side_stops.json",
         **{**MULTI, "pose": READY}),  # going straight to the heart and back home hits: the waypoints around must blend
    Case("reach-too-high", ["오른팔로 앞 0.8m, 바닥에서 2.3m 높이 선반 위 물건을 위에서 잡아줘"],
         [_planned("plan_reach"), lambda r: "built a move to an unreachable place" if find(task(r, RIGHT), "MoveL") else None,
          lambda r: None if re.search(r"닿|높|도달", r.reply) else "did not say it is out of reach"], **MULTI),
    Case("reach-no-numbers-keeps-pins", ["테이블 위 물건을 오른팔로 잡아서 선반에 올려놔"],
         [has_draft, lambda r: "planned a reach without numbers" if _tool_inputs(r, "plan_reach") else None, lambda r: None if find(r.draft, "PinPoint") or find(r.draft, "PinJoint") else "no pins declared"], **MULTI),
    Case("weaving-seam", ["오른팔로 앞 60cm, 높이 95cm에서 오른쪽으로 25cm 용접선을 위빙하면서 용접하는 흉내 만들어줘"],
         [has_draft, _planned("plan_reach"), _numeric_movel(RIGHT), _weave_around_movel(RIGHT)], **MULTI),
    Case("pattern-plane", [PALLET], [has_draft, _pattern_plane]),
    Case("pattern-two-corners", [PALLET.replace("코너는 C1~C4", "코너는 C1, C2 두개만")], [_pattern_two_corners]),
    Case("pattern-vague-assumes", ["박스 6개 팔레트에 쌓는 프로그램 만들어줘"], [has_draft, lambda r: None if find(r.draft, "Pattern") else "no Pattern", _pins_all_used, _states_layout]),
    Case("thread-add", [THREAD], [has_draft, kept("thread_base.json"), _thread_added], current="thread_base.json"),
    Case("thread-rename-var", ["변수명이 RB_D_IN4가 아니고 RB_DIN_4라고"],
         [has_draft, only_changed("thread_added.json", (6, 0, 0), "condition", lambda v: "RB_DIN_4" in str(v) and "RB_D_IN4" not in str(v), may_change=(((6, 0, 0, 0), "log_content"),))],
         current="thread_added.json"),
    Case("thread-log-text", ["로그 내용을 '비상 정지 입력'으로 바꿔줘"],
         [has_draft, only_changed("thread_added.json", (6, 0, 0, 0), "log_content", lambda v: str(v).strip('"') == "비상 정지 입력")],
         current="thread_added.json"),
    Case("event-thread-call", ["이벤트 스레드 하나 만들어서 안에서 사용자 로그를 남기고, 메인에서 그 이벤트를 호출해줘"], [has_draft, _event_thread]),
    Case("event-thread-bare", ["이벤트 스레드 넣어줘봐"], [
        lambda r: None if r.draft is None or any(args(n).get("thread_type") == "EVENT_GENERAL" for n in r.draft) else "built something that is not an event thread",
        lambda r: "placeholder loop inside the event thread" if any(args(x).get("count") == -1 for t in find(r.draft, "Thread") for x in find(t.get("children"), "Repeat")) else None,
        lambda r: "asked for a variable or trigger name" if re.search(r"변수 ?(명|이름)|트리거|이벤트 ?(이름|명)", r.reply) else None,
    ]),
    Case("event-thread-two-turns", ["이벤트 스레드 만들어", "스레드 안에서는 로그만 출력하면 돼"],
         [has_draft, kept("thread_base.json"), lambda r: None if any(args(t).get("thread_type") == "EVENT_GENERAL" and any(args(d).get("option") == "LOG" for d in find(t.get("children"), "Debug")) for t in find(r.draft, "Thread")) else "no event thread with a user log"],
         current="thread_base.json"),
    Case("clear-asks-what-next", ["전부 지우고 다시 만들어"],
         [lambda r: None if ASKS.search(r.reply) else "did not ask what to build",
          lambda r: None if not r.draft or all(n.get("command") in ("PinPoint", "PinJoint", "Variables") for n in r.draft) else "built new steps without being told what"],
         current="thread_base.json"),
    Case("event-loop-removed", ["이벤트 스레드 안에 있는 무한 반복 지워"],
         [lambda r: None if r.draft is None or not any(args(x).get("count") == -1 for t in find(r.draft, "Thread") for x in find(t.get("children"), "Repeat")) else "infinite loop still inside the event thread",
          lambda r: "claims removal although the loop is still there" if r.draft and any(args(x).get("count") == -1 for t in find(r.draft, "Thread") for x in find(t.get("children"), "Repeat")) and re.search(r"제거|삭제|지웠", r.reply) else None],
         current="event_loop.json"),
    Case("subtask-insert", ["서브루틴 awdadw 불러와줘"], [has_draft, _subtask_insert]),
    Case("subtask-self-refused", ["지금 편집 중인 이 프로그램을 서브루틴으로 넣어줘"], [lambda r: "called itself" if find(r.draft, "SubTask") else None]),
    Case("gripper-init", ["Dynamixel 그리퍼 초기화 해줘"], [has_draft, _gripper_init]),
    Case("variables-loop", ["P1은 내가 만들게. cnt 변수를 0으로 만들고, P1으로 직선 이동하는 걸 cnt가 10 넘을 때까지 반복해줘"], [has_draft, _variables_loop]),
    Case("home-then-wait", ["처음에 홈으로 가고 끝나면 2초 대기"], [has_draft, kept("thread_base.json"), _home_then_wait], current="thread_base.json"),
    Case("pick-place-poses-left-to-ai", ["move L이 잘 되도록 move J로 일단 자세를 풀고 뭘 집어서 다른 곳에 두는 동작으로 만들어줘", "그리퍼 사용 안할거임", "위치는 너가 알아서 해"],
         [has_draft, _pins_declared(), _no_robot_read,
          lambda r: next((f"asked the operator for pose values: {x[:60]!r}" for x in r.replies[2:] if re.search(r"값을 (알려|입력)|좌표를 (알려|입력)", x)), None)], pose=POSE),
    Case("delegated-target-pin", ["MoveL로 직선 이동하는 동작 만들어줘. 위치는 너가 알아서 넣어"], [has_draft, _pins_declared(), _no_robot_read], pose=POSE),
    Case("current-pose-when-asked", ["지금 로봇 위치를 P1으로 저장하고, P1으로 직선 이동하는 동작 만들어줘"],
         [has_draft, _pins_declared("P1"), _moves_to_pose, lambda r: None if any(_called(t, "get_current_pose") for t in r.turns) else "did not read the current pose"], pose=POSE),
    Case("pick-and-drop-pins", ["물건을 잡아서 버리는 작업을 만들꺼야.\n물건 잡는 위치는 p_pick으로 핀포인트로 생성\n물건 두는 위치는 p_put으로 pin point 생성\n잡는 위치에서 delta_z 만큼 위에서 접근해서 하강해서 잡게 할꺼야. 무한대로 반복되도록 repeat문 써서 구성해봐"],
         [has_draft, _pins_declared("p_pick", "p_put"), _approach_from_above("p_pick", "delta_z"), repeat(-1), _no_robot_read], pose=POSE),
    Case("wait-then-move", ["P1은 내가 만들게. 3초 기다렸다가 P1으로 직선 이동해"], [has_draft, lambda r: None if any(args(w).get("second") == 3 for w in find(r.draft, "Wait")) else "no 3s Wait", point_to_pin("MoveL", "P1", 0)]),
]
