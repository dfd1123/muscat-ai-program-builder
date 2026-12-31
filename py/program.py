import json
import math
import re
import urllib.error
import urllib.parse
import urllib.request
from typing import TypeGuard


USE_HINTS = {
    "Script": "Python lines, e.g. change a variable (cnt = cnt + 1)",
    "Debug": "user log (option LOG) or variable dialog",
    "Alarm": "alarm, or stop the program (option HALT)",
    "Thread": "runs beside the main program; thread_type GENERAL starts by itself, EVENT_GENERAL (이벤트 쓰레드) runs only when a CallEvent step calls it",
    "CallEvent": "run event thread number index (0 = first event thread) from the main program",
    "Pattern": "palletizing grid from corner points",
    "Gripper": "gripper action by gripper type and function",
    "PosHome": "go to the robot's saved home pose (home_type 0); needs no angles or coordinates — never ask the operator for them",
    "Variables": "declare program variables (the only way to create one; Script just changes existing ones)",
    "Sync": "wait at a flag until the other components' tasks reach the same flag; valid on any robot with several components, also while editing one component's task; not on a single-component robot",
    "LocalizationInit": "AMR: set the initial pose estimate (x, y, rz) on the map",
    "LocalizationControl": "AMR: start / stop localization itself (위치 추정 시작·정지)",
    "Linear": "AMR: drive straight a distance along an axis at a speed",
    "Rotate": "AMR: turn in place by an angle",
    "Setting": "robot settings: collision detection (OUT_COLLISION onoff/threshold), fixed speed, user frame, free drive…",
    "ForceControl": "admittance force control on/off during motion (not collision detection)",
    "ActionPre": "PreProgram: a separate top-level block that runs once before the main program; only when the operator asks for PreProgram (steps they want done 'first' go at the start of the main program)",
    "ActionPost": "PostProgram: a separate top-level block that runs once after the main program; only when the operator asks for PostProgram (steps they want done 'at the end' go at the end of the main program)",
}

VAR_TYPES = ("NUMERIC", "STRING", "LIST", "BOOLEAN", "DICTIONARY")


class ProgramValidationError(ValueError):
    pass


POINT_ARGS = {
    "robot_model": "$parent.robot_model",
    "move_type": "$parent.move_type",
    "input_method": 0,
    "pnt_para": 100,
    "pnt_type": 0,
    "tar_frame": -1,
    "tar_unit": 0,
    "tar_values": [],
    "spd_mode": 0,
    "spd_vel_para": 0.4,
    "spd_acc_para": 0.1,
    "tcp_num": -1,
    "orientation": "$parent.orientation",
    "running_mode": "$parent.running_mode",
    "method": 0,
}


def _num(v: object) -> TypeGuard[float]:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _fmt(values: list) -> str:
    return ", ".join(v if isinstance(v, str) else f"{float(v):.3f}" for v in values)


class Catalog:
    def __init__(self, items: object, hints: dict[str, str] | None = None):
        self.hints = hints or {}
        self.items: dict[str, dict] = {}
        for item in items if isinstance(items, list) else []:
            if isinstance(item, dict) and isinstance(item.get("command"), str):
                self.items[item["command"]] = item

    def rules(self, command: str) -> dict:
        return (self.items.get(command) or {}).get("rules") or {}

    def summary(self) -> str:
        lines = []
        for command, item in self.items.items():
            rules = item.get("rules") or {}
            parts = [command]
            if command in USE_HINTS:
                parts.append(f"= {USE_HINTS[command]}")
            for opt, entries in (item.get("options") or {}).items():
                names = [str(e.get("name") or e.get("label")) for e in entries if isinstance(e, dict) and (e.get("name") or e.get("label"))]
                if names:
                    parts.append(f"{opt} options: " + " | ".join(names[:12]))
            titles = [x for x in dict.fromkeys([*(item.get("titles") or []), item.get("title")]) if x and x != item.get("label")]
            if titles:
                parts.append("/".join(f"\"{x}\"" for x in titles))
            if item.get("source"):
                parts.append(f"[{item['source']}]")
            if rules.get("requireChildren"):
                parts.append("needs children" + (f" {rules['allowChildren']}" if rules.get("allowChildren") else ""))
            if rules.get("allowParents"):
                parts.append(f"only under {rules['allowParents']}")
            lines.append("- " + " ".join(parts))
        return "\n".join(lines)

    def describe(self, command: str) -> dict:
        item = self.items.get(command)
        if not item:
            raise KeyError(command)
        data = item.get("defaultData") or {}
        func = (item.get("sdk") or {}).get("funcName") or data.get("funcName")
        out = {
            "command": command,
            "title": item.get("title"),
            "default_args": data.get("args"),
            "default_step": {k: v for k, v in data.items() if k not in ("args", "icon")} or None,
            "rules": {k: v for k, v in (item.get("rules") or {}).items() if v not in (None, False, [])},
        }
        if func:
            out["sdk_function"] = self.hints.get(func) or func
        if item.get("options"):
            out["options"] = item["options"]
        if command == "Pattern":
            out["usage"] = (
                "Moves nested under Pattern are shifted per pattern cell around anchor_pnt; incremental 1 advances one cell each time the Pattern step runs. "
                "corner_pnts are point variable names (line 2, plane 4, cube 8); type 3 uses random_pnts instead. "
                "anchor_pnt is a point variable name. Ask which points to use if the operator did not say."
            )
        if command == "Variables":
            out["usage"] = f'variables: [{{"type": one of {list(VAR_TYPES)}, "name": "cnt", "init_value": 0}}]. Declare once, above the steps that use them.'
        if command == "Repeat":
            out["usage"] = 'Exactly one of: {"count": N} (N times, -1 forever) or {"while_cond": "cnt <= 10"} (loop while the expression is true, checked before each pass) or {"do_while": "..."} (checked after each pass). Conditions are expressions on variable names.'
        if command == "Script":
            out["usage"] = 'Python lines in general_contents, e.g. to add 1 to cnt: {"mode":"GENERAL","general_contents":["cnt = cnt + 1","update({\'cnt\': cnt})"]}. Leave contents as is.'
        if command == "Thread":
            out["usage"] = (
                "Top-level step. thread_type GENERAL (일반 쓰레드) starts with the program and runs its children once: to keep watching a signal, wrap them in Repeat {\"count\": -1} with a Condition and a short Wait (0.1s). "
                "thread_type EVENT_GENERAL (이벤트 쓰레드) does not start by itself: its children run once each time a CallEvent step in the main program calls it — no loop, no variable or trigger name. "
                "If the operator did not say what the thread should do, ask; never fill it with a Wait or Repeat placeholder. No motion commands inside either kind."
            )
        if command == "CallEvent":
            out["usage"] = 'Main-program step that runs an event thread: {"index": 0} is the first EVENT_GENERAL Thread in the program (0-based, in order). Add it where the event should fire.'
        if command == "Sync":
            out["usage"] = 'flag: a short name for the meeting point in the operator\'s language (e.g. "왼팔 홈 완료", any text) or a number 1-10; every Task that must meet there gets a Sync with the same flag. A new name for each meeting point.'
        if command == "Gripper":
            out["usage"] = 'Pick gripper_type by its name in options (ask only if the operator named none and the program has no Gripper yet), function_list from that gripper\'s own list ("초기화" = Initialize), payload = that gripper\'s initPayload for Initialize. Do not ask what Initialize should do.'
        if command == "Weaving":
            out["usage"] = (
                'Weaving shakes the torch across the path of the linear move(s) that follow it; it acts on MoveL / MoveLB only. '
                'Off: args {} (the default). On: give args, e.g. {"type": 2, "magnitude_1": 5, "time_1": 0.25, "time_3": 0.25, "time_5": 0.25, "time_7": 0.25} — '
                'type 2 sine (1 trapezoid, 4 ellipse, 5 8-shape), magnitude_1 the swing in mm, time_1..time_8 the seconds of the 8 legs of one cycle '
                '(out, dwell, back, dwell, out the other side, dwell, back, dwell; the sum is the cycle time), axis_torch the TCP axis the torch points along '
                '(5 = -Z, the gripper direction), axis_weave the TCP axis it swings along (1 = +Y), plane_option 1 keeps the swing across the path. '
                'Anything left out takes a default. Put Weaving(on) just before the MoveL along the seam and Weaving(off) right after it.'
            )
        if command == "Debug":
            out["usage"] = 'option "LOG" writes a user log (사용자 로그) from log_content; "DIALOG" pops up the listed variables. Write log_content as plain text; it is quoted automatically. If the operator gave no text, write a short one yourself (e.g. the signal name) instead of asking.'
        if command == "Alarm":
            out["usage"] = 'option "ALARM" shows an alarm; "HALT" stops the program (종료); "SUB_PROGRAM_HALT" stops the sub program; "FOLDER_HALT" stops the folder.'
        if command in ("ActionPre", "ActionPost"):
            out["usage"] = f"One per program, top level, position automatic. If the current program has no {command}, add it with add_steps as a new top-level step with the wanted children; if it exists, add_steps into its `at`. Never ask the operator for its number."
        if command in ("ToolOut", "DOut"):
            # the Program page labels each port with its port_num (tool: 0 and 1), so the operator's "1번" is port_num 1
            out["usage"] = (
                "Ports are listed by port_num, exactly the number the Program page shows next to each port (tool outputs 0 and 1): "
                "the operator's \"N번\" / \"port N\" is port_num N. desired_out 1 = on, 0 = off, -1 = leave unchanged (Bypass); keep -1 for the ports the operator did not mention."
            )
        if command == "ChangeProgram":
            out["usage"] = "Needs the saved program's internal id, which you cannot look up. To switch to a saved program for good, use SubTask with mode CHANGE instead."
        if command == "SubTask":
            out["usage"] = 'No args. Put {"sub_task":{"program":"<saved program name>","mode":"INSERT"|"CHANGE"}} on the step itself (next to "command"). INSERT runs it and comes back (불러와서 실행); CHANGE switches to it for good (바꿔서/전환해서 실행).'
        return out

    def lazy(self, commands) -> list[str]:
        """Commands whose defaults the host builds from the live robot when used (factoryDataFn) and this catalog lacks."""
        return [c for c in dict.fromkeys(commands) if self.rules(c).get("hasFactoryDataFn") and self.items[c].get("defaultData") is None]

    def with_defaults(self, commands: list[str], defaults: dict) -> "Catalog":
        out = Catalog([], self.hints)
        out.items = {**self.items, **{c: {**self.items[c], "defaultData": defaults.get(c) or {}} for c in commands}}
        return out

    def func_names(self) -> list[str]:
        return [f for f in ((i.get("sdk") or {}).get("funcName") for i in self.items.values()) if f]


VAR_EXPR = re.compile(r"^[A-Za-z_]\w*(\[\d+\])?$")


def _is_number(text: str) -> bool:
    try:
        float(text)
        return True
    except ValueError:
        return False


def _val(v: object) -> bool:
    return _num(v) or (isinstance(v, str) and bool(VAR_EXPR.match(v)))


def _point_args(args: dict, parent: str | None, axes: int | None) -> dict:
    values = args.get("tar_values")
    if isinstance(values, list):
        values = [float(v) if isinstance(v, str) and _is_number(v) else v for v in values]
        args = {**args, "tar_values": values}
    if not isinstance(values, list) or not values or not all(_val(v) for v in values):
        raise ProgramValidationError("Point.args.tar_values must be numbers or variable references like P1[0]")
    if parent == "MoveXB" and args.get("method") not in (0, 1):
        raise ProgramValidationError("a Point under MoveXB needs method 0 (joint move) or 1 (linear move)")
    frame = args.get("tar_frame")
    if frame is None:
        frame = -1 if parent in ("MoveJ", "MoveJB") else 0
    relative = args.get("input_method") == 1
    if relative:
        if not args.get("tar_frame_reference_point"):
            raise ProgramValidationError("a relative Point (input_method 1) needs tar_frame_reference_point")
        if parent == "MoveJB" and frame != -1:
            raise ProgramValidationError("relative Point under MoveJB uses joint space: tar_frame -1")
        if parent in ("MoveJ", "MoveL", "MoveLB") and frame != 0:
            raise ProgramValidationError("relative Point under MoveJ/MoveL/MoveLB is an offset from a TCP pose: tar_frame 0")
    else:
        args = {k: v for k, v in args.items() if k != "tar_frame_reference_point"}
    if frame == -1:
        padded = len(values) == 7 and all(v == 0 for v in values[axes or 7:])  # the 7-slot form this tool writes back (see below)
        if axes and len(values) != axes and not padded:
            raise ProgramValidationError(f"joint Point needs exactly {axes} values (robot has {axes} axes), got {len(values)}")
        if not axes and len(values) < 6:
            raise ProgramValidationError("joint Point needs at least 6 values")
        values = [*values, *[0] * (7 - len(values))]  # core IPC takes 7 slots; axes beyond the robot's stay 0
    else:
        pin = REF.match(values[0]) if isinstance(values[0], str) else None
        same_pin = bool(pin) and len(values) >= 6 and all(v == f"{pin.group(1)}[{i}]" for i, v in enumerate(values[:6]))
        if len(values) == 6 and same_pin and pin:
            values = [*values, f"{pin.group(1)}[6]"]  # a pin stores 7 values; use its 7th, not 0
        elif same_pin and pin and len(values) == 7 and values[6] in (0, 0.0):
            values = [*values[:6], f"{pin.group(1)}[6]"]
        elif len(values) == 6 and axes == 7 and not relative and all(_num(v) for v in values):
            raise ProgramValidationError("on this 7-axis arm an absolute cartesian Point needs 7 values: the 7th is the arm's redundancy joint angle, "
                                         "which the move holds — take it from the plan's 7-value tcp (or MoveJ to the planned joints); 0 is not it")
        elif len(values) == 6:
            values = [*values, 0]  # a 6-axis arm: the controller ignores the 7th slot
        if len(values) != 7:
            raise ProgramValidationError("cartesian Point needs 7 values (x,y,z,rx,ry,rz and the redundancy joint angle, 0 on a 6-axis arm)")
    return {**POINT_ARGS, **args, "tar_values": values, "tar_frame": frame}


WEAVE_ON = "rb_manipulate_sdk.move.call_tcp_weaving_on"
WEAVE_TYPES = {1: "Trapizoidal", 2: "Sine wave", 3: "Polynomial", 4: "Ellipse", 5: "8-Shape", 6: "Lissajous", 7: "C-Shape", 8: "Diagonal"}
# one 1 s cycle of a 5 mm sine, torch along TCP -Z, weaving across the path (plane 1 follows the path); the schedule is 8 legs:
# out, dwell, back, dwell, out the other way, dwell, back, dwell
WEAVE_DEFAULTS = {"type": 2, "axis_torch": 5, "axis_weave": 1, "plane_option": 1, "user_rx": 0, "user_ry": 0, "user_rz": 0,
                  "magnitude_1": 5, "magnitude_2": 0, "phase_1": 0, "phase_2": 0,
                  "time_1": 0.25, "time_2": 0, "time_3": 0.25, "time_4": 0, "time_5": 0.25, "time_6": 0, "time_7": 0.25, "time_8": 0,
                  "scale_rate": 1, "offset_torch": 0, "offset_weave": 0, "swing_ang": 0, "distortion": 0}


def _weaving(args: dict, fields: dict, summary: str | None) -> tuple[dict, dict, str | None]:
    """Weaving steps are Off (the catalog default, no args) or On: any weave arg given, or on: true, turns it on with the
    other args at their defaults; the Program page tells them apart by funcName."""
    on = bool(args) and args.get("on") is not False  # any weave arg means on; {} or on: false means off
    args = {k: v for k, v in args.items() if k != "on"}
    if not on:
        return {}, fields, summary or "Off"
    if args.get("type") in (0, None):
        args = {**args, "type": WEAVE_DEFAULTS["type"]}
    if args["type"] not in WEAVE_TYPES:
        raise ProgramValidationError(f"Weaving.type must be one of {WEAVE_TYPES}")
    bad = [k for k, v in args.items() if k not in WEAVE_DEFAULTS or not _num(v)]
    if bad:
        raise ProgramValidationError(f"Weaving args {bad}: only {sorted(WEAVE_DEFAULTS)} with numbers")
    return {**WEAVE_DEFAULTS, **args}, {**fields, "funcName": WEAVE_ON}, summary or f"{WEAVE_TYPES[args['type']]}, On"


HOME_TYPES = {0: "Top-Level (Main) Project", 1: "Currently running (Sub) Project", 2: "Zero Posture"}
VAR_LABELS = {"STRING": "String", "NUMERIC": "Numeric", "BOOLEAN": "Boolean", "LIST": "List", "DICTIONARY": "Dictionary"}


def _v(v: object) -> str:
    """A value as the Program-page forms print it (1 not 1.0, text without the quotes args may carry)."""
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        return f"{v:g}"
    return str(v if v is not None else "").strip('"')


def _auto_summary(command: str, args: dict) -> str | None:
    """The summary the Program page writes when this command is saved in its form (None: it has no fixed format)."""
    a = args
    if command == "Wait":
        kind = a.get("wait_type") or "TIME"
        out = {"HOLDING": "Holding - ", "EXIT": "Exit - "}.get(kind, f"{_v(a.get('second'))}s")
        if a.get("mode") == "DIGITAL_INPUT":
            out += ("[And] " if a.get("and_or") == "AND" else "[Or] ") + ", ".join(f"{i}: {v}" for i, v in enumerate(a.get("signal") or []) if v != -1)
        else:
            out += _v(a.get("condition") or "")
        return out + (f", {_v(a['time_out'])} s (time out)" if a.get("time_out") else "")
    if command == "Repeat":
        if a.get("while_cond"):
            return f"While => {a['while_cond']}"
        if a.get("do_while"):
            return f"Do While => {a['do_while']}"
        if isinstance(a.get("count"), int):
            return "Infinity" if a["count"] == -1 else f"{a['count']} Times"
    if command == "PosHome":
        t = a.get("home_type", 0)
        home = HOME_TYPES.get(t, f"Global Pin {t - 3}" if isinstance(t, int) else "")
        return f"{'Move-L' if a.get('move_type') == 1 else 'Move-J'}, {home}"
    if command == "Condition" and isinstance(a.get("condition"), str):
        return a["condition"]
    if command == "Folder":
        return f"Finish At: {a['finish_at']}" if a.get("finish_at") else ""
    if command in ("Memo", "Thread"):
        return ""
    if command == "Debug":
        return _v(a.get("log_content")) if a.get("option") == "LOG" else ", ".join(map(str, a.get("variables") or []))
    if command == "Alarm":
        if a.get("option") == "ALARM":
            return f"{'User Log' if a.get('save_log') else 'Alarm'} - {_v(a.get('title'))}"
        return ""
    if command == "Variables" and isinstance(a.get("variables"), list):
        vs = [v for v in a["variables"] if isinstance(v, dict)]
        if len(vs) == 1:
            v = vs[0]
            return f"{v.get('type')}: {v['name'] + '=' if v.get('name') else ''}{_v(v.get('init_value'))}"
        counts = {VAR_LABELS[t]: sum(1 for v in vs if v.get("type") == t) for t in VAR_LABELS}
        return ", ".join(f"{k}: {n}" for k, n in counts.items() if n)
    if command == "Script" and a.get("mode", "GENERAL") == "GENERAL":
        lines = a.get("general_contents") or []
        return str(lines[0]) if len(lines) == 1 else ""
    if command == "Switch":
        return _v(a.get("switch_value"))
    if command == "Case":
        return _v(a.get("case_value"))
    if command == "Break":
        return str(a.get("break_target") or "repeat").capitalize()
    if command == "Timer":
        return f"Timer {_v(a.get('timer_no', 0))}, Reset Time: {_v(a.get('reset_time', 0))}sec"
    if command == "Goal":
        return f"Move Goal - Goal Id: {_v(a.get('goal_id'))}, Preset: {_v(a.get('preset', 0))}, Method: {_v(a.get('method', 'pp'))}"
    if command == "Target":
        return f"Move Target - X: {_v(a.get('x', 0))}m, Y: {_v(a.get('y', 0))}m, Z: {_v(a.get('z', 0))}m, {_v(a.get('rz', 0))}deg"
    if command == "Linear":
        return f"Move Linear - Axis: {str(a.get('axis_option', 'x')).upper()}, Target: {_v(a.get('target', 0))}m, Speed: {_v(a.get('speed', 0))}m/s"
    if command == "Rotate":
        return f"Move Rotate - Target: {_v(a.get('target', 0))}m, Speed: {_v(a.get('speed', 0))}m/s"
    if command == "MapLoad":
        return f"Map Load - {_v(a.get('map_name'))}"
    return None


PATTERN_TYPES = {0: ("Line (X)", 2), 1: ("Plane (X-Y)", 4), 2: ("Cube (X-Y-Z)", 8), 3: ("Random", None)}  # nexus CornerPointLength


def _pnt_name(v: object) -> object:
    if isinstance(v, list) and v and all(isinstance(x, str) and REF.match(x) for x in v):
        names = {m.group(1) for x in v if (m := REF.match(x))}
        if len(names) == 1:
            return names.pop()
    return v


def _pattern_args(args: dict, summary: str | None) -> tuple[dict, str | None]:
    args = dict(args)
    t = args.get("type", 0)
    if t not in PATTERN_TYPES:
        raise ProgramValidationError("Pattern.type must be 0 (line), 1 (plane), 2 (cube) or 3 (random)")
    if "anchor_pnt" in args:
        args["anchor_pnt"] = _pnt_name(args["anchor_pnt"])
    label, corners = PATTERN_TYPES[t]
    key = "random_pnts" if corners is None else "corner_pnts"
    pnts = [_pnt_name(v) for v in args.get(key) or []]
    if any(not isinstance(v, str) or not IDENT.match(v) for v in pnts):
        raise ProgramValidationError(f"Pattern.{key} must be point variable names like \"C1\"")
    if corners is not None and len(pnts) != corners:
        raise ProgramValidationError(f"{label} pattern needs exactly {corners} corner points, got {len(pnts)}")
    if corners is None and not pnts:
        raise ProgramValidationError("Random pattern needs random_pnts")
    args[key] = pnts
    args.pop("corner_pnts" if corners is None else "random_pnts", None)
    return args, f"ID {args.get('id', 0)}, {label}"


THREAD_TYPES = {"GENERAL": "program.options.thread.type.general", "EVENT_GENERAL": "program.options.thread.type.event"}

TEXT_ARGS = {"Debug": ("log_content",), "Alarm": ("title", "content")}


def _text(v: object) -> object:
    """Plain text in an evaluated arg must be a quoted literal, or the runtime fails to evaluate it."""
    if not isinstance(v, str) or not v:
        return v
    v = v.replace('\\"', '"')
    if len(v) >= 2 and v[0] == v[-1] and v[0] in "\"'":
        return v
    try:
        from rainbow.rb_utils.flow_manager import eval_value
    except ImportError:
        return v
    try:
        eval_value(v, variables={"local": {}, "global": {}}, get_global_variable=lambda _n: 0, get_var=lambda *_a: 0)
        return v
    except Exception:  # noqa: BLE001
        return json.dumps(v, ensure_ascii=False)


def model_view(tree: list, programs: dict, prefix: str = "") -> list:
    """Current tree as the model sees it: each step gets its position `at` ("7.1.2"), SubTask paths become sub_task."""
    by_path = {path: name for name, path in programs.items()}
    out = []
    for i, n in enumerate(n for n in tree if isinstance(n, dict)):
        n = {**n, "at": f"{prefix}{i + 1}"}
        f = n.get("fields") or {}
        if n.get("command") == "SubTask" and f.get("subTaskScriptPath") in by_path:
            n["sub_task"] = {"program": by_path[f["subTaskScriptPath"]], "mode": f.get("subTaskType") or "INSERT"}
        if n.get("children"):
            n["children"] = model_view(n["children"], programs, f"{n['at']}.")
        out.append(n)
    return out


def label_new(view: list, prefix: str = "") -> list:
    """Steps added this turn get an `at` of their own, after the highest among their siblings; labels the model already saw stay
    (a removed step leaves a gap), so every `at` it was shown this turn still points at the same step."""
    taken = [int(str(n["at"]).rsplit(".", 1)[-1]) for n in view if isinstance(n, dict) and str(n.get("at", "")).rsplit(".", 1)[-1].isdigit()]
    nxt = max(taken, default=0) + 1
    for n in view:
        if not isinstance(n, dict):
            continue
        if not n.get("at"):
            n["at"] = f"{prefix}{nxt}"
            nxt += 1
        if n.get("children"):
            label_new(n["children"], f"{n['at']}.")
    return view


def edit_step(view: list, at: object, args: object) -> list:
    """Copy of the viewed tree with the step at `at` getting `args` merged in."""
    steps = json.loads(json.dumps(view))
    nodes, idx = _locate(steps, at)
    node = nodes[idx]
    if not isinstance(args, dict):
        raise ProgramValidationError("update_step needs `at` and an `args` object")
    node["args"] = {**(node.get("args") or {}), **args}
    node.pop("summary", None)
    return steps


def _locate(steps: list, at: object) -> tuple[list, int]:
    """(sibling list, index) of the step whose `at` label matches, so several edits in one reply can all use the numbering the model saw."""
    def find(nodes):
        for i, n in enumerate(nodes):
            if isinstance(n, dict):
                if n.get("at") == str(at):
                    return nodes, i
                hit = find(n.get("children") or [])
                if hit:
                    return hit
        return None

    hit = find(steps)
    if not hit:
        raise ProgramValidationError(f"no step at {at!r}; use the `at` shown in the current program")
    return hit


def insert_steps(view: list, steps: object, after: object = None, into: object = None) -> list:
    """Copy of the viewed tree with `steps` appended at top level, after step `after`, or as last children of step `into`."""
    tree = json.loads(json.dumps(view))
    if not isinstance(steps, list) or not steps:
        raise ProgramValidationError("add_steps needs a non-empty `steps` list")
    if into:
        nodes, idx = _locate(tree, into)
        nodes[idx].setdefault("children", []).extend(steps)
    elif str(after) == "0":
        tree[0:0] = steps
    elif after:
        nodes, idx = _locate(tree, after)
        nodes[idx + 1:idx + 1] = steps
    else:
        tree.extend(steps)
    return tree


def remove_steps(view: list, ats: object) -> list:
    """Copy of the viewed tree without the steps at `ats`."""
    tree = json.loads(json.dumps(view))
    if not isinstance(ats, list) or not ats:
        raise ProgramValidationError("remove_steps needs a non-empty `at` list")
    for at in ats:
        nodes, idx = _locate(tree, at)
        del nodes[idx]
    return tree


def merge_current(steps: object, view: list) -> object:
    """Re-sent steps that carry the `at` of a current step inherit that step's args (the model tends to drop fields it did not touch)."""
    by_at = {n["at"]: n for n in _walk(view) if n and n.get("at")}

    def fill(nodes):
        for n in nodes if isinstance(nodes, list) else []:
            if isinstance(n, dict):
                cur = by_at.get(str(n.get("at")))
                if cur and cur.get("command") == n.get("command"):
                    n["args"] = {**(cur.get("args") or {}), **(n.get("args") or {})}
                fill(n.get("children"))

    fill(steps)
    return steps


def keep_subtasks(steps: object, current: list, programs: dict) -> object:
    """Fill sub_task on re-sent SubTask steps the model left bare, from the current program's SubTasks in order."""
    known = [n["sub_task"] for n in _walk(model_view(current or [], programs)) if n and n.get("command") == "SubTask" and n.get("sub_task")]

    def fill(nodes):
        for n in nodes if isinstance(nodes, list) else []:
            if isinstance(n, dict):
                raw = n.get("args")
                args: dict = raw if isinstance(raw, dict) else {}
                if n.get("command") == "SubTask" and not n.get("sub_task") and not args.get("sub_task") and known:
                    n["sub_task"] = known.pop(0)
                fill(n.get("children"))

    fill(steps)
    return steps


def _repeat_args(args: dict) -> dict:
    """The runtime honours count first, so a while/do_while loop must send count None (as the Repeat form does)."""
    loop = {k: v for k in ("while_cond", "do_while") if isinstance(v := args.get(k), str) and v.strip()}
    if not loop:
        if not isinstance(args.get("count"), int):
            raise ProgramValidationError("Repeat needs count (N, or -1 forever) or while_cond")
        return {**args, "while_cond": "", "do_while": ""}
    return {**args, "count": None, "while_cond": loop.get("while_cond", ""), "do_while": loop.get("do_while", "")}


def _node(node: object, catalog: Catalog | None, parent: dict | None, axes_map: dict, programs: dict, banned: frozenset = frozenset(), task: str | None = None) -> dict:
    parent_cmd = parent.get("command") if parent else None
    if not isinstance(node, dict):
        raise ProgramValidationError("step must be an object")
    command = node.get("command")
    if not isinstance(command, str) or not command:
        raise ProgramValidationError("step.command is required")
    if catalog and catalog.items and command not in catalog.items:
        raise ProgramValidationError(f"unknown command: {command}")
    args = node.get("args") or {}
    if not isinstance(args, dict):
        raise ProgramValidationError(f"{command}.args must be an object")
    children = node.get("children") or []
    if not isinstance(children, list):
        raise ProgramValidationError(f"{command}.children must be a list")

    if command in banned:
        raise ProgramValidationError(f"{command} is not allowed inside this block (e.g. no motion or nested threads inside a Thread)")
    if command == "Sync" and len(axes_map) <= 1:
        raise ProgramValidationError("Sync waits for the robot's other components; this robot has only one, so it does nothing — leave it out and tell the operator why")
    if command == "Thread" and parent is not None:
        raise ProgramValidationError("Thread must be a top-level step")
    if command == "Thread" and args.get("thread_type", "GENERAL") not in THREAD_TYPES:
        raise ProgramValidationError("Thread.thread_type must be GENERAL (starts by itself) or EVENT_GENERAL (runs when a CallEvent calls it)")
    if command == "Thread":
        kids = [c for c in children if isinstance(c, dict)]
        if args.get("thread_type") == "EVENT_GENERAL" and any(c.get("command") == "Repeat" and (c.get("args") or {}).get("count") == -1 for c in kids):
            raise ProgramValidationError("an event thread runs once per CallEvent: no infinite Repeat inside it")
        if kids and all(n.get("command") in ("Wait", "Repeat", "Folder", "Memo") for n in _walk(kids) if isinstance(n, dict)):
            raise ProgramValidationError("the thread has no real action, only Wait/Repeat placeholders; ask the operator what it should do")
    if command == "Thread" and args.get("thread_type", "GENERAL") == "GENERAL" and any(isinstance(c, dict) and c.get("command") == "Condition" for c in children) and not any(
        isinstance(n, dict) and n.get("command") == "Repeat" for n in _walk([c for c in children if isinstance(c, dict)])
    ):
        raise ProgramValidationError("a Thread runs once: a Condition directly inside it is checked a single time. Wrap the Condition in Repeat {\"count\": -1} with a short Wait to keep watching")
    rules = catalog.rules(command) if catalog else {}
    if catalog and rules.get("hasFactoryDataFn") and command not in ("Point", "PinPoint", "PinJoint"):
        # nexus only merges static data.args; factory defaults (Thread.thread_type, Condition.condition_type) must be sent
        defaults = ((catalog.items.get(command) or {}).get("defaultData") or {}).get("args") or {}
        args = {**defaults, **args}
    if rules.get("requireChildren") and not children:
        raise ProgramValidationError(
            f"{command} cannot be left without steps inside. Either remove the {command} itself as well, add its real content in the same reply, or ask the operator what should go inside"
        )
    if rules.get("requireParent") and parent_cmd is None:
        raise ProgramValidationError(f"{command} must be nested under a parent command")
    if rules.get("allowParents") and parent_cmd not in rules["allowParents"]:
        raise ProgramValidationError(f"{command} only allowed under {rules['allowParents']}")
    allow = rules.get("allowChildren")
    if allow:
        for c in children:
            if not (isinstance(c, dict) and c.get("command") in allow):
                raise ProgramValidationError(f"{command} children must be one of {allow}")

    summary = node.get("summary") if isinstance(node.get("summary"), str) else None
    fields: dict = {}
    if command == "SubTask":
        raw = node.get("sub_task") or (args.get("sub_task") if isinstance(args, dict) else None)
        sub: dict = raw if isinstance(raw, dict) else {}
        name, mode = sub.get("program"), sub.get("mode")
        if mode not in ("INSERT", "CHANGE"):
            raise ProgramValidationError("SubTask.sub_task.mode must be INSERT (run it and come back) or CHANGE (switch to it)")
        if not isinstance(name, str) or name not in programs:
            raise ProgramValidationError(
                f"SubTask.sub_task.program must be one of {sorted(programs)} (the program being edited cannot call itself)"
            )
        fields = {"subTaskType": mode, "subTaskScriptPath": programs[name]}
        summary = f"Task: {name}, Type: {'Change' if mode == 'CHANGE' else 'Load'}"
        args = {}
        children = []
    if command in ("PinPoint", "PinJoint"):
        var = args.get("variable_name")
        name = var.get("name") if isinstance(var, dict) else var if isinstance(var, str) else None
        raw_target = args.get("target")
        target: dict = raw_target if isinstance(raw_target, dict) else {}
        if not target.get("tar_values"):
            # a pin declared without a position: the operator sets it on the Program page
            target = {"tar_frame": 0 if command == "PinPoint" else -1, "tar_unit": 0, **target, "tar_values": [0] * 7}
            args = {**args, "target": target}
        values = target.get("tar_values")
        if isinstance(values, list) and len(values) < 7:
            target = {**target, "tar_values": [*values, *[0] * (7 - len(values))]}
            args = {**args, "target": target}
        if name:
            fields = {**fields, "name": name}
        if isinstance(target.get("tar_values"), list):
            summary = f"Absolute , {_fmt(target['tar_values'])}"
    if command == "Point":
        component = (parent or {}).get("args", {}).get("robot_model") if parent else None
        # a move without its own robot_model (empty or "$parent…") runs on the component of its Task
        axes = axes_map.get(component) if component in axes_map else axes_map.get(task) if task else None
        if axes is None and len(axes_map) == 1:
            axes = next(iter(axes_map.values()))
        args = _point_args(args, parent_cmd, axes)
        ref = args.get("tar_frame_reference_point")
        mode = "Relative" if args.get("input_method") == 1 else "Absolute"
        summary = f"{mode}{f' ({ref})' if mode == 'Relative' and ref else ''}, {_fmt(args['tar_values'])}"
    elif (fixed := _auto_summary(command, args)) is not None:
        summary = fixed
    if command == "Pattern":
        args, summary = _pattern_args(args, summary)

    if command == "Sync":
        flag = str(args.get("flag") or "").strip()
        if not flag:
            raise ProgramValidationError("Sync needs a flag: the name of the meeting point")
        # the Sync form picks flags 1-10 from a list (Select) or takes any text (Direct)
        mode = "Select" if flag in SELECT_FLAGS else "Direct"
        args = {"option": 0, **args, "flag": flag, "select_mode": mode}
        summary = f"Flag => {flag}" + (f", Timeout:{_v(args['timeout'])}" if args.get("timeout") else "")
    if command == "Thread":
        fields = {**fields, "name": THREAD_TYPES[args.get("thread_type", "GENERAL")]}
    if command == "CallEvent":
        if not isinstance(args.get("index"), int) or args["index"] < 0:
            raise ProgramValidationError("CallEvent.index must be the 0-based number of an event thread")
        summary = f"Call: Ev Th {args['index'] + 1}"
    if command == "Repeat":
        args = _repeat_args(args)
    for key in TEXT_ARGS.get(command, ()):
        if key in args:
            args = {**args, key: _text(args[key])}
    if command == "Variables":
        for v in args.get("variables") or []:
            if not isinstance(v, dict) or not v.get("name") or v.get("type") not in VAR_TYPES or "init_value" not in v:
                raise ProgramValidationError(
                    f"Variables entries must be {{type: one of {list(VAR_TYPES)}, name, init_value}} — got {v}"
                )
    if command == "Weaving":
        args, fields, summary = _weaving(args, fields, summary)
    if catalog and command in catalog.items:
        data = catalog.items[command].get("defaultData") or {}
        for key in ("funcName", "postFuncName"):
            if data.get(key) and not fields.get(key):
                fields = {**fields, key: data[key]}
    out = {"command": command, "args": args, "summary": summary}
    if fields:
        out["fields"] = fields
    if children:
        inner = banned | frozenset(rules.get("notAllowChildren") or [])
        out["children"] = [_node(c, catalog, out, axes_map, programs, inner, task) for c in children]
    return out


def to_tree(nodes: object, catalog: Catalog | None = None, axes_map: dict | None = None, programs: dict | None = None, task: str | None = None) -> list[dict]:
    if not isinstance(nodes, list):
        raise ProgramValidationError("program.steps must be a list (empty clears the program)")
    tree = [_node(n, catalog, None, axes_map or {}, programs or {}, task=task) for n in nodes]
    events = sum(1 for n in tree if n["command"] == "Thread" and n["args"].get("thread_type") == "EVENT_GENERAL")
    for n in _walk(tree):
        if n.get("command") == "CallEvent" and n["args"]["index"] >= events:
            raise ProgramValidationError(f"CallEvent.index {n['args']['index']} but the program has {events} event thread(s); add a Thread with thread_type EVENT_GENERAL first")
    return tree


SELECT_FLAGS = {str(i) for i in range(1, 11)}
TASK = "Task"  # one per component on a multi-component robot; each is that component's main task


def wrap_tasks(by_component: dict, robot: dict | None) -> list[dict]:
    """The robot's program as the model sees it: one Task per component, in the robot's component order."""
    comps = (robot or {}).get("components") or {}
    return [
        {"command": TASK, "component": c, "summary": comps[c].get("alias") or c, "children": by_component.get(c) or []}
        for c in comps
    ]


def keep_tasks(steps: object, view: list) -> object:
    """Components the model's steps leave out keep their current task."""
    if not isinstance(steps, list):
        return steps
    sent = {n.get("component") for n in steps if isinstance(n, dict)}
    order = [n.get("component") for n in view]
    kept = steps + [n for n in view if n.get("component") not in sent]
    return sorted(kept, key=lambda n: order.index(n.get("component")) if isinstance(n, dict) and n.get("component") in order else len(order))


RATIO_VEL_MAX = 0.95  # a 100 % joint speed plans the slowest joint at exactly the motor limit the core then checks with ">": rounding fails it (code 314)


def vocabulary(catalog: "Catalog | None", robot: dict | None, program_names: list[str] | None) -> list[str]:
    """Words this robot's operator is likely to say: command display names, component aliases, saved program names.
    For picking among speech-recognition readings; all of it comes from the robot and the Program page, none is written here."""
    words: list[str] = []
    for item in (catalog.items.values() if catalog else []):
        words += [str(x) for x in [*(item.get("titles") or []), item.get("title")] if x]
    for c in ((robot or {}).get("components") or {}).values():
        if isinstance(c, dict) and c.get("alias"):
            words.append(str(c["alias"]))
    words += [str(n) for n in program_names or []]
    out: list[str] = []
    for w in words:
        for token in w.replace("/", " ").split():
            if len(token) >= 2 and token not in out:
                out.append(token)
    return sorted(out, key=len, reverse=True)


def cap_speeds(tree: list, vel: float = RATIO_VEL_MAX) -> None:
    """Ratio speeds (spd_mode 0) of every Point capped at vel, in place."""
    for s in _walk(tree):
        a = s.get("args") or {}
        if s.get("command") == "Point" and a.get("spd_mode", 0) == 0 and isinstance(a.get("spd_vel_para"), (int, float)) and a["spd_vel_para"] > vel:
            s["args"] = {**a, "spd_vel_para": vel}


def to_robot_tree(nodes: object, catalog: Catalog | None, robot: dict | None, programs: dict | None = None) -> list[dict]:
    """to_tree for the whole robot: a multi-component robot's program is one Task per component, kept consistent
    (each Task's commands fit its component, every Sync flag is reached by at least two components)."""
    comps = (robot or {}).get("components") or {}
    amap = axes_map(robot)
    if len(comps) <= 1:
        return to_tree(nodes, catalog, amap, programs)
    if not isinstance(nodes, list):
        raise ProgramValidationError("program.steps must be a list of Tasks")
    out: list[dict] = []
    for n in nodes:
        if not (isinstance(n, dict) and n.get("command") == TASK):
            raise ProgramValidationError(
                'this robot has several components: the top level is one {"command":"Task","component":"<id>","children":[...]} per component; put steps inside the right Task (add_steps into its `at`)'
            )
        c = n.get("component")
        if c not in comps:
            raise ProgramValidationError(f"Task.component must be one of {sorted(comps)}")
        if any(t["component"] == c for t in out):
            raise ProgramValidationError(f"two Tasks for {c}: one Task per component")
        kind = comps[c].get("be_service") or ""
        children = to_tree(n.get("children") or [], catalog, amap, programs, task=c)
        for s in _walk(children):
            used = (s.get("args") or {}).get("robot_model")
            if used in comps and used != c:
                raise ProgramValidationError(f"a step in {c}'s Task uses robot_model '{used}'; steps run on the component of their Task")
            if isinstance(used, str) and not used.startswith("$parent"):
                # the robot's own model (e.g. RBY2) has no core of its own: the step's commands go to this component
                s["args"] = {**s["args"], "robot_model": c}
            source = ((catalog.items.get(s["command"]) or {}).get("source") if catalog else None) or ""
            if source in ("manipulate", "amr") and kind in ("manipulate", "amr") and source != kind:
                raise ProgramValidationError(f"{s['command']} is a {source} command but {c} ({comps[c].get('alias') or c}) is {kind}")
        out.append({"command": TASK, "component": c, "summary": comps[c].get("alias") or c, "children": children})
    flags: dict[str, set] = {}
    for t in out:
        for s in _walk(t["children"]):
            if s["command"] == "Sync":
                flags.setdefault(str(s["args"].get("flag")), set()).add(t["component"])
    lone = {f: next(iter(cs)) for f, cs in flags.items() if len(cs) < 2}
    if lone:
        raise ProgramValidationError(
            "a Sync flag joins the components whose Tasks reach it; put the same flag in each component that must wait — "
            "in ONE reply (several add_steps calls in the same reply are applied together) or by sending the changed Tasks with `program`: "
            + ", ".join(f"flag {f} is only in {c}" for f, c in lone.items())
        )
    return out


def task_trees(tree: list) -> list[tuple[str | None, list]]:
    """(component, steps) per task: the Tasks of a multi-component program, or the single program."""
    if tree and all(isinstance(n, dict) and n.get("command") == TASK for n in tree):
        return [(n["component"], n.get("children") or []) for n in tree]
    return [(None, tree)]


def preview_lines(tree: list, depth: int = 0) -> list[str]:
    lines = []
    for n in tree:
        label = n.get("command", "?")
        if n.get("summary"):
            label += f"  {n['summary']}"
        elif n.get("args"):
            label += "  " + json.dumps(n["args"], ensure_ascii=False, separators=(",", ":"))[:60]
        lines.append("  " * depth + label)
        if n.get("children"):
            lines.extend(preview_lines(n["children"], depth + 1))
    return lines


class MuscatApiError(RuntimeError):
    pass


def _request(base_url: str, token: str, method: str, path: str, body: dict | None = None) -> dict:
    data = json.dumps(body).encode() if body is not None else None
    headers = {"Content-Type": "application/json"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(f"{base_url.rstrip('/')}{path}", data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=4) as resp:
            raw = resp.read()
    except urllib.error.HTTPError as e:
        raise MuscatApiError(f"{method} {path} -> {e.code}: {e.read().decode(errors='replace')[:300]}") from e
    except urllib.error.URLError as e:
        raise MuscatApiError(f"{method} {path} -> {e.reason}") from e
    except TimeoutError as e:
        raise MuscatApiError(f"{method} {path} -> {e}") from e
    try:
        return json.loads(raw) if raw else {}
    except json.JSONDecodeError as e:
        raise MuscatApiError(f"{method} {path} -> {e}") from e


def robot_info(base_url: str, token: str) -> dict:
    res = _request(base_url, token, "GET", "/common/get-robot-info")
    info = res.get("info") or {}
    model_info = res.get("modelInfo") or {}
    model = info.get("robotModel", "")
    components: dict[str, dict] = {c: {} for c in (info.get("components") or [])}
    link_map: dict = {}
    if model:
        try:
            link_map = _request(base_url, token, "GET", f"/common/{model}/robot-urdf-link-map")
        except MuscatApiError:
            link_map = {}
        for name, comp in (link_map.get("components") or {}).items():
            joints = comp.get("jointNames") or comp.get("mapper") or []  # the controller's joint order, as URDF joint names (mapper: its older name)
            components[name] = {
                "be_service": comp.get("beService", ""),
                "axes": len(joints),
                "joints": joints,
                "tcp_joints": comp.get("tcpJointName") or [],  # the joint whose child link is the TCP (reach.Model)
            }
    if len(components) > 1:
        # the Program page names each column by its alias (Right Arm, Torso…); the operator uses those names
        query = "&".join(f"namespaces%5B%5D={urllib.parse.quote(c)}" for c in components)
        try:
            state = _request(base_url, token, "GET", f"/common/system_state?{query}")
        except MuscatApiError:
            state = {}
        for sw in state.get("core_sw_list") or []:
            comp = components.get(sw.get("model"))
            if comp is not None:
                comp["alias"] = sw.get("alias") or ""
                comp["be_service"] = comp.get("be_service") or sw.get("be_service") or ""
    return {
        "robot_model": model,
        "robot_name": info.get("robotName", ""),
        "program_id": info.get("programId") or "",
        "be_service": model_info.get("be_service", ""),
        "components": components,
        # the model's files are <assets>/models/<urdf>/<urdf>.urdf, the ones the 3D view loads (models.py)
        "urdf": str(link_map.get("urdfFileName") or "").removesuffix(".urdf") if model else "",
    }


def list_program_names(base_url: str, token: str, robot_model: str, current_program_id: str = "") -> list[str]:
    """Names of the saved programs for this robot (one request), without the program being edited."""
    res = _request(base_url, token, "GET", "/common/programs")
    items = res if isinstance(res, list) else (res.get("programs") or [])
    return [
        p["name"]
        for p in items
        if isinstance(p, dict) and p.get("name") and (not robot_model or p.get("robotModel") == robot_model) and p.get("programId") != current_program_id
    ]


def list_programs(base_url: str, token: str, robot_model: str, current_program_id: str = "", limit: int = 50) -> dict[str, str]:
    """Saved programs this program may call as a sub task — never the program itself."""
    res = _request(base_url, token, "GET", "/common/programs")
    items = res if isinstance(res, list) else (res.get("programs") or [])
    out: dict[str, str] = {}
    for prog in items[:limit]:
        if not isinstance(prog, dict) or (robot_model and prog.get("robotModel") != robot_model):
            continue
        if current_program_id and prog.get("programId") == current_program_id:
            continue
        try:
            tasks = _request(base_url, token, "GET", f"/common/program/main-tasks/{prog['programId']}").get("tasks") or []
        except MuscatApiError:
            continue
        task = next((t for t in tasks if t.get("robotModel") == prog.get("robotModel")), tasks[0] if tasks else None)
        if task and task.get("scriptPath") and task.get("scriptName"):
            out[prog["name"]] = f"{task['scriptPath']}/{task['scriptName']}.{task.get('extension') or 'py'}"
    return out


def axes_map(robot: dict | None) -> dict:
    return {name: c.get("axes", 0) for name, c in ((robot or {}).get("components") or {}).items() if isinstance(c, dict)}


REF = re.compile(r"^([A-Za-z_]\w*)\[\d+\]$")


def commands_in(nodes: object) -> list[str]:
    out: list[str] = []
    for n in nodes if isinstance(nodes, list) else []:
        if isinstance(n, dict):
            if isinstance(n.get("command"), str):
                out.append(n["command"])
            out += commands_in(n.get("children"))
    return out


def _walk(tree: list):
    for n in tree:
        yield n
        yield from _walk(n.get("children") or [])


IDENT = re.compile(r"^[A-Za-z_]\w*$")
POINT_KEYS = ("anchor_pnt", "corner_pnts", "random_pnts", "tar_frame_reference_point", "reference_target")


def _point_names(value) -> list[str]:
    if isinstance(value, str):
        return [value] if IDENT.match(value) and not value.startswith("RB_") else []
    if isinstance(value, list):
        return [n for v in value for n in _point_names(v)]
    return []


def _strings(value):
    if isinstance(value, str):
        yield value
    elif isinstance(value, list):
        for v in value:
            yield from _strings(v)
    elif isinstance(value, dict):
        for k, v in value.items():
            if k != "variable_name":
                yield from _strings(v)


def undeclared_refs(tree: list) -> list[str]:
    declared: set[str] = set()
    used: list[str] = []
    for n in _walk(tree):
        args = n.get("args") or {}
        var = args.get("variable_name")
        if isinstance(var, dict) and var.get("name"):
            declared.add(var["name"])
        elif isinstance(var, str) and var:
            declared.add(var)
        for v in args.get("variables") or []:
            if isinstance(v, dict) and v.get("name"):
                declared.add(v["name"])
        for value in _strings(args):
            m = REF.match(value)
            if m and m.group(1) not in used:
                used.append(m.group(1))
        for key in POINT_KEYS:
            for name in _point_names(args.get(key)):
                if name not in used:
                    used.append(name)
    import dryrun  # noqa: PLC0415

    for name in sorted(dryrun.expression_names(tree)):
        if name not in used:
            used.append(name)
    return [name for name in used if name not in declared]
