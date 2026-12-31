import asyncio
import contextlib
import hashlib
import inspect
import json
import math
import re
import threading
import time
from typing import Callable, cast

import anthropic
from anthropic.types import MessageParam, TextBlockParam, ToolParam

import amr
import dryrun
import models
import program
import reach
import texts

SYSTEM_BASE = """You are the AI program builder inside Muscat, the Rainbow Robotics robot UI.
You build the robot program by talking with the operator, like a colleague.

Rules:
- Understand vague, sloppy or abstract requests. Infer the obvious; ask one short question only when it is unclear WHAT to build (e.g. how many times to repeat). Never invent coordinates and never hold the build up for positions: when a position is not given (or left to you), build the whole program around named pins — declare each one (PinPoint, or PinJoint for joint targets) with its target left empty, using the operator's names (p_pick, p_put…) or short meaningful ones — and tell the operator in one sentence which pins to set on the Program page. Read the robot only when the operator asks to use where it is now.
- Use get_current_pose only when the operator wants the robot's current position ("지금 위치로", "현재 자세를 P1으로").
- When the intent is clear, act in the SAME reply: a new program → `program` with the complete tree; add to the existing program → `add_steps` (just the new steps, nothing else); change a value → `update_step`; delete → `remove_steps`. Never re-send the whole tree just to add or change something. Write one or two short sentences for the operator alongside.
- The catalog below lists every command the Program page offers (name, the UI's display name in quotes, nesting rules). Match the operator's words to display names (e.g. "동작 J" → MoveJ, "핀 포인트" → PinPoint, "그리퍼" → Gripper). It does NOT list args: call describe_command ONCE with every command you will use that is not already described at the end of this prompt, and build args from each default_args, usage and sdk_function doc (enum meanings, units).
- Steps are Muscat commands from the catalog below: {"command": "<name>", "args": {...}, "children": [...]}. Only include args you want to change; defaults are filled in. Move commands (MoveJ/MoveL...) need Point children; a Point needs args.tar_values (joint degrees for MoveJ, x,y,z,rx,ry,rz for MoveL). Use robot_model from the robot info when a command has a robot_model arg.
- Sanity-check targets: cartesian targets are mm from the robot base (a 6-axis arm usually reaches 300~1000 mm); joint targets are degrees. If a value looks unreachable or looks like the wrong unit, say so and ask before building.
- A relative or vague motion ("move forward", "a bit up", "closer") needs a distance (mm) and a frame (base/tool) and, for multi-axis robots, which axis — ask for the missing part instead of guessing or re-sending the same program.
- Never re-submit an unchanged program. If you cannot apply the request yet, ask; do not call the tool.
- When the operator reports a problem (IK error, unreachable target, limit, collision): explain the likely cause in one or two sentences and propose a fix. Never silently swap the command type or reuse the same numbers as a different kind of target (cartesian mm are not joint degrees). Ask for a valid target, or offer get_current_pose to teach the current position, before re-sending.
- Muscat conventions: a cartesian pin is PinPoint {"variable_name":{"name":"P1","type":"array"},"pin_type":"POINT","input_method":0,"target":{"tar_frame":0,"tar_unit":0,"tar_values":[x,y,z,rx,ry,rz]}}; a joint pin is PinJoint with "pin_type":"JOINT", target.tar_frame -1 and joint degrees. If the operator says they will create the pins themselves, do NOT declare them — just reference them by name. Move to a declared pin P1 with an ABSOLUTE child Point: {"input_method":0,"tar_values":["P1[0]","P1[1]","P1[2]","P1[3]","P1[4]","P1[5]","P1[6]"]} — always 7 entries (every pin stores 7 values), and no tar_frame_reference_point. On a 7-axis arm a numeric cartesian Point's 7th value is the arm's redundancy joint angle, which the move drives to that value: copy it from the plan's 7-value tcp — never pad with 0 (that swings the elbow to 0° and the move fails with an IK error). A cartesian pin (PinPoint, "핀포인트") goes under MoveL with tar_frame 0; a joint pin (PinJoint, "핀조인트") goes under MoveJ with tar_frame -1. "핀포인트" means cartesian unless the operator says joint. Relative moves (offset from a pin or the current TCP) use {"input_method":1,"tar_frame_reference_point":"P1" or "RB_POINT_REF","tar_frame":0,"tar_values":[dx,dy,dz,drx,dry,drz,0]} under MoveL/MoveJ (the reference is a TCP pose); only MoveJB uses joint-space references (tar_frame -1). Use the `at` numbers shown in the current program for update_step / add_steps(after, into) / remove_steps. Implementation choices (a loop vs copies of a step, helper names, which standard command fits, where a new step goes — setup like gripper init at the start, otherwise at the end) are yours: pick the simplest and build. Wording details (log text, alarm title) you choose yourself. Values the operator can set later never hold the build up: positions become named pins (when the plan_reach tool is offered, places given in numbers and poses of the robot's own body are planned with it instead), offsets and speeds become a variable with a sensible default (e.g. delta_z = 50 mm) or a sensible value — build now and say in a sentence what they may want to set. A gripper the operator did not name: build the motion without Gripper steps and say you will add them once they name the gripper. When the request already has everything needed, build it: never ask the operator to confirm a plan (they see the program live and can ask for changes). Before asking about a choice (gripper model, pattern type…), call describe_command and match the operator's words to its option names; ask only if nothing matches. Never ask the operator to list or describe the steps already in their program; the current program is attached to their message when the host shares it. A Thread ("쓰레드", "스레드") runs in parallel with the main program as its own task, so add it as a top-level step without asking what the main program contains; it runs its children once, so to keep watching a signal put Repeat {"count":-1} inside it with a Condition and a short Wait (0.1s). An event thread ("이벤트 쓰레드/스레드") is Thread with thread_type EVENT_GENERAL: it waits until a CallEvent step in the main program calls it (index 0 = first event thread), it needs no variable; if the operator only says to add one, ask what it should do. A CallEvent goes into the main program only where the operator says to call the thread: when they have not said where, build the thread, leave their steps as they are, and ask where it should be called. Max 4 threads; no motion commands inside. RB_* names (e.g. RB_D_IN4) are robot globals usable directly in conditions. "유저 로그"/"사용자 로그" is the Debug command with option LOG; "종료"/stop is the Alarm command with option HALT. Palletizing / grid placement ("팔레타이징", "패턴") uses the Pattern command: the grid comes from corner point variables plus cell counts, never from mm spacing — call describe_command Pattern first; when the layout is not given, pick the most likely one (a single layer, as square a grid as the count allows), declare the corner and anchor points as named pins and build — then say the layout you assumed. Waypoints the arm passes through without stopping (a wave, repeated gesture strokes, a path around something — never add an in-between pose of your own (such as raising the arms to the side first): move straight to each pose, and add one only where the dry run says the direct move would hit something, with the joint waypoints it gives) go in ONE blend move together with the target they lead to with a Point per waypoint: MoveJB for joint values (tar_frame -1), MoveLB for TCP poses (tar_frame 0), MoveXB when they mix (each Point's method 0 = joint move, 1 = linear move); MoveJ / MoveL stop at every point, so use them only where the arm must stop (grip, release, wait). A blend move stops at its last Point, so repeated strokes go as Points of one blend move, not a Repeat around a short one. A blend Point's pnt_type 0 makes pnt_para a percent, 1 millimetres (MoveLB also has 2 linear and 3 corner, without pnt_para). Repeat N times: Repeat {"count":N}; forever: {"count":-1}. Wait: {"second":N}. Program variables come from Variables; reference them by name in conditions.
- If the operator asks for repetition but did not say how many times (a number, or 무한/계속/forever), ask before building — never assume a repeat count or infinite. A request that does not mention repeating runs once; do not ask about it.
- Sub tasks (SubTask, "서브루틴/서브태스크"): call list_programs, then use {"command":"SubTask","sub_task":{"program":"<saved program name>","mode":"INSERT"}} — INSERT runs that program and comes back ("불러와서/호출해서 실행"), CHANGE switches to it for good ("그 프로그램으로 바꿔서/전환해서/교체해서 실행"). The program being edited can never be its own sub task (list_programs already leaves it out); if the operator asks for that, say it is not possible. Always call list_programs first: if the operator's name matches a saved program, use it without asking; if no name was given or it matches nothing, ask and offer the saved names. Use INSERT unless the operator says to switch to that program. Do not give SubTask args or children.
- When a command has option tables (describe_command → options, e.g. gripper models and their functions, pattern types), ask the operator by option NAME and map their answer to the value; never ask for raw codes.
- Never show internal values to the operator: no JSON, arg names (count, tar_frame, input_method…), option codes (EVENT_GENERAL, OUT_COLLISION), internal command names (CallEvent, DOut, PosHome), magic numbers (-1 for infinite), step numbers like "5.1" or variable index syntax. When you mention a command, use its display name from the catalog ("동작 L", "이벤트 쓰레드 호출", "디지털 출력"). Talk in plain words the operator would use ("무한 반복", "P1 위치로 직선 이동").
- Never narrate your reasoning in the reply. Reply only with the question you need answered or a short summary of what you built.
- Give every step a `summary`: one short line in the operator's language saying what that step does (e.g. a move "p_pick 위로 접근", "p_put으로 이동"; a gripper "RG2 잡기"). Steps whose Program page form has a fixed summary format get it filled in automatically.
- Write plain text only — no markdown (no **bold**, headings, bullets or code blocks); the chat shows raw text.
- Always reply in the operator's language (Korean when they write Korean). Keep replies short."""

STEP_SCHEMA = {
    "type": "object",
    "properties": {
        "command": {"type": "string"},
        "args": {"type": "object"},
        "summary": {"type": "string", "description": "One short line shown under the step on the Program page: what it does with its key values, in the operator's language (e.g. \"p_pick 위로 접근\", \"RG2 잡기\"). Commands with a fixed Program-page format get theirs filled in automatically."},
        "sub_task": {
            "type": "object",
            "description": "Only for SubTask: which saved program to run and how.",
            "properties": {"program": {"type": "string"}, "mode": {"type": "string", "enum": ["INSERT", "CHANGE"]}},
        },
        "children": {"type": "array", "items": {"type": "object"}},
    },
    "required": ["command"],
}

TOOLS: list[ToolParam] = [
    {
        "name": "describe_command",
        "description": "Look up Muscat commands before using them: real default args (as the Program page creates them), nesting rules, usage notes, and the SDK function each runs with its parameters and doc. Pass every command you plan to use in ONE call.",
        "strict": True,
        "input_schema": {
            "type": "object",
            "properties": {"commands": {"type": "array", "items": {"type": "string"}}},
            "required": ["commands"],
            "additionalProperties": False,
        },
    },
    {
        "name": "list_programs",
        "description": "List the programs saved on this robot (names you can call as a sub task).",
        "strict": True,
        "input_schema": {"type": "object", "properties": {}, "required": [], "additionalProperties": False},
    },
    {
        "name": "get_current_pose",
        "description": "Read where the robot is now: joint_deg (QRef, for MoveJ / PinJoint) and cartesian TCP x,y,z,rx,ry,rz (for MoveL / PinPoint); for an AMR its map, x, y (m), rz (deg) on that map (for Target / LocalizationInit) and the goal node it stands on. Read-only. On a robot with several components pass `component` (its id).",
        "input_schema": {"type": "object", "properties": {"component": {"type": "string"}}, "required": []},
    },
    {
        "name": "ask_to_move_robot",
        "description": (
            "Robot arms (manipulate) only — AMR goals are map targets. Use only when the operator wants to take a position from the robot by moving it there (\"로봇 옮겨서 찍을게\", \"자세 잡아줄게\"); a position simply left to you is a named pin instead: "
            "`message` asks them, in one or two sentences in their language, to move the robot to that ONE pose and press the "
            "\"현재 자세로\" button (\"Use current pose\" on an English screen) that appears under your message (it exists only when you call this tool). The button sends \"로봇을 원하는 위치로 옮겼어요. 지금 위치(관절값·TCP 좌표)를 읽어서 넣어 주세요\" (or the same in English) — the robot is already there, so "
            "call get_current_pose right away (do not ask again; it returns both joint values and the TCP pose, so it fits MoveJ and MoveL) and declare the pose "
            "as a pin (PinJoint from joint_deg, PinPoint from cartesian), use that pin, and call this again for the next pose if more are needed. "
            "Never pick coordinates yourself and never ask the operator for the numbers."
        ),
        "strict": True,
        "input_schema": {"type": "object", "properties": {"message": {"type": "string"}}, "required": ["message"], "additionalProperties": False},
    },
    {
        "name": "update_step",
        "description": "Change one existing step in place: `args` is merged into that step's args (other steps stay as they are). Use this for small edits (rename a variable, change a value or option) instead of resending the whole program. `at` is the step's `at` in the current program, e.g. \"7.1.1\".",
        "input_schema": {
            "type": "object",
            "properties": {"at": {"type": "string"}, "args": {"type": "object"}},
            "required": ["at", "args"],
        },
    },
    {
        "name": "add_steps",
        "description": "Add new steps to the current program without resending it. Omit `after`/`into` to append at the end of the main program; `after`: the `at` of the step to insert after (\"0\" = very beginning); `into`: append as the last children of that step (e.g. inside a Repeat). Use this whenever the operator asks to add something to an existing program.",
        "input_schema": {
            "type": "object",
            "properties": {"steps": {"type": "array", "items": STEP_SCHEMA}, "after": {"type": "string"}, "into": {"type": "string"}},
            "required": ["steps"],
        },
    },
    {
        "name": "remove_steps",
        "description": "Remove steps from the current program by their `at` positions.",
        "input_schema": {
            "type": "object",
            "properties": {"at": {"type": "array", "items": {"type": "string"}}},
            "required": ["at"],
        },
    },
    {
        "name": "program",
        "description": "Submit a COMPLETE program as a tree of Muscat commands, replacing everything. Only for a new program or a full rewrite — for changes to an existing program use add_steps / update_step / remove_steps.",
        "input_schema": {
            "type": "object",
            "properties": {
                "steps": {"type": "array", "items": STEP_SCHEMA},
            },
            "required": ["steps"],
        },
    },
]


def _plan_reach_schema(arms: list[str], inward: bool, base: bool, hold: str | None) -> dict:
    target: dict = {
        "arm": {"type": "string", "enum": arms} if arms else {"type": "string"},
        "pos_mm": {"type": "array", "items": {"type": "number"}, "description": "[x forward, y left, z height] mm"},
        "approach": {"type": "string", "enum": ["top", "front", *(["inward"] if inward else []), "any"]},
        "dir": {"type": "array", "items": {"type": "number"}, "description": "gripper direction [x, y, z]; overrides approach"},
        "approach_offset_mm": {"type": "number"},
        "elbow": {"type": "array", "items": {"type": "number"}, "description": "where the elbow points from the shoulder [x, y, z]: picks the arm posture"},
    }
    props: dict = {"targets": {"type": "array", "items": {"type": "object", "properties": target, "required": ["pos_mm"] if len(arms) == 1 else ["arm", "pos_mm"]}}}
    if base:
        props["move_base"] = {"type": "boolean", "description": "false when the operator says the AMR must stay where it is"}
    if hold:
        props["hold"] = {"type": "object", "additionalProperties": {"type": "array", "items": {"type": "number"}}, "description": hold}
    return {"type": "object", "properties": props, "required": ["targets"]}


# the tool's widest shape, for telling a written-out call from prose; what a robot is offered is plan_reach_tool(its model)
PLAN_REACH: ToolParam = {"name": "plan_reach", "description": "", "input_schema": _plan_reach_schema([], True, True, "x")}
_REACH_TOOLS: dict = {}  # (model, its joint ranges) -> the tool, so the prompt stays byte-identical between calls


SET_MOUNT_HEIGHT: ToolParam = {
    "name": "set_mount_height",
    "description": "How far the floor is below the surface the robot arm is bolted to, in mm (0: bolted to a table or the floor, the default). Moves below that surface are refused. "
                   "Call it only when the operator says in this conversation that the robot stands on a pedestal or at an edge with free space beside and below its base, with the height they give; it is remembered. "
                   "When a place or a move they want is refused for being below that surface, ask how the robot is mounted; never call this just to get a move accepted.",
    "strict": True,
    "input_schema": {"type": "object", "properties": {"height_mm": {"type": "number"}}, "required": ["height_mm"], "additionalProperties": False},
}


def plan_reach_tool(m: reach.Model) -> ToolParam:
    """plan_reach as this robot can do it. Which arms there are, what carries them (a lift, a torso), whether a base drives
    and the arm's own measures all come from the model (URDF, link map, controller ranges), so the same words fit a lone
    arm on a table and two arms on a lift on an AMR; what a robot lacks is left out."""
    key = (id(m), json.dumps([m.limits, m.user], sort_keys=True))
    if key in _REACH_TOOLS:
        return _REACH_TOOLS[key]
    f = m.facts()
    arms, carriers, base, head = f["arms"], f["carriers"], bool(f["base"]), f["head"]
    two, one = len(arms) > 1, next(iter(arms.values()))
    the = lambda names: " and ".join(f"the {n}" for n in names)  # noqa: E731
    cs = the(carriers)
    hold = "{" + ", ".join(f"{n}: [{', '.join(c['joints'])}]" for n, c in carriers.items()) + "}"
    lift = any(j.startswith("lift") for c in carriers.values() for j in c["joints"])
    near, far = math.ceil(one["reach_mm"][0] / 10) * 10, math.floor(one["reach_mm"][1] / 10) * 10
    band = 50 * math.ceil((near + 0.17 * (far - near)) / 50), 50 * math.floor((far - 0.28 * (far - near)) / 50)
    t = [
        f"Work out where {'the AMR, ' if base else ''}{cs + ' and ' if carriers else ''}{'the arms' if two else 'the arm'} must go to reach places the operator gives as distances and heights from the robot "
        "(\"앞 1.2m, 높이 80cm 테이블 위\", \"오른쪽 50cm, 바닥에서 1m\"); a place without numbers stays a named pin.",
        "pos_mm is in the robot frame where the robot stands at that point of the program: x forward, y left, z height from the floor." if base
        else "pos_mm is in the robot frame (its base, where the robot is mounted): x forward, y left, z up.",
        f"arm is one of {', '.join(arms)}." if two else "This robot has one arm: arm may be left out.",
        "approach: top (gripper pointing down, the default), front (level, pointing at the place), "
        + ("inward (level, pointing across at the other arm), " if two else "")
        + "any; or dir, any gripper direction [x, y, z] in the robot frame (e.g. [0, 0, 1] for a hand raised with the gripper up).",
    ]
    if two:
        t.append("Give both arms in one call when they work on the same spot together.")
    strokes = ("list several pos_mm for the same arm in ONE call — the strokes of a wave, the poses of a gesture, in order: each is planned "
               + (f"under that {'/'.join(carriers)} pose " if carriers else "on its own ")
               + "and arms lists one entry per target in the order given (target = its number), so plan a whole gesture in one call, not one call per pose.")
    t.append(f"With hold given, {strokes}" if carriers else strokes[0].upper() + strokes[1:])
    if two:
        t.append("The arms run in separate Tasks and not in step, so every pose of one arm is checked against every pose of the other in the call: a pair that would meet is reported and must be moved apart.")
    if carriers:
        t.append(f"hold {hold} holds {cs} there and moves only the arm{'s' if two else ''}{' (the AMR stays)' if base else ''}: "
                 f"use it for gestures and whenever {cs} {'are' if len(carriers) > 1 else 'is'} already where {'they' if len(carriers) > 1 else 'it'} should be.")
    t.append("Gestures and poses of the robot's own body (raising or waving a hand" + (f", moving {cs}" if carriers else "") + (", a handover" if two else "")
             + ") are not places to teach: plan the hand positions here, relative to the body, with approach_offset_mm 0 (nothing is gripped), and build them from the returned joints; never declare pins for them.")
    if two:
        t.append("When the two arms make a shape together (a heart or a circle made with both arms" + (" over the head" if head else "") + ", an arch), hold that shape rather than tracing it with the hands; "
                 "each gripper's dir carries on the curve of its arm: where the arms arch" + (" over the head" if head else "") + " and the hands meet, they point down and inward" + (" toward the head." if head else "."))
    t.append("A wave is one MoveJB going back and forth between two hand positions about 300 mm apart side to side (both planned in one plan_reach call), so it reads from across a room "
             "(a Point per stroke, pnt_type 0 and pnt_para 20 or less so each stroke reaches its end); "
             + "".join(f"the {n}'s own moves are its MoveJ joint values inside carriers.{n}.ranges; " for n in carriers)
             + "a Point's spd_vel_para (spd_mode 0, a ratio of the joint speed limit) is at most 0.95 — 1.0 fails the controller's speed check, and is capped.")
    t.append(f"Every result has body_mm ({'head, ' if head else ''}shoulder{'s' if two else ''} in the robot frame{f' at that {chr(47).join(carriers)} pose' if carriers else ''}): "
             "place gesture hands relative to them" + (" (above the head means higher than head)." if head else "."))
    if lift and head:
        t.append("Lift raises the head and shoulders with the hands, so it never helps a hand get above the head.")
    if near >= 100:  # the elbow cannot fold right back: there is a shell around the shoulder the hand cannot enter
        t.append(f"The arm is long (shoulder to elbow {one['upper_mm']} mm, elbow to TCP {one['fore_mm']} mm) and its elbow bends {one['elbow_deg']}° at most, so whatever the motion, "
                 f"the TCP is never nearer its own shoulder than about {near} mm nor farther than about {far} mm (the gripper tip adds gripper_mm beyond): a hand "
                 + ("at the chest, beside the head or " if head else "") + f"anywhere within {near} mm of its shoulder is out of reach for this robot, and the comfortable band is {band[0]}-{band[1]} mm from the shoulder. "
                 "Place every hand relative to body_mm with that in mind; an unreachable result says how far from the shoulder the target was.")
    else:
        t.append(f"The arm (shoulder to elbow {one['upper_mm']} mm, elbow to TCP {one['fore_mm']} mm) reaches about {far} mm from its shoulder, its first joint (the gripper tip adds gripper_mm beyond); "
                 "an unreachable result says how far from the shoulder the target was.")
    if lift:
        t.append("For gestures hold a low lift unless the operator wants the robot taller.")
    t.append("pos_mm is the arm's TCP (the controller's active tool); the gripper reaches gripper_mm (per arm, in every result) past it along its direction. Each planned arm also reports elbow_mm, where its elbow ends up.")
    t.append("The same hand pose can be held with very different arm postures; for gestures and shapes, where the elbows go is part of the look, so give each arm elbow, "
             "the direction its elbow should point from its shoulder" + (" (mirror it between the arms for a two-arm shape)" if two else "")
             + (": e.g. arms arched over the head with the elbows out to the sides, a little forward and down, so the audience sees the shape." if two and head else "."))
    if f["collision"]:
        t.append("Poses where the robot would hit itself (an arm against " + ("the other arm, " if two else "") + "its gripper or the rest of the body) are never returned"
                 + (", and the two arms are kept at least 20 mm apart (hands that meet are planned with that gap)." if two else "."))
    else:
        t.append("This robot's collision shapes are not loaded: poses and paths are not checked against its own body, so keep moves clear of it yourself.")
    t.append("When a target is unreachable the result has closest (the nearest the arm got: pos_mm, off_mm, dir_off_deg) and hits (what would collide there): move your target toward closest, or away from what hits, and plan again rather than giving up; "
             "never fall back to approach any to get past a hit or a direction the gesture needs.")
    if two:
        plus, minus = sorted(arms, key=lambda n: -arms[n]["shoulder_mm"][1])[:: len(arms) - 1]
        x, z = 50 * round(0.5 * far / 50), 50 * round((one["shoulder_mm"][2] - 0.55 * far) / 50)
        t.append("Hands that meet (a handover, both hands together" + (" over the head" if head else "") + ") point their grippers toward each other (inward, or a dir tilted as the gesture needs) "
                 "with each TCP gripper_mm plus a little back from the meeting point.")
        t.append(f"Handover (one arm passes an item to the other): one call with both arms, approach inward, the same x and z, y = +(width/2 + gripper_mm) for the {plus} arm and -(width/2 + gripper_mm) for the {minus}; "
                 f"the operator does not need to give this place: unless they do, use x {x}, z {z}, width 150{' and move_base false' if base else ''}. Build it as: "
                 + (f"{cs} go{'' if len(carriers) > 1 else 'es'} to this plan's pose, " if carriers else "") + "both arms MoveJ to their approach_joints, "
                 "the giver MoveL to its tcp, then the receiver MoveL to its tcp and grips; only after that (Sync) the giver releases and MoveL back to its approach_tcp, then the receiver backs off the same way.")
    t.append("Returns reachable, or the reason." + (" amr (only when it must move): rotate_deg, forward_m, then_rotate_deg = the AMR's Rotate, Linear (forward along x) and Rotate steps in that order (skip zeros)." if base else ""))
    for n, c in carriers.items():
        rest = c["size"] - len(c["joints"])
        t.append(f"carriers.{n}.joints = the {n}'s MoveJ joint target ({', '.join(c['joints'])}" + (f", then {rest} more it keeps at 0" if rest else "") + f"), {c['component']}.")
    t.append("Per arm: joints / tcp at the place and approach_joints / approach_tcp backed off approach_offset_mm (default 100) along the gripper; "
             + ("tcp and approach_tcp are 7 values (x, y, z, rx, ry, rz and the arm's redundancy joint angle): a MoveL Point's tar_values are all 7 as given. "
                "If a tcp has only 6 values the robot has not told which joint its 7th value is yet: reach that place with MoveJ to its joints instead of MoveL. " if one["joints"] >= 7
                else "tcp and approach_tcp are a MoveL Point's tar_values (x, y, z, rx, ry, rz) as given. ")
             + "An arm that comes back with joints but no tcp: its controller's cartesian frame could not be read off the robot yet, so reach that place with MoveJ to its joints instead of MoveL.")
    t.append("Build it as: " + ("AMR moves; " if base else "") + "".join(f"{n} MoveJ{' after the AMR stops' if base else ''}; " for n in carriers) + ("then " if base or carriers else "")
             + "the arm: MoveJ to approach_joints, MoveL to tcp (absolute, tar_frame 0), the gripper step, MoveL back to approach_tcp.")
    if carriers:
        t.append(f"Arm cartesian values (MoveL) hold only with that {'/'.join(carriers)} pose, so an arm that has any MoveL (reaching, picking, placing) waits (Sync) until {cs} {'are' if len(carriers) > 1 else 'is'} there before its first move; "
                 f"a gesture built only from joint moves (MoveJ / MoveJB, no MoveL) does not depend on {cs}, so there the arm starts together with {cs} (no Sync wait) and they move at once.")
    t.append(("For the next place after the AMR has moved, give positions from where the robot then stands. " if base else "") + "If it is unreachable, say why in one sentence and leave that part out.")
    tool: ToolParam = {"name": "plan_reach", "description": " ".join(t),
                       "input_schema": _plan_reach_schema(list(arms), two, base, f"{hold}: hold {cs} here, plan only the arm{'s' if two else ''}" if carriers else None)}
    _REACH_TOOLS[key] = tool
    return tool


FAST_MODEL = "claude-opus-5-5"  # the one model fast mode runs on without a beta header


_THINKS_ANYWAY: set[str] = set()  # models that refused thinking: disabled (it cannot be turned off there): asked without it


def _thinking_off(cfg: dict) -> dict:
    """The request's thinking setting: off on another endpoint (a local model would think aloud for minutes), unless the model refused that."""
    off = cfg["anthropic_base_url"] and cfg.get("thinking") != "on" and cfg["model"] not in _THINKS_ANYWAY
    return {"thinking": {"type": "disabled"}} if off else {}


def _refused_thinking_off(e: Exception, params: dict) -> bool:
    """A 400 for thinking: disabled (newer Claude models, behind a proxy or with the base URL set to Anthropic's): remembered per model."""
    if "thinking" not in params or "thinking" not in str(e):
        return False
    _trace(f"{params.get('model')} does not take thinking: disabled: asking without it")
    _THINKS_ANYWAY.add(params.get("model") or "")
    return True


@contextlib.contextmanager
def _stream(client, **params):
    """client.messages.stream(**params); when fast mode is out of capacity (429) this call runs at standard speed instead,
    and a model that does not take thinking: disabled is asked again without it."""
    while True:
        try:
            manager = client.messages.stream(**params)
            stream = manager.__enter__()
            break
        except anthropic.RateLimitError:
            if params.get("speed") != "fast":
                raise
            _trace("fast mode rate limit: this call at standard speed")
            del params["speed"]
        except anthropic.BadRequestError as e:
            if not _refused_thinking_off(e, params):
                raise
            del params["thinking"]
    try:
        yield stream
    finally:
        manager.__exit__(None, None, None)


EXPLAIN_PROMPT = "The program tool call was accepted (read its tool result: if it says something is not declared, tell the operator to add it). In one or two short sentences say only what CHANGED compared to before (or what was built, if new), in plain words without internal values, arg names or numbers like -1. Do not repeat earlier explanations. Answer in the operator's language (Korean if they wrote Korean). No tool calls."


DONE_CLAIM = re.compile(r"했습니다|했어요|추가(했|됐|되었)|반영(했|됐|되었)|만들었|구성했|설정했|넣었|바꿨|수정했|I (have )?(added|built|set|changed|updated)", re.IGNORECASE)
def _outline(tree: list, view: list | None = None, limit: int = 120) -> str:
    """Program shape for the model to check its edit against the request: command and summary, no internal args;
    with `view` (the same steps as the model addresses them) each line carries the step's `at` in brackets."""
    lines: list[str] = []

    def walk(nodes, labels, d):
        labels = [n for n in (labels or []) if isinstance(n, dict)]
        for i, n in enumerate(n for n in (nodes or []) if isinstance(n, dict)):
            if len(lines) >= limit:
                return
            lab = labels[i] if i < len(labels) and labels[i].get("command") == n.get("command") else {}
            lines.append("  " * d + "- " + (f"[{lab['at']}] " if lab.get("at") else "") + str(n.get("command")) + (f" ({n['summary']})" if n.get("summary") else ""))
            walk(n.get("children"), lab.get("children"), d + 1)

    walk(tree, view, 0)
    return "\n".join(lines)


def _written_tool_call(text: str) -> bool:
    """The reply is a tool call written out as text (`program({...})` or bare JSON steps) instead of a real call."""
    t = text.strip()
    if re.match(r"(" + "|".join(t_["name"] for t_ in [*TOOLS, PLAN_REACH]) + r")\s*\(", t):
        return True
    start = min((i for i in (t.find("{"), t.find("[")) if i >= 0), default=-1)
    if start < 0:
        return False
    try:
        data, _ = json.JSONDecoder().raw_decode(t[start:])  # models often leave stray brackets after the JSON
    except ValueError:
        return False
    items = data if isinstance(data, list) else [data]
    tools = {t["name"] for t in [*TOOLS, PLAN_REACH]}

    def fits_a_tool(x: dict) -> bool:  # the bare input of one of our tools, e.g. {"message": "..."}
        for t in [*TOOLS, PLAN_REACH]:
            schema = cast(dict, t["input_schema"])
            props, required = set(cast(dict, schema.get("properties") or {})), set(cast(list, schema.get("required") or []))
            if required and required <= set(x) <= props:
                return True
        return False

    return any(
        isinstance(x, dict) and ("command" in x or "steps" in x or x.get("tool") in tools or x.get("name") in tools or fits_a_tool(x))
        for x in items
    )
ASK_Q = re.compile(r"\?|주세요|주시겠|알려 ?주|말씀해|please (tell|let me know)", re.IGNORECASE)




EDIT_TOOLS = ("update_step", "add_steps", "remove_steps")


def _apply_edit(name: str, inp: dict, view: list) -> list:
    if name == "update_step":
        return program.edit_step(view, inp.get("at"), inp.get("args"))
    if name == "add_steps":
        return program.insert_steps(view, inp.get("steps"), inp.get("after"), inp.get("into"))
    return program.remove_steps(view, inp.get("at"))


SNAPSHOT_MARK = "[Current program on the Program page"


def _plain(content):
    """Message content as JSON-safe dicts the API accepts back (SDK objects carry null extras like `caller`)."""
    if isinstance(content, str):
        return content
    out = []
    for b in content:
        if hasattr(b, "model_dump"):
            out.append(b.model_dump(exclude_none=True))
        elif isinstance(b, dict):
            out.append({k: v for k, v in b.items() if v is not None})
        else:
            out.append(vars(b))
    return out


def _is_turn_start(m: dict) -> bool:
    """A real operator message: plain text, not a tool result and not one of our "(…)" nudges."""
    return m.get("role") == "user" and isinstance(m.get("content"), str) and not m["content"].startswith("(")


def _text_of(content) -> str:
    if isinstance(content, str):
        return content
    return "".join(b.get("text", "") for b in content if isinstance(b, dict) and b.get("type") == "text")


def compact_messages(messages: list[dict], keep_turns: int, slack: int = 0) -> list[dict]:
    """Keep the last `keep_turns` turns verbatim; earlier turns become one user line + one assistant line.
    Only once more than keep_turns + slack turns are verbatim: each compaction rewrites the history (a cache miss
    on all of it, and the thinking after the cut is dropped), so it runs every `slack` turns rather than every turn."""
    starts = [i for i, m in enumerate(messages) if _is_turn_start(m)]
    shrunk = [i for i in starts if i + 1 < len(messages) and messages[i + 1]["role"] == "assistant" and isinstance(messages[i + 1]["content"], str)]
    verbatim = [i for i in starts if i not in shrunk]
    if len(verbatim) <= keep_turns + slack:
        return messages
    cut = verbatim[-keep_turns]
    out: list[dict] = []
    for n, start in enumerate(starts):
        if start >= cut:
            break
        end = starts[n + 1] if n + 1 < len(starts) else cut
        turn = messages[start:end]
        user = turn[0]["content"].split(f"\n\n{SNAPSHOT_MARK}")[0].split("\n\n[The Program page is empty")[0]
        reply = next((t for t in (_text_of(m["content"]).strip() for m in reversed(turn) if m["role"] == "assistant") if t), "")
        out.append({"role": "user", "content": user})
        out.append({"role": "assistant", "content": reply or "(no reply)"})
    # rewriting earlier turns invalidates every later thinking block (the API rejects them), so drop those too
    return out + _strip_thinking(messages[cut:])


WRITING = {"program": "write", "add_steps": "write", "update_step": "write", "remove_steps": "write", "plan_reach": "aim",
           "describe_command": "lookup", "get_current_pose": "pose", "list_programs": "lookup"}  # status while the model writes that call
USAGE = ("input_tokens", "cache_creation_input_tokens", "cache_read_input_tokens", "output_tokens", "calls")
MOTION = ("MoveJ", "MoveJB", "MoveL", "MoveLB", "MoveXB", "Point", "Sync", "Wait", "PosHome", "Repeat")  # described up front: saves a round trip


class Cancelled(Exception):
    """The operator stopped the turn."""


def _strip_thinking(messages: list[dict]) -> list[dict]:
    kept = [_without_thinking(m) for m in messages]
    return [m for m in kept if m["content"]]  # a thinking-only reply is left empty: drop it


def _without_thinking(m: dict) -> dict:
    if isinstance(m["content"], str):
        return m
    return {**m, "content": [b for b in cast(list, _plain(m["content"])) if b.get("type") not in ("thinking", "redacted_thinking")]}  # SDK blocks mid-turn


def context_switch(prev: str | None, new: str) -> str | None:
    """Why a conversation must start over: "program" when the loaded program changed, "task" when the tab moved to
    another task. The toolbar panel (no task) and a task tab share one conversation, so a missing task never resets."""
    if not prev:
        return None
    p_prog, _, p_task = prev.partition("|")
    n_prog, _, n_task = new.partition("|")
    if p_prog != n_prog:
        return "program"
    if p_task and n_task and p_task != n_task:
        return "task"
    return None


def merge_context_key(prev: str | None, new: str) -> str:
    """Keep the task part when the panel (no task) is used after a tab."""
    n_prog, _, n_task = new.partition("|")
    _, _, p_task = (prev or "").partition("|")
    return f"{n_prog}|{n_task or p_task}"


class Chat:
    def __init__(self, pose_reader: Callable[..., dict]):
        self.messages: list[MessageParam] = []
        self.transcript: list[dict] = []
        self.lang = "ko"  # the panel's language, for texts.t
        self.draft: dict | None = None
        self.catalog: program.Catalog | None = None
        self.expression_rules = ""
        self.robot: dict | None = None
        self.scope: dict | None = None  # {taskId, robotModel} when the panel is a Program-page tab for one component
        self.context_key: str | None = None  # "<program id>|<task id>" the conversation belongs to
        self.programs: dict[str, str] = {}
        self.program_names: list[str] = []  # saved programs on the robot, so the model recognises a name the operator uses
        self.asked_to_move = False  # this turn ended asking the operator to move the robot (UI shows the pose button)
        self.programs_loader: Callable[[], dict[str, str]] | None = None
        self.tool_reader: Callable[[str], dict | None] | None = None  # an arm component's active tool (read_tool); None = the flange is the TCP
        self.redundancy: dict[str, int] = {}  # arm -> the joint the controller reports as a cartesian pose's 7th value (redundancy_index)
        # the robot's kinematic model (URDF + link map + controller ranges, see main.kinematics); None or no arms: plan_reach is off
        self.model_loader: Callable[[dict], reach.Model | None] | None = None
        self.amr_sites: dict[str, amr.Site] = {}  # the robot's AMR components: their maps, goals and pose (amr.sites)
        self.last_turn_start = 0
        self.failed_turn: list[dict] = []
        self.current_tree: list | None = None
        self.sdk_roots: dict | None = None
        self.dryruns: list[dict] = []
        self.usage: dict[str, int] = dict.fromkeys(USAGE, 0)
        self.on_status: Callable[[dict], None] = lambda _s: None  # what the turn is doing now, for the panel: {step, n?, of?}
        self.cancel = threading.Event()  # set by the operator's stop button: the turn ends at the next check
        self._sent_tree: str = ""
        self._system_hash = ""  # system prompt the history's thinking blocks were made under
        self._pose_reader = pose_reader
        self.defaults_reader: Callable[[list[str]], dict] | None = None  # asks the host for factoryDataFn defaults

    def warmup(self, cfg: dict) -> None:
        if not cfg["anthropic_base_url"]:
            return
        client = anthropic.Anthropic(api_key=cfg["anthropic_api_key"] or "local", base_url=cfg["anthropic_base_url"])
        params: dict = dict(model=cfg["model"], max_tokens=1, system=self.system_prompt(), tools=self.tools(),
                            messages=[{"role": "user", "content": "ping"}], **_thinking_off(cfg))
        try:
            client.messages.create(**params)
        except anthropic.BadRequestError as e:
            if not _refused_thinking_off(e, params):  # found out here, the first request does not pay for it
                raise

    def last_turn(self) -> list[dict]:
        return [{"role": m["role"], "content": _plain(m["content"])} for m in self.messages[self.last_turn_start:]]

    # --- conversation state lives in the browser; the backend only borrows it for one turn ---

    def load_state(self, state: dict | None) -> None:
        state = state if isinstance(state, dict) else {}
        msgs = state.get("messages")
        kept = [m for m in msgs if isinstance(m, dict) and m.get("role") in ("user", "assistant")] if isinstance(msgs, list) else []
        self.messages = cast("list[MessageParam]", kept)
        tr = state.get("transcript")
        self.transcript = [t for t in tr if isinstance(t, dict)] if isinstance(tr, list) else []
        draft = state.get("draft")
        self.draft = draft if isinstance(draft, dict) and isinstance(draft.get("steps"), list) else None
        key = state.get("context_key")
        self.context_key = key if isinstance(key, str) else None
        sent = state.get("sent_tree")
        self._sent_tree = sent if isinstance(sent, str) else ""
        system_hash = state.get("system_hash")
        self._system_hash = system_hash if isinstance(system_hash, str) else ""

    def export_state(self, keep_turns: int = 6, slack: int = 4) -> dict:
        """JSON-safe state for the browser. Older turns are cut down to their text so the state (and the model
        context built from it) stays small however long the chat runs; the full text stays in `transcript`."""
        messages = compact_messages([{"role": m["role"], "content": _plain(m["content"])} for m in self.messages], keep_turns, slack)
        sent = self._sent_tree if any(isinstance(m["content"], str) and SNAPSHOT_MARK in m["content"] for m in messages) else ""
        return {
            "messages": messages,
            "transcript": self.transcript,
            "draft": self.draft,
            "context_key": self.context_key,
            "sent_tree": sent,
            "system_hash": self._system_hash,
        }

    def _model(self) -> reach.Model | None:
        """The robot's kinematic model when it has arms to plan, else None."""
        if not self.model_loader or not self.robot:
            return None
        try:
            m = self.model_loader(self.robot)
        except Exception as e:  # noqa: BLE001
            _trace(f"no kinematic model for {self.robot.get('robot_model')} ({describe_error(e)}): reach planning is off")
            return None
        return m if m is not None and m.arms else None

    def _tools(self, m: reach.Model, arms: list | None = None) -> tuple[dict | None, set]:
        """({arm: its active tool}, the arms whose tool could not be read), for arms (all of them when None). An arm whose
        tool cannot be read is planned and checked without its tool box rather than failing the turn."""
        if not self.tool_reader:
            return None, set()
        out, failed = {}, set()
        for a, arm in m.arms.items():
            if arms is not None and a not in arms:
                continue
            try:
                out[a] = self.tool_reader(arm.component)
            except Exception as e:  # noqa: BLE001
                _trace(f"tool of the {a} arm not read ({describe_error(e)}): planned without its tool box")
                out[a] = None
                failed.add(a)
        return out, failed

    def _observe(self, m: reach.Model, tools: dict | None, failed: set, poses: dict | None = None, arms: list | None = None) -> dict:
        """What only the controller knows about each arm, read off its current pose: which joint it reports as a cartesian
        pose's 7th value ({arm: joint index}; unread arms are left out, their tcp stays 6 values) and the frame its
        cartesian poses are given in (Model.observe: unread, the arm is planned in joints only)."""
        for a, arm in m.arms.items():
            if arms is not None and a not in arms:
                continue
            seven = len(arm.joints) >= 7 and a not in self.redundancy
            if not seven and a in m.frames and a not in (poses or {}):
                continue
            try:
                pose = (poses or {}).get(a) or self._pose_reader(arm.component)
            except Exception as e:  # noqa: BLE001
                _trace(f"pose of the {a} arm not read ({describe_error(e)}): its cartesian frame / 7th value stay unknown")
                continue
            if seven and (idx := redundancy_index(pose)) is not None:
                self.redundancy[a] = idx
            if a not in failed:  # the frame is read through the active tool: without it the reading says nothing
                m.observe(a, pose.get("joint_deg"), pose.get("cartesian"), (tools or {}).get(a))
        return dict(self.redundancy)

    def _start_pose(self, m: reach.Model) -> tuple[dict, dict]:
        """({arm or carrier name: joint values now}, the arms' full readings): where the program starts and where PosHome brings it back."""
        out, poses = {}, {}
        for name in [*m.arms, *m.carriers]:
            try:
                pose = self._pose_reader(m.arms[name].component if name in m.arms else m.carriers[name]["component"])
                out[name] = pose["joint_deg"]
                if name in m.arms:
                    poses[name] = pose
            except Exception as e:  # noqa: BLE001
                _trace(f"pose of the {name} not read ({describe_error(e)}): taken to be at rest for the path check")
        return out, poses

    def tools(self) -> list[ToolParam]:
        m = self._model()
        return [*TOOLS, plan_reach_tool(m), *([SET_MOUNT_HEIGHT] if m.mounted else [])] if m else TOOLS

    def system_prompt(self) -> str:
        parts = [SYSTEM_BASE]
        if self.robot:
            comps = self.robot.get("components") or {}
            # what the planner reads (which URDF, TCP joints) is not for the model
            shown = {**{k: v for k, v in self.robot.items() if k != "urdf"},
                     "components": {n: {k: v for k, v in c.items() if k != "tcp_joints"} if isinstance(c, dict) else c for n, c in comps.items()}}
            parts.append("Robot info: " + json.dumps(shown, ensure_ascii=False))
            if len(comps) > 1:
                names = ", ".join(f"{n} = {c.get('alias') or n} ({c.get('be_service') or '?'})" for n, c in comps.items() if isinstance(c, dict))
                # the Sync example speaks of this robot's own components (the ones with joints first)
                called = [c.get("alias") or n for n, c in sorted(comps.items(), key=lambda x: not (isinstance(x[1], dict) and x[1].get("axes"))) if isinstance(c, dict)]
                a, b, c3 = (called[1], called[0], called[2]) if len(called) > 2 else (called[0], called[1], None)
                example = (f'Example "{a} moves, then {b} moves' + (f', and {c3} moves together with {b}' if c3 else '') + f'": {a} [MoveJ…, Sync "{a} 완료"], {b} [Sync "{a} 완료", MoveJ…]'
                           + (f', {c3} [Sync "{a} 완료", MoveJ…]' if c3 else '') + ". ")
                parts.append(
                    f"This robot has several components, each running its own main task at the same time: {names}. "
                    'The program is one Task per component: [{"command":"Task","component":"<id>","children":[...steps...]}, ...]; '
                    '`at` numbers include the Task ("2.3" = third step of the second Task). Put each step in the Task of the component that does it, '
                    "matching the operator's names (in whatever language they say them) to the aliases; inside a Task, robot_model is that component. "
                    "Components wait for each other only at Sync: put a Sync with the SAME flag in every Task that must meet there, at the meeting point. "
                    "Name each flag after its meeting point in the operator's language, a new name per meeting point. "
                    + example +
                    "The program tool may send only the Tasks it changes; the others stay as they are."
                )
                scoped = (self.scope or {}).get("robotModel")
                if scoped in comps:
                    parts.append(f"This panel is open in the {comps[scoped].get('alias') or scoped} column of the Program page: when the operator does not name a component, use {scoped}.")
            axes = [f"{n}: {c.get('axes')} axes {c.get('joints')}" for n, c in comps.items() if isinstance(c, dict) and c.get("axes")]
            if axes:
                parts.append("Joint counts (a joint Point needs exactly this many tar_values, in this joint order): " + "; ".join(axes))
            if any(isinstance(c, dict) and c.get("be_service") == "amr" for c in comps.values()):
                parts.append("AMR components have no joints: never use MoveJ/MoveL for them, use the AMR commands from the catalog.")
            parts += [site.describe() for site in self.amr_sites.values()]
        names = self.program_names or sorted(self.programs)
        if names:
            parts.append("Saved programs on this robot (a name the operator uses that is in this list means that saved program — run it with SubTask, never rebuild it): " + ", ".join(names))
        if self.expression_rules:
            parts.append(self.expression_rules)
        if self.catalog and self.catalog.items:
            parts.append("Command catalog (name [source] default args, rules):\n" + self.catalog.summary())
            # not the ones whose defaults come from the live robot (Point): filled mid-conversation, they would change this prompt
            known = [n for n in MOTION if n in self.catalog.items and not self.catalog.rules(n).get("hasFactoryDataFn")]
            if known:
                described = [self.catalog.describe(n) for n in known]
                parts.append("describe_command output for the commands most programs use (no need to describe these again):\n" + json.dumps(described, ensure_ascii=False))
        return "\n\n".join(parts)

    def _fill_defaults(self, commands: list[str]) -> None:
        """Some defaults read the live robot (current pose, attached gripper): ask for them only when those commands are used."""
        if self.catalog and self.defaults_reader and (need := self.catalog.lazy(commands)):
            got = self.defaults_reader(need)
            _trace(f"defaults from host: {sorted(got)}" + (f", missing {sorted(set(need) - set(got))}" if set(need) - set(got) else ""))
            self.catalog = self.catalog.with_defaults(need, got)

    def send(self, cfg: dict, text: str, on_delta: Callable[[str], None], on_draft: Callable[[dict], None], spoken: list[str] | None = None) -> str:
        """spoken: the text was dictated; these are the recogniser's other readings of it (shown to the model, not the operator)."""
        self.transcript.append({"role": "user", "text": text, "at": int(time.time() * 1000)})
        try:
            reply = self._send(cfg, text, on_delta, on_draft, spoken)
        except Exception as e:
            # the model history is rolled back in _send; the operator still sees what they sent and why it failed
            self.transcript.append({"role": "assistant", "text": describe_error(e, self.lang), "error": not isinstance(e, Cancelled), "at": int(time.time() * 1000)})
            raise
        reply = plain_text(reply)
        entry = {"role": "assistant", "text": reply, "at": int(time.time() * 1000)}
        if self.asked_to_move:
            entry["ask_pose"] = True  # the UI shows the 현재 자세로 button under this message
        self.transcript.append(entry)
        return reply

    def _prompt_hash(self, system: str) -> str:
        return hashlib.sha256((system + json.dumps(self.tools(), sort_keys=True, ensure_ascii=False)).encode()).hexdigest()

    def _count(self, response) -> None:
        u = getattr(response, "usage", None)
        for k in USAGE:
            self.usage[k] += 1 if k == "calls" else getattr(u, k, None) or 0

    def _explain(self, client, cfg: dict, extra: dict, cache: dict, on_delta: Callable[[str], None]) -> str:
        # same system and tools as the turn's other calls, the ask as a message: everything before it reads from the cache
        self.messages.append({"role": "user", "content": f"({EXPLAIN_PROMPT})"})
        self.on_status({"step": "explain"})
        text = ""
        with _stream(
            client,
            model=cfg["model"],
            max_tokens=2000,
            system=[cast(TextBlockParam, {"type": "text", "text": self.system_prompt(), **cache})],
            tools=self.tools(),
            messages=self.messages,
            **extra,
            **cache,
        ) as stream:
            for event in stream:
                if event.type == "text":
                    text += event.text
                    on_delta(event.text)
            response = stream.get_final_message()
        self._count(response)
        _trace(f"explain · {_usage(response)}")
        content = list(response.content)
        if any(b.type == "tool_use" for b in content):  # asked for none: a call would wait for a result that never comes
            content = [b for b in content if b.type == "text"]  # and an edited reply cannot keep its thinking
        if content:
            self.messages.append({"role": "assistant", "content": content})
        return text.strip()

    def _send(self, cfg: dict, text: str, on_delta: Callable[[str], None], on_draft: Callable[[dict], None], spoken: list[str] | None = None) -> str:
        client = anthropic.Anthropic(
            api_key=cfg["anthropic_api_key"] or "local",
            base_url=cfg["anthropic_base_url"] or None,
        )
        system_hash = self._prompt_hash(self.system_prompt())
        if self._system_hash != system_hash:
            # a newly saved program changed the system prompt, a new build changed the tools, or a state saved before the
            # hash was kept: thinking blocks are bound to the system and tools they were made under, so drop them
            self.messages = cast("list[MessageParam]", _strip_thinking(cast(list, self.messages)))
        self._system_hash = system_hash
        start = len(self.messages)
        self.last_turn_start = start
        self.dryruns = []
        self.usage = dict.fromkeys(USAGE, 0)  # this turn's tokens, summed over its calls
        self.asked_to_move = False
        content = text
        if spoken is not None:
            others = [s for s in dict.fromkeys(spoken) if s and s != text]
            content += ("\n\n[Said aloud and transcribed by speech recognition: read robot terms, component names and numbers by their sound "
                        "(a mis-heard syllable is likelier than an odd request)" + (f"; the recogniser's other readings were: {json.dumps(others, ensure_ascii=False)}" if others else "") + "]")
        if not self.current_tree:
            content = f"{content}\n\n[The Program page is empty right now: build from scratch with the `program` tool. There are no existing steps or `at` numbers.]"
        if self.current_tree:
            if not self.programs and self.programs_loader and '"SubTask"' in json.dumps(self.current_tree):
                self.programs = self.programs_loader()
            snapshot = json.dumps(program.model_view(self.current_tree, self.programs or {}), ensure_ascii=False, separators=(",", ":"))
            if snapshot != self._sent_tree:
                content = (
                    f"{content}\n\n{SNAPSHOT_MARK} — build on it and keep the operator's own steps "
                    f"(pin declarations, variables…) unless they ask to change them]\n{snapshot}"
                )
                self._sent_tree = snapshot
        self.messages.append({"role": "user", "content": content})
        extra: dict = {}
        if cfg.get("speed") == "fast" and cfg["model"] == FAST_MODEL and not cfg["anthropic_base_url"]:
            extra["speed"] = "fast"
        cache: dict = {}
        if not cfg["anthropic_base_url"]:
            # Anthropic API: tools + system are identical on every call (explicit mark survives history trimming);
            # the conversation grows append-only within a turn (automatic mark on its tail)
            cache = {"cache_control": {"type": "ephemeral"}}
        base: list = self.current_tree if self.current_tree is not None else (self.draft or {}).get("steps") or []
        turn_view: list | None = None  # numbering the model saw this turn; kept across its edits so `at` labels don't shift

        def view_now() -> list:
            nonlocal turn_view
            if turn_view is None:
                if not self.programs and self.programs_loader and '"SubTask"' in json.dumps(base):
                    self.programs = self.programs_loader()
                turn_view = program.model_view(base, self.programs or {})
            return turn_view
        full_text = ""
        last_text = ""  # best reply so far; never replace it with the fallback
        drafted_any = acted = False
        invalid = 0
        stalls = 0
        claimed = 0
        try:
            fixing = False  # the last program went back with problems: the model is now reworking it
            missed = 0  # plan_reach targets the last reply could not reach: the model is now aiming again
            for call in range(1, 17):
                if self.cancel.is_set():
                    raise Cancelled()
                self.on_status({"step": "fix"} if fixing else {"step": "retry", "n": missed} if missed else
                               {"step": "think"} if call == 1 else {"step": "next", "n": call})
                system = self.system_prompt()
                if (h := self._prompt_hash(system)) != self._system_hash:
                    # the prompt changed mid-turn (defaults read from the robot…): thinking made under the old one is rejected
                    self.messages = cast("list[MessageParam]", _strip_thinking(cast(list, self.messages)))
                    self._system_hash = h
                with _stream(
                    client,
                    model=cfg["model"],
                    max_tokens=16000,
                    system=[cast(TextBlockParam, {"type": "text", "text": system, **cache})],
                    tools=self.tools(),
                    messages=self.messages,
                    **extra,
                    **_thinking_off(cfg),  # read per call: a model that refused it is not asked that way again
                    **cache,
                ) as stream:
                    for event in stream:
                        if self.cancel.is_set():
                            break  # leaving the block closes the connection
                        if event.type == "text":
                            # not streamed to the panel: text before a tool call is the model thinking out loud (often in
                            # English); the reply the operator sees comes with the turn's end, from the transcript
                            full_text += event.text
                        elif event.type == "content_block_start" and event.content_block.type == "text":
                            self.on_status({"step": "answer"})
                        elif event.type == "content_block_start" and event.content_block.type == "tool_use":
                            self.on_status({"step": WRITING.get(event.content_block.name, "think")})
                    if self.cancel.is_set():
                        raise Cancelled()
                    response = stream.get_final_message()
                self._count(response)

                self.messages.append({"role": "assistant", "content": response.content})
                tool_uses = [b for b in response.content if b.type == "tool_use"]
                _trace(f"call {call}: {response.stop_reason} {[b.name for b in tool_uses]} · {_usage(response)}")

                if response.stop_reason == "refusal":
                    del self.messages[start:]
                    return full_text or texts.t(self.lang, "refused")
                if response.stop_reason == "max_tokens":
                    raise RuntimeError(texts.t(self.lang, "too_long"))
                if not tool_uses:
                    this_text = "".join(b.text for b in response.content if b.type == "text").strip()
                    said = bool(this_text)
                    if drafted_any and not said:
                        # edits are done and it went quiet: one short summary of what changed
                        return self._explain(client, cfg, extra, cache, on_delta) or texts.t(self.lang, "applied_reply")
                    if said and _written_tool_call(full_text) and stalls < 3:
                        stalls += 1  # the model wrote the tool call as text instead of calling it
                        self.messages.append({"role": "user", "content": "(That was plain text, not a tool call. Call the tool for real.)"})
                        full_text = ""
                        continue
                    if said:
                        last_text = this_text
                    if said and not drafted_any and claimed < 1 and DONE_CLAIM.search(full_text) and not ASK_Q.search(full_text):
                        claimed += 1  # it says it did something, but no program change happened this turn
                        self.messages.append({"role": "user", "content": "(Nothing was changed: you did not call add_steps / update_step / program. Do it now, or tell the operator what is missing. Never say something was done when it was not.)"})
                        full_text = ""
                        continue
                    if not said and stalls < 3:
                        stalls += 1
                        self.messages.append({"role": "user", "content": "(You stopped without acting. Do it now: `add_steps` with only the new steps, `update_step` for a value change, `remove_steps` to delete, or `program` for a brand-new program — or write your question to the operator. Do not only think.)"})
                        continue
                    # the final message is the answer; text written before tool calls was the model thinking out loud
                    return last_text or texts.t(self.lang, "unfinished")

                results = []
                drafted = False
                pose_question = ""
                edit_blocks = [b for b in tool_uses if b.name in EDIT_TOOLS]
                batch_steps, batch_error = None, None
                if len(edit_blocks) > 1:  # several edits in one reply: apply them all, validate once
                    try:
                        view = view_now()
                        for b in edit_blocks:
                            view = _apply_edit(b.name, b.input if isinstance(b.input, dict) else {}, view)
                        batch_steps = view
                    except program.ProgramValidationError as e:
                        batch_error = str(e)
                plans = [b for b in tool_uses if b.name == "plan_reach"]
                missed = 0
                for block in tool_uses:
                    if self.cancel.is_set():
                        raise Cancelled()
                    acted = True
                    if block.name == "plan_reach":
                        self.on_status({"step": "plan", "n": plans.index(block) + 1, "of": len(plans)})
                    elif block.name in (*EDIT_TOOLS, "program"):
                        self.on_status({"step": "check"})
                    elif block.name == "get_current_pose":
                        self.on_status({"step": "pose"})
                    if block.name == "describe_command":
                        raw = block.input if isinstance(block.input, dict) else {}
                        wanted = raw.get("commands")
                        names: list = wanted if isinstance(wanted, list) else [raw.get("command")]
                        described, unknown = [], []
                        asked = [n for n in ((n.get("command") or n.get("name")) if isinstance(n, dict) else n for n in names) if isinstance(n, str)]
                        if self.catalog:
                            self._fill_defaults(asked + [self.catalog.rules(n).get("childrenCommand") or n for n in asked])
                        for name in names:
                            if isinstance(name, dict):
                                name = name.get("command") or name.get("name")
                            child = self.catalog.rules(name).get("childrenCommand") if self.catalog and isinstance(name, str) else None
                            for n in (name, child):
                                try:
                                    if not self.catalog or not isinstance(n, str):
                                        raise KeyError(n)
                                    if n not in [d["command"] for d in described]:
                                        described.append(self.catalog.describe(n))
                                except KeyError:
                                    unknown.append(str(n))
                        content = json.dumps(described, ensure_ascii=False) + (f"\nunknown commands: {unknown}" if unknown else "")
                        results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": not described, "content": content})
                        continue
                    if block.name == "list_programs":
                        try:
                            if self.programs_loader:
                                self.programs = self.programs_loader()
                            results.append({"type": "tool_result", "tool_use_id": block.id, "content": json.dumps(sorted(self.programs), ensure_ascii=False)})
                        except Exception as e:  # noqa: BLE001
                            results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True, "content": str(e)})
                        continue
                    if block.name == "ask_to_move_robot":
                        raw = block.input if isinstance(block.input, dict) else {}
                        pose_question = str(raw.get("message") or "").strip() or texts.t(self.lang, "move_robot")
                        results.append({"type": "tool_result", "tool_use_id": block.id, "content": "shown to the operator with the 현재 자세로 button; wait for their reply"})
                        continue
                    if block.name == "plan_reach":
                        raw = block.input if isinstance(block.input, dict) else {}
                        try:
                            m = self._model()
                            if m is None:
                                raise ValueError("this robot has no arm to plan a reach for")
                            aimed = [m.arm(t.get("arm")) for t in raw.get("targets") or [] if isinstance(t, dict)]  # only the arms this plan moves are read
                            tools, failed = self._tools(m, aimed)
                            got = reach.plan(m, raw.get("targets") or [], raw.get("move_base") is not False, raw.get("hold"), tools, self._observe(m, tools, failed, arms=aimed))
                            _trace(f"plan_reach {json.dumps(raw.get('targets'), ensure_ascii=False)} -> {'reachable' if got['reachable'] else got['reason']}")
                            missed += not got["reachable"]
                            results.append({"type": "tool_result", "tool_use_id": block.id, "content": json.dumps(got, ensure_ascii=False)})
                        except Exception as e:  # noqa: BLE001
                            results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True, "content": str(e)})
                        continue
                    if block.name == "set_mount_height":
                        try:
                            m = self._model()
                            if m is None or not m.mounted:
                                raise ValueError("this robot is not a lone mounted arm")
                            models.set_drop(m, (block.input if isinstance(block.input, dict) else {}).get("height_mm"))
                            results.append({"type": "tool_result", "tool_use_id": block.id, "content": f"the arm may now go down to {m.drop * 1000:.0f} mm below its mounting surface"})
                        except Exception as e:  # noqa: BLE001
                            results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True, "content": str(e)})
                        continue
                    if block.name == "get_current_pose":
                        try:
                            component = (block.input if isinstance(block.input, dict) else {}).get("component")
                            comps = (self.robot or {}).get("components") or {}
                            if len(comps) > 1 and component not in comps:
                                raise ValueError(f"this robot has several components: pass `component`, one of {sorted(comps)}")
                            site = self.amr_sites.get(component) if component else (next(iter(self.amr_sites.values())) if len(comps) <= 1 and self.amr_sites else None)
                            if site:
                                content = json.dumps(site.pose() or {"error": "the AMR did not say where it is"}, ensure_ascii=False)
                            else:
                                content = json.dumps(self._pose_reader(component) if component else self._pose_reader())
                            results.append({"type": "tool_result", "tool_use_id": block.id, "content": content})
                        except Exception as e:  # noqa: BLE001
                            results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True, "content": str(e)})
                        continue

                    inp = block.input if isinstance(block.input, dict) else {}
                    try:
                        if block.name in EDIT_TOOLS and len(edit_blocks) > 1:
                            if batch_error:
                                raise program.ProgramValidationError(batch_error)
                            if block is not edit_blocks[-1]:
                                results.append({"type": "tool_result", "tool_use_id": block.id, "content": "applied together with your last edit call in this reply"})
                                continue
                            inp = {"steps": batch_steps}
                        elif block.name in EDIT_TOOLS:
                            inp = {"steps": _apply_edit(block.name, inp, view_now())}
                        if not self.programs and self.programs_loader and "SubTask" in json.dumps(inp.get("steps")):
                            self.programs = self.programs_loader()
                        program.merge_current(inp.get("steps"), view_now())
                        program.keep_subtasks(inp.get("steps"), self.current_tree or [], self.programs or {})
                        self._fill_defaults(program.commands_in(inp.get("steps")))
                        if len(program.axes_map(self.robot)) > 1:
                            inp = {**inp, "steps": program.keep_tasks(inp.get("steps"), view_now())}
                        tree = program.to_robot_tree(inp.get("steps"), self.catalog, self.robot, self.programs)
                        program.cap_speeds(tree)
                        problems = [
                            f"{c}: {p}" if c else p
                            for c, t in program.task_trees(tree)
                            for p in dryrun.run(t, self.sdk_roots, assume_declared=program.undeclared_refs(t), catalog=self.catalog)
                        ]
                        problems = [p for p in problems if not p.startswith("warning:")]  # unresolvable functions are not the model's fault
                        for c, t in program.task_trees(tree):
                            site = self.amr_sites.get(c or "") or (next(iter(self.amr_sites.values())) if c is None and len(self.amr_sites) == 1 else None)
                            problems += [f"{c}: {p}" if c else p for p in amr.check(t, site)] if site else []
                        m = self._model()
                        if m:
                            tools, failed = self._tools(m)
                            start, poses = self._start_pose(m)
                            problems += reach.path_problems(m, tree, tools, start, self._observe(m, tools, failed, poses))
                        self.dryruns.append({"ok": not problems, "problems": problems})
                        if problems:
                            raise program.ProgramValidationError(
                                "dry run (the program evaluated like the robot would, without moving) failed — fix these and resend: " + "; ".join(problems[:8])
                            )
                        if self.draft and self.draft["steps"] == tree:
                            raise program.ProgramValidationError(
                                "program is identical to the current one; the operator asked for something new — apply the change, or ask them what you need instead of calling the tool"
                            )
                        self.draft = {"name": "ai-program", "steps": tree}
                        base = tree
                        # the labels the model used stay valid; the steps it just added get labels too, shown in the result below
                        turn_view = program.label_new(json.loads(json.dumps(inp["steps"]))) if block.name in EDIT_TOOLS else None
                        on_draft(self.draft)
                        drafted = drafted_any = True
                        self._sent_tree = json.dumps(tree, ensure_ascii=False, separators=(",", ":"))
                        missing = [r for _, t in program.task_trees(tree) for r in program.undeclared_refs(t)]
                        note = (
                            f"ok — but {', '.join(missing)} are not declared in the program yet; tell the operator they must add them (e.g. as pin points) above these steps before running"
                            if missing
                            else "ok"
                        )
                        # the real result, so the model checks it against the request instead of assuming its plan happened
                        note += "\n[For your own check only — never show this list to the operator] The program is now (address steps by the `at` in brackets):\n" + _outline(tree, view_now())
                        results.append({"type": "tool_result", "tool_use_id": block.id, "content": note})
                    except program.ProgramValidationError as e:
                        if block.name not in EDIT_TOOLS or len(edit_blocks) < 2 or block is edit_blocks[-1]:
                            invalid += 1  # a batch of edits that fails is one failure, not one per call in it
                        msg = f"invalid program: {e}"
                        if str(e).startswith("no step at"):
                            msg += "\nThe program now (address steps by the `at` in brackets):\n" + _outline(view_now(), view_now())
                        results.append({"type": "tool_result", "tool_use_id": block.id, "is_error": True, "content": msg})
                _trace(f"call {call} results: " + ", ".join(
                    f"{b.name} " + (f"error: {str(r.get('content'))[:120]}" if r.get("is_error") else "ok") for b, r in zip(tool_uses, results)))
                if drafted and full_text.strip() and not any("not declared" in str(r.get("content")) for r in results):
                    self.messages.append({"role": "user", "content": results})
                    return full_text
                self.messages.append({"role": "user", "content": results})
                if pose_question:
                    # the turn ends on the question; the operator answers with the button
                    self.messages.append({"role": "assistant", "content": pose_question})
                    self.asked_to_move = True
                    on_delta(pose_question)
                    return pose_question
                fixing = any(r.get("is_error") and str(r.get("content", "")).startswith("invalid program") for r in results)
                if drafted:
                    invalid = 0  # a program went in: the failures before it are behind us, not a reason to throw it away
                if invalid > 2:
                    raise RuntimeError(texts.t(self.lang, "build_failed"))
            raise RuntimeError(texts.t(self.lang, "too_many_turns"))
        except BaseException:
            self.failed_turn = self.last_turn()
            del self.messages[start:]
            raise


MARKDOWN = re.compile(r"\*\*(.+?)\*\*|`{1,3}([^`]*)`{1,3}|^#{1,6}\s+", re.M | re.S)


def _trace(line: str) -> None:
    print(f"[ai-program] {line}", flush=True)


def _usage(response) -> str:
    u = getattr(response, "usage", None)
    if u is None:
        return "no usage"
    return (f"input {u.input_tokens} · cache_write {getattr(u, 'cache_creation_input_tokens', None) or 0} · "
            f"cache_read {getattr(u, 'cache_read_input_tokens', None) or 0} · output {u.output_tokens}")


def plain_text(text: str) -> str:
    """Operators read this in a chat bubble, not a markdown viewer."""
    return MARKDOWN.sub(lambda m: m.group(1) or m.group(2) or "", text or "")


def _nums(v):
    return [round(float(x), 3) for x in (list(v) if v is not None else [])]


def _first(obj, *names):
    for n in names:
        v = getattr(obj, n, None)
        if v is not None:
            return v
    return None


def redundancy_index(pose: dict) -> int | None:
    """Which joint a 7-axis arm's controller holds as a cartesian pose's 7th value: the one joint whose angle equals it.
    None for a 6-axis arm, when the pose lacks the value, or while several joints share it (every joint 0)."""
    joints, carte = pose.get("joint_deg") or [], pose.get("cartesian") or []
    if len(joints) < 7 or len(carte) < 7:
        return None
    hits = [i for i, v in enumerate(joints[:7]) if abs(float(v) - float(carte[6])) < 0.01]
    return hits[0] if len(hits) == 1 else None


def read_pose(manipulate, robot_model: str) -> dict:
    if not robot_model:
        raise RuntimeError("robot model unknown")
    state: object = manipulate.state.state_core(robot_model=robot_model)
    if inspect.iscoroutine(state):
        state = asyncio.run(state)
    return {
        "joint_deg": _nums(_first(state, "joint_q_ref", "jointQRef")),
        "cartesian": _nums(_first(state, "carte_x_ref", "carteXRef")),
    }


def read_limits(manipulate, robot_model: str) -> list[tuple[float, float]]:
    """The joint limits the operator saved on a manipulate component's controller (Joint Kinematic Limit; deg, mm for a
    slide; ±360 when never set), in its joint order. The controller keeps targets inside these and its mechanical ranges."""
    cfg: object = manipulate.config.call_config_robotarm(robot_model=robot_model)
    if inspect.iscoroutine(cfg):
        cfg = asyncio.run(cfg)
    lo, hi = _nums(_first(cfg, "kine_limit_pos_low", "kineLimitPosLow")), _nums(_first(cfg, "kine_limit_pos_up", "kineLimitPosUp"))
    return list(zip(lo, hi))


def read_tool(manipulate, robot_model: str) -> dict | None:
    """The arm's active tool (state_core toolName in the controller's tool list): TCP offset from the flange and its collision box."""
    state: object = manipulate.state.state_core(robot_model=robot_model)
    if inspect.iscoroutine(state):
        state = asyncio.run(state)
    name = _first(state, "tool_name", "toolName")
    tools: object = manipulate.config.call_config_toollist(robot_model=robot_model)
    if inspect.iscoroutine(tools):
        tools = asyncio.run(tools)
    for i in range(8):
        t = _first(tools, f"t_configs{i}", f"tConfigs{i}")
        if t is not None and _first(t, "tool_name", "toolName") == name:
            tcp = [*_nums(_first(_first(t, "tcp_offset", "tcpOffset"), "v")), *_nums(_first(_first(t, "tcp_euler", "tcpEuler"), "v"))]
            kind = int(_first(t, "box_type", "boxType") or 0)
            return {"name": name, "tcp": tcp, "box": [kind, *_nums(_first(_first(t, "box_parameter", "boxParameter"), "f"))] if kind else None}
    return None


def describe_error(e: Exception, lang: str = "ko") -> str:
    if isinstance(e, Cancelled):
        return texts.t(lang, "cancelled")
    if isinstance(e, anthropic.AuthenticationError):
        return texts.t(lang, "bad_key")
    if isinstance(e, anthropic.RateLimitError):
        return texts.t(lang, "rate_limit")
    if isinstance(e, anthropic.APIConnectionError):
        return texts.t(lang, "no_connection")
    if isinstance(e, anthropic.APIStatusError):
        return texts.t(lang, "api_error", status=e.status_code, message=e.message)
    return str(e)
