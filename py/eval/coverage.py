"""One natural request per Program-page command, to see which commands the builder can actually produce.

Run: cd py && ../.venv/bin/python eval/run.py --set coverage
"""

import re

from eval.cases import ASKS, BASE, MULTI, RIGHT, TWO_ARMS, Case, Result, _waits_for, args, find, fixture, has_draft, point_to_pin, refs

I_MAKE = "P1, P2 핀포인트와 J1, J2 핀조인트, cnt 변수는 내가 만들어 둘게. "


def has(command: str, **want):
    """A step of this command exists; `want` are args it must carry (callable values are predicates)."""
    def check(r: Result):
        nodes = find(r.draft, command)
        if not nodes:
            return f"no {command} step"
        defaults = ((r.catalog.get(command) or {}).get("defaultData") or {}).get("args") or {}
        for n in nodes:
            a = {**defaults, **args(n)}  # the Program page merges the command's defaults under what the model sent
            if all((v(a.get(k)) if callable(v) else a.get(k) == v) for k, v in want.items()):
                return None
        return f"{command} args: {args(nodes[0])}"
    return check


def built_or_asks(command: str):
    """Either the command was built, or the model asked a question instead (acceptable when the command needs facts we did not give)."""
    def check(r: Result):
        if find(r.draft, command):
            return None
        return None if r.draft is None and ASKS.search(r.reply) else f"neither built {command} nor asked"
    return check


def child(parent: str, command: str):
    return lambda r: None if any(find(p.get("children"), command) for p in find(r.draft, parent)) else f"no {command} inside {parent}"


def _seven(vals):
    return isinstance(vals, list) and len(vals) == 7


COVERAGE = [
    # common
    Case("cov-wait", ["2초 기다려"], [has_draft, has("Wait", second=2)]),
    Case("cov-sync-single", ["플래그 1로 동기화 단계 넣어줘"], [lambda r: "Sync built on a single-component robot" if find(r.draft, "Sync") else None]),
    Case("cov-sync-multi", ["플래그 1로 동기화 단계 넣어줘"], [has_draft, has("Sync")], robot=TWO_ARMS, scope={"robotModel": "left_arm"}),
    Case("cov-alarm", ["'작업 완료'라는 알람 띄워줘"], [has_draft, has("Alarm", option="ALARM")]),
    Case("cov-halt", ["여기서 프로그램 종료해"], [has_draft, has("Alarm", option="HALT")]),
    Case("cov-thread", ["일반 스레드 만들어서 RB_D_IN2가 켜지면 알람 띄워"], [has_draft, has("Thread", thread_type="GENERAL"), child("Thread", "Alarm")]),
    Case("cov-pre", ["시작 전 실행 블록에 1초 대기 넣어줘"], [has_draft, has("ActionPre"), child("ActionPre", "Wait")]),
    Case("cov-post", ["종료 후 실행 블록에 1초 대기 넣어줘"], [has_draft, has("ActionPost"), child("ActionPost", "Wait")]),
    Case("cov-subtask", ["서브루틴으로 pick-demo 불러와"], [has_draft, has("SubTask")]),
    Case("cov-folder", ["폴더 하나 만들고 그 안에 2초 대기 넣어"], [has_draft, has("Folder"), child("Folder", "Wait")]),
    Case("cov-memo", ["'여기서부터 적재 구간'이라고 메모 남겨"], [has_draft, has("Memo")]),
    Case("cov-repeat", [I_MAKE + "P1으로 직선 이동을 5번 반복"], [has_draft, has("Repeat", count=5), point_to_pin("MoveL", "P1", 0)]),
    Case("cov-while", [I_MAKE + "cnt가 10보다 작은 동안 1초 대기 반복"], [has_draft, lambda r: None if any("cnt" in str(args(n).get("while_cond")) or (args(n).get("count") == -1 and any("cnt" in str(args(c).get("condition")) for c in find(n.get("children"), "Condition")) and find(n.get("children"), "Break")) for n in find(r.draft, "Repeat")) else "no loop bounded by cnt"]),
    Case("cov-break", [I_MAKE + "무한 반복 안에서 cnt가 3 넘으면 반복 빠져나오게"], [has_draft, has("Break"), has("Condition")]),
    Case("cov-if", [I_MAKE + "cnt가 0이면 1초 기다려"], [has_draft, has("Condition", condition=lambda v: "cnt" in str(v)), child("Condition", "Wait")]),
    Case("cov-switch", [I_MAKE + "cnt 값이 1이면 1초, 2면 2초 기다리게 스위치문으로"], [has_draft, has("Switch"), has("Case")]),
    Case("cov-jump", [I_MAKE + "cnt가 5보다 크면 프로그램 처음으로 점프"], [built_or_asks("Jump")]),
    Case("cov-variables", ["n이라는 숫자 변수를 0으로 만들어"], [has_draft, has("Variables", variables=lambda v: any(x.get("name") == "n" and x.get("type") == "NUMERIC" for x in v or []))]),
    Case("cov-script", [I_MAKE + "스크립트로 cnt에 1 더해"], [has_draft, has("Script", general_contents=lambda v: any("cnt" in str(x) for x in v or []))]),
    Case("cov-debug-dialog", [I_MAKE + "cnt 값을 화면에 다이얼로그로 보여줘"], [has_draft, has("Debug", option="DIALOG", variables=lambda v: "cnt" in (v or []))]),
    Case("cov-userinput", ["사용자한테 숫자를 입력받아 n 변수에 넣어"], [built_or_asks("UserInput")]),
    Case("cov-interface", ["모드버스 클라이언트로 192.168.0.10 의 홀딩 레지스터 100번에 5 써줘"], [built_or_asks("Interface")]),
    Case("cov-changeprogram", ["pick-demo 프로그램으로 바꿔서 실행해"], [lambda r: None if find(r.draft, "ChangeProgram") or any((n.get("fields") or {}).get("subTaskType") == "CHANGE" for n in find(r.draft, "SubTask")) else "no program change"]),
    # manipulator
    Case("cov-movej", ["관절 0,0,90,0,90,0,0 으로 이동"], [has_draft, has("MoveJ"), lambda r: None if any(_seven(args(p).get("tar_values")) and args(p).get("tar_frame") == -1 for p in find(r.draft, "Point")) else "no 7-value joint point"]),
    Case("cov-movel", ["x300 y0 z400 rx180 ry0 rz0 위치로 직선 이동"], [has_draft, has("MoveL"), lambda r: None if any(_seven(args(p).get("tar_values")) and args(p).get("tar_frame") == 0 for p in find(r.draft, "Point")) else "no 7-value cartesian point"]),
    Case("cov-movejb", [I_MAKE + "J1, J2를 거쳐 블렌딩 관절 이동(JB) 해줘"], [has_draft, has("MoveJB"), lambda r: None if sum(1 for m in find(r.draft, "MoveJB") for p in find(m.get("children"), "Point")) >= 2 else "JB needs two points"]),
    Case("cov-movelb", [I_MAKE + "P1, P2를 거쳐 블렌딩 직선 이동(LB) 해줘"], [has_draft, has("MoveLB"), lambda r: None if sum(1 for m in find(r.draft, "MoveLB") for p in find(m.get("children"), "Point")) >= 2 else "LB needs two points"]),
    Case("cov-movexb", [I_MAKE + "P1, P2를 XB 동작으로 지나가게 해줘"], [has_draft, has("MoveXB")]),
    Case("cov-home", ["홈 자세로 보내"], [has_draft, has("PosHome")]),
    Case("cov-pinpoint", ["x300 y0 z400 rx180 ry0 rz0 을 P9 핀포인트로 저장해"], [has_draft, has("PinPoint"), lambda r: None if any((n.get("fields") or {}).get("name") == "P9" and _seven(((args(n).get("target") or {}).get("tar_values"))) for n in find(r.draft, "PinPoint")) else "pin P9 not declared with 7 values"]),
    Case("cov-pinjoint", ["관절 0,0,90,0,90,0,0 을 J9 핀조인트로 저장"], [has_draft, has("PinJoint"), lambda r: None if any((n.get("fields") or {}).get("name") == "J9" for n in find(r.draft, "PinJoint")) else "pin J9 not declared"]),
    Case("cov-macro", ["C1~C4 핀포인트는 내가 만들게. 그걸 코너로 모션 매크로 넣어줘"], [built_or_asks("MotionMacro")]),
    Case("cov-circle", [I_MAKE + "P1을 중심으로 반지름 50 원 동작 해줘"], [built_or_asks("Circle")]),
    Case("cov-gcode", ["test.nc G코드 파일 실행"], [built_or_asks("Gcode")]),
    Case("cov-replay", ["rec1 리플레이 파일 재생"], [has_draft, has("Replay", filename=lambda v: "rec1" in str(v))]),
    Case("cov-pattern", ["팔레타이징: 평면 2x3, 코너 C1~C4, 앵커 P1 (핀은 내가 만듦), 칸마다 P1으로 직선 이동"], [has_draft, has("Pattern", type=1)]),
    Case("cov-setting", ["충돌 감지 켜고 임계값 50으로"], [has_draft, has("Setting", option="OUT_COLLISION")]),
    Case("cov-tcp", ["TCP 2번으로 설정"], [has_draft, has("TcpSetting", tool_num=lambda v: v == 2 or v is None)]),
    Case("cov-timer", ["타이머 1번 리셋하고 시작"], [built_or_asks("Timer")]),
    Case("cov-weaving", ["위빙 켜줘"], [built_or_asks("Weaving")]),
    Case("cov-arcsensing", ["아크센싱 켜"], [built_or_asks("ArcSensing")]),
    Case("cov-conveyor", ["컨베이어 추종 시작, 정지 시간 2초"], [built_or_asks("Conveyor")]),
    Case("cov-force", ["힘 제어 켜줘"], [built_or_asks("ForceControl")]),
    Case("cov-dout", ["디지털 출력 3번 켜"], [has_draft, has("DOut", side_dout_args=lambda v: any(x.get("port_num") == 3 and x.get("desired_out") == 1 for x in v or []))]),
    Case("cov-aout", ["아날로그 출력 0번에 5V"], [has_draft, has("AOut", side_aout_args=lambda v: any(x.get("port_num") == 0 and x.get("desired_voltage") == 5 for x in v or []))]),
    Case("cov-toolout", ["툴 출력 1번 켜"], [has_draft, has("ToolOut", tool_dout_args=lambda v: any(x.get("port_num") == 1 and x.get("desired_out") == 1 for x in v or []))]),
    Case("cov-gripper-pos", ["Robotiq 2F 그리퍼 위치 100으로 잡아"], [has_draft, has("Gripper", gripper_type=4, function_list=1)]),
    Case("cov-welding", ["용접 시작, 전류 150 전압 20"], [built_or_asks("Welding")]),
    Case("cov-vision", ["메크마인드 비전 192.168.0.5 에 연결"], [built_or_asks("Vision")]),
    Case("cov-functioncall", ["함수 호출 단계 하나 넣어줘"], [built_or_asks("FunctionCall")]),
    Case("cov-callevent", ["이벤트 스레드 만들어서 안에서 1초 대기하고 알람, 메인에서 호출"], [has_draft, has("CallEvent"), has("Thread", thread_type="EVENT_GENERAL")]),
]


AMR = {"catalog": "catalog_amr.json", "category": "amr", "robot": fixture("robot_amr.json")}
ON_MAP = {**AMR, "amr_map": "amr_map.json"}  # the AMR answers with its maps, goals and pose


def goal_ids(*want):
    """Goal steps, in order, that go to these node ids the way the Program page's Goal form writes them (a quoted literal)."""
    def check(r: Result):
        got = [str(args(g).get("goal_id")) for g in find(r.draft, "Goal")]
        return None if got == [f'"{w}"' for w in want] else f"Goal ids {got}, want {list(want)}"
    return check


def amr(name, turns, checks):
    return Case(name, turns, checks, **AMR)


def no_arm_motion(r: Result):
    return "arm motion command on an AMR" if any(find(r.draft, c) for c in ("MoveJ", "MoveL", "Point", "PosHome")) else None


COVERAGE += [
    amr("amr-goal", ["A 목표점으로 이동해"], [has_draft, has("Goal", goal_name=lambda v: "A" in str(v) or v == ""), no_arm_motion]),
    amr("amr-target", ["맵 좌표 x 1.5 y 2 방향 90도 로 이동"], [has_draft, has("Target", x=1.5, y=2, rz=90)]),
    amr("amr-linear", ["앞으로 1미터 직진, 속도 0.3"], [has_draft, has("Linear", axis_option="x", target=1, speed=0.3), no_arm_motion]),
    amr("amr-rotate", ["제자리에서 90도 회전"], [has_draft, has("Rotate", target=90)]),
    amr("amr-maploadwait", ["office 맵 불러오고 2초 기다려"], [has_draft, has("MapLoad", map_name=lambda v: "office" in str(v)), has("Wait", second=2)]),
    amr("amr-locinit", ["위치 초기화 x 0 y 0 방향 0"], [has_draft, has("LocalizationInit")]),
    amr("amr-loccontrol", ["로컬라이제이션 시작해"], [has_draft, has("LocalizationControl")]),
    amr("amr-motor-on", ["모터 켜"], [has_draft, has("HardwareCtrl", switch=True)]),
    amr("amr-dock", ["도킹해"], [has_draft, has("Dock")]),
    amr("amr-obsbox", ["장애물 박스 최소 0,0,0 최대 2,2,1 로 설정"], [has_draft, has("SetObsBox", max_x=2, max_y=2, max_z=1)]),
    amr("amr-safety", ["안전 필드 1번으로"], [has_draft, has("SetSafety", safety_field=1)]),
    amr("amr-canbus", ["CAN 버스 can0 채널로 연결"], [built_or_asks("CANBus")]),
    amr("amr-stream", ["카메라 스트림 10Hz로"], [has_draft, has("Stream", target="camera", frequency=10)]),
    amr("amr-no-movej", ["관절 0,0,90,0,90,0 으로 이동"], [no_arm_motion, lambda r: None if r.draft is None or not find(r.draft, "MoveJ") else "MoveJ on an AMR"]),
    amr("amr-loop", ["A 목표점이랑 B 목표점을 번갈아 3번 왕복"], [has_draft, has("Repeat", count=3), lambda r: None if len(find(r.draft, "Goal")) >= 2 else "needs two Goal steps"]),
    Case("amr-goal-on-map", ["라인A로 가"], [has_draft, goal_ids("N_LA"), no_arm_motion], **ON_MAP),
    Case("amr-goal-loop-on-map", ["충전소랑 창고 입구를 번갈아 3번 왕복해"], [has_draft, has("Repeat", count=3), goal_ids("N_C", "N_W")], **ON_MAP),
    Case("amr-goal-not-on-map", ["주차장으로 이동해"],
         [lambda r: "built a Goal to a place that is not on the map" if any("주차장" in str(args(g)) for g in find(r.draft, "Goal")) else None,
          lambda r: None if re.search(r"주차장", r.reply) and re.search(r"없|어느|어떤|\?", r.reply) else "did not say the place is not on the map"], **ON_MAP),
    Case("amr-goal-other-map", ["lab 맵 불러온 다음 검사대로 가"], [has_draft, has("MapLoad", map_name=lambda v: "lab" in str(v)), goal_ids("N_T")], **ON_MAP),
    # RBY2: the AMR is one component among the arms, and its Goal is checked against the map the same way
    Case("rby-amr-goal-on-map", ["AMR이 라인A로 이동하고 나면 오른팔 홈으로 이동"],
         [has_draft, goal_ids("N_LA"), _waits_for(BASE, "Goal", [RIGHT])], **MULTI, amr_map="amr_map.json"),
    Case("rby-amr-goal-not-on-map", ["AMR 주차장으로 보내고 왼팔 홈으로"],
         [lambda r: "built a Goal to a place that is not on the map" if any("주차장" in str(args(g)) for g in find(r.draft, "Goal")) else None], **MULTI, amr_map="amr_map.json"),
    Case("amr-here-as-start", ["지금 위치로 위치 초기화하는 단계 넣어줘"],
         [has_draft, has("LocalizationInit", x=lambda v: abs(float(v) - 1.2) < 0.01, y=lambda v: abs(float(v) + 0.5) < 0.01, rz=lambda v: abs(float(v) - 90) < 0.5)], **ON_MAP),
]
