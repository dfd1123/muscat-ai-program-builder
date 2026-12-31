import host

DRAFT = {"name": "ai-program", "commands": [{"command": "Wait", "args": {"second": 1}}], "preview": ["Wait"]}


class Screen:
    """A Muscat screen answering the host/ topics; `refuse` maps a topic (or a component) to the error it answers with."""

    def __init__(self, open_=True, refuse=None):
        self.open, self.refuse, self.calls = open_, refuse or {}, []

    def __call__(self, topic, payload=None, timeout=3.0):
        self.calls.append((topic, payload))
        if not self.open:
            return None
        why = self.refuse.get(topic) or self.refuse.get(((payload or {}).get("scope") or {}).get("robotModel"))
        return {"ok": False, "error": why} if why else {"ok": True, "result": None}

    def toasts(self):
        return [p for t, p in self.calls if t == "host/toast"]


def test_the_program_goes_on_the_page_and_a_toast_says_so():
    screen = Screen()
    assert host.hand_over(screen, DRAFT, {"taskId": "t1"}, reply="1초 대기를 넣었습니다.") is True
    assert screen.calls[0] == ("host/program/setSteps", {"steps": DRAFT["commands"], "scope": {"taskId": "t1"}})
    assert screen.toasts() == [{"title": host.TITLE, "message": "프로그램 트리에 반영됨 — 1초 대기를 넣었습니다.", "type": "success"}]


def test_each_component_task_goes_to_its_own_task_as_the_panel_does():
    tasks = [{"command": "Task", "component": "C500880", "children": [{"command": "Wait", "args": {"second": 1}}]},
             {"command": "Task", "component": "QD-RBY", "children": []},  # no main task for the AMR on this page, nothing to put there
             {"command": "Task", "component": "C502880", "children": []}]
    screen = Screen(refuse={"QD-RBY": "no task for component QD-RBY"})
    assert host.hand_over(screen, {"commands": tasks}, {"taskId": "ignored for a multi-component program"}, reply="ok") is True
    sent = [p for t, p in screen.calls if t == "host/program/setSteps"]
    assert [(p["scope"], len(p["steps"])) for p in sent] == [({"robotModel": "C500880"}, 1), ({"robotModel": "QD-RBY"}, 0), ({"robotModel": "C502880"}, 0)]
    assert screen.toasts()[0]["type"] == "success"
    # steps for a component that has no task are a real refusal
    full = [{**tasks[1], "children": [{"command": "Wait", "args": {"second": 1}}]}]
    screen = Screen(refuse={"QD-RBY": "no task for component QD-RBY"})
    assert host.hand_over(screen, {"commands": full}, None, reply="ok") is False and screen.toasts()[0]["type"] == "warning"


def test_no_muscat_screen_leaves_the_outcome_for_the_panel():
    screen = Screen(open_=False)
    assert host.hand_over(screen, DRAFT, None, reply="done") is False
    assert [t for t, _ in screen.calls] == ["host/program/setSteps"]  # nobody to toast to either

    def timeout(topic, payload=None, timeout=3.0):
        raise TimeoutError("No reply before timeout=10")
    assert host.hand_over(timeout, DRAFT, None, reply="done") is False


def test_what_the_toast_says_when_there_is_no_program_or_it_went_wrong():
    screen = Screen()
    assert host.hand_over(screen, None, None, reply="이벤트 쓰레드가 호출되면 무엇을 할까요? " + "가" * 200) is False  # a question: nothing applied
    said = screen.toasts()[0]
    assert said["type"] == "info" and said["message"].startswith("이벤트 쓰레드") and len(said["message"]) == host.BRIEF and said["message"].endswith("…")
    assert [t for t, _ in screen.calls] == ["host/toast"]

    screen = Screen(refuse={"host/program/setSteps": "program not loaded"})
    assert host.hand_over(screen, DRAFT, None, reply="넣었습니다.") is False  # the panel applies it once a program is open
    assert screen.toasts() == [{"title": host.TITLE, "message": "프로그램에 반영하지 못했어요: Program 페이지에서 프로그램을 먼저 열어주세요", "type": "warning"}]

    screen = Screen(refuse={"host/program/setSteps": "program not loaded"})  # an English panel sent the request
    assert host.hand_over(screen, DRAFT, None, reply="Added.", lang="en") is False
    assert screen.toasts()[0]["message"] == "Could not apply the program: Open a program on the Program page first"

    screen = Screen()  # the turn failed after an earlier draft of it went in: the draft is on the page, the toast is the error
    assert host.hand_over(screen, DRAFT, None, error="프로그램 생성에 반복 실패했습니다.") is True
    assert screen.toasts()[0] == {"title": host.TITLE, "message": "프로그램 생성에 반복 실패했습니다.", "type": "warning"}

    screen = Screen()  # an emptied program is still a program to apply
    assert host.hand_over(screen, {"commands": []}, None, reply="비웠습니다.") is True and screen.calls[0][1] == {"steps": []}
