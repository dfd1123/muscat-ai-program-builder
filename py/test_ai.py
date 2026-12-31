import json
import re

import anthropic
import numpy
import pytest

from pathlib import Path
from typing import cast

import ai
import amr
import testdata
import program


class _Block:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Stream:
    def __init__(self, events, final):
        self._events, self._final = events, final

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def __iter__(self):
        return iter(self._events)

    def get_final_message(self):
        return self._final


class _FakeClient:
    def __init__(self, turns):
        self._turns = list(turns)
        self.messages = self

    def stream(self, **kw):
        self.last_kwargs = kw
        return self._turns.pop(0)


def _result(chat) -> dict:
    return cast(dict, list(cast(list, chat.messages[2]["content"]))[0])


def _text_turn(text, stop="end_turn"):
    return _Stream([_Block(type="text", text=text)], _Block(content=[_Block(type="text", text=text)], stop_reason=stop))


def _tool_turn(name, inp):
    blk = _Block(type="tool_use", id="t1", name=name, input=inp)
    return _Stream([], _Block(content=[blk], stop_reason="tool_use"))


def test_program_tool_sets_draft_and_continues(monkeypatch):
    steps = [{"command": "Wait", "args": {"second": 1}}]
    fake = _FakeClient([_tool_turn("program", {"name": "p", "steps": steps}), _text_turn("done")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    drafts, deltas = [], []
    reply = chat.send({"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}, "hi", deltas.append, drafts.append)
    assert reply == "done" and deltas == []  # the reply comes with the turn's end, not streamed (text between tool calls would leak)
    assert "tools" in fake.last_kwargs  # after an edit the model may keep editing before it answers
    assert len(chat.messages) == 4 and chat.transcript[-1]["text"] == reply and chat.transcript[-1]["at"] > 0
    turn = chat.last_turn()
    assert [m["role"] for m in turn] == ["user", "assistant", "user", "assistant"]
    assert turn[1]["content"][0]["name"] == "program"
    assert drafts[0]["steps"][0]["command"] == "Wait" and chat.draft == drafts[0]
    tool_result = _result(chat)
    assert tool_result["type"] == "tool_result" and tool_result["content"].startswith("ok\n[For your own check only") and tool_result["content"].endswith("The program is now (address steps by the `at` in brackets):\n- [1] Wait (1s)")


def test_text_before_program_tool_skips_explain_turn(monkeypatch):
    blk = _Block(type="tool_use", id="t1", name="program", input={"name": "p", "steps": [{"command": "Wait", "args": {"second": 1}}]})
    turn = _Stream([_Block(type="text", text="대기 1초 프로그램입니다.")], _Block(content=[_Block(type="text", text="대기 1초 프로그램입니다."), blk], stop_reason="tool_use"))
    fake = _FakeClient([turn])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    reply = chat.send(CFG, "hi", lambda t: None, lambda d: None)
    assert reply == "대기 1초 프로그램입니다." and len(fake._turns) == 0 and len(chat.messages) == 3


def test_unchanged_program_is_rejected(monkeypatch):
    steps = [{"command": "Wait", "args": {"second": 1}}]
    fake = _FakeClient([_tool_turn("program", {"name": "p", "steps": steps}), _text_turn("built"), _tool_turn("program", {"name": "p", "steps": steps}), _text_turn("질문")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.send(CFG, "hi", lambda t: None, lambda d: None)
    reply = chat.send(CFG, "again", lambda t: None, lambda d: None)
    assert reply == "질문"
    assert cast(dict, list(cast(list, chat.messages[-2]["content"]))[0])["is_error"] is True


def test_thinking_only_turn_is_nudged(monkeypatch):
    stall = _Stream([], _Block(content=[_Block(type="thinking", thinking="plan")], stop_reason="end_turn"))
    fake = _FakeClient([stall, _text_turn("그 위치는 아직 알 수 없는 값입니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    assert chat.send(CFG, "hi", lambda t: None, lambda d: None) == "그 위치는 아직 알 수 없는 값입니다."
    assert chat.messages[2]["role"] == "user"


def test_invalid_program_is_reported_as_tool_error(monkeypatch):
    fake = _FakeClient([_tool_turn("program", {"name": "p", "steps": [5]}), _text_turn("fixme")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.send({"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}, "hi", lambda t: None, lambda d: None)
    assert chat.draft is None
    assert _result(chat)["is_error"] is True


def test_get_current_pose_tool(monkeypatch):
    fake = _FakeClient([_tool_turn("get_current_pose", {}), _text_turn("ok")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {"joint_deg": [1, 2, 3, 4, 5, 6]})
    chat.send({"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}, "hi", lambda t: None, lambda d: None)
    assert '"joint_deg"' in _result(chat)["content"]


def _chat(monkeypatch, turns):
    fake = _FakeClient(turns)
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    return ai.Chat(lambda: {})


CFG = {"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}


def test_refusal_truncates_history(monkeypatch):
    chat = _chat(monkeypatch, [_text_turn("", stop="refusal")])
    reply = chat.send(CFG, "hi", lambda t: None, lambda d: None)
    assert chat.messages == [] and reply == "요청을 처리할 수 없습니다."


def test_max_tokens_raises_and_truncates(monkeypatch):
    chat = _chat(monkeypatch, [_text_turn("x", stop="max_tokens")])
    with pytest.raises(RuntimeError):
        chat.send(CFG, "hi", lambda t: None, lambda d: None)
    assert chat.messages == []


def test_three_invalid_programs_raise(monkeypatch):
    bad = {"name": "p", "steps": [{"type": "wait"}]}
    chat = _chat(monkeypatch, [_tool_turn("program", bad) for _ in range(3)])
    with pytest.raises(RuntimeError):
        chat.send(CFG, "hi", lambda t: None, lambda d: None)
    assert chat.messages == [] and chat.draft is None


def test_a_program_that_goes_in_is_kept_even_after_failed_calls(monkeypatch):
    """The third failure came in the same reply as a program that went in: keep that program."""
    bad = {"name": "p", "steps": [{"type": "wait"}]}
    good = {"steps": [{"command": "Wait", "args": {"second": 1}}]}
    both = _Stream([], _Block(content=[_Block(type="tool_use", id="t1", name="update_step", input={"at": "9", "args": {}}),
                                       _Block(type="tool_use", id="t2", name="program", input=good)], stop_reason="tool_use"))
    chat = _chat(monkeypatch, [_tool_turn("program", bad), _tool_turn("program", bad), both, _text_turn("넣었습니다.")])
    assert chat.send(CFG, "hi", lambda t: None, lambda d: None) == "넣었습니다."
    assert chat.draft and chat.draft["steps"][0]["command"] == "Wait"


def test_turn_limit(monkeypatch):
    chat = _chat(monkeypatch, [_tool_turn("get_current_pose", {}) for _ in range(17)])
    with pytest.raises(RuntimeError):
        chat.send(CFG, "hi", lambda t: None, lambda d: None)
    assert chat.messages == []


def test_read_pose_handles_arrays():
    class _State:
        async def state_core(self, robot_model):
            return _Block(jointQRef=numpy.array([1, 2, 3, 4, 5, 6]), carteXRef=None)

    pose = ai.read_pose(_Block(state=_State()), "C500920")
    assert pose == {"joint_deg": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0], "cartesian": []}


def test_current_tree_is_sent_once(monkeypatch):
    fake = _FakeClient([_text_turn("a"), _text_turn("b")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.current_tree = [{"command": "Wait", "args": {"second": 1}}]
    chat.send(CFG, "hi", lambda t: None, lambda d: None)
    chat.send(CFG, "again", lambda t: None, lambda d: None)
    assert "Current program" in str(chat.messages[0]["content"]) and chat.messages[2]["content"] == "again"


def test_dry_run_failure_goes_back_to_the_model(monkeypatch):
    import test_dryrun as td

    bad = [td._move("P9")]
    good = [td._pin("P9"), td._move("P9")]
    fake = _FakeClient([_tool_turn("program", {"name": "p", "steps": bad}), _tool_turn("program", {"name": "p", "steps": good}), _text_turn("ok")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.sdk_roots = td.ROOTS
    chat.catalog = ai.program.Catalog([
        {"command": "MoveL", "defaultData": {"method": "MoveL", "args": {}}},
        {"command": "Point", "defaultData": {"method": "Point", "funcName": "rb_manipulate_sdk.point.set_point", "args": {}}},
        {"command": "PinPoint", "defaultData": {"method": "PinPoint", "funcName": "rb_manipulate_sdk.program.set_pin_point_or_joint", "args": {}}},
    ])
    monkeypatch.setattr(ai.program, "undeclared_refs", lambda tree: [])
    chat.send(CFG, "go", lambda t: None, lambda d: None)
    assert [d["ok"] for d in chat.dryruns] == [False, True]
    assert chat.draft is not None


def test_plain_text_strips_markdown():
    assert ai.plain_text("서브루틴 **awdadw** 를 `삽입`했습니다.\n## 참고") == "서브루틴 awdadw 를 삽입했습니다.\n참고"


def test_ask_pattern_matches_korean_requests_without_question_mark():
    assert ai.ASK_Q.search("원하시는 초기화 동작을 알려 주세요.")
    assert not ai.ASK_Q.search("프로그램을 반영했습니다.")


def test_claimed_success_without_change_is_pushed_to_act(monkeypatch):
    steps = [{"command": "Wait", "args": {"second": 1}}]
    fake = _FakeClient([_text_turn("대기를 추가했습니다."), _tool_turn("program", {"steps": steps}), _text_turn("1초 대기를 넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    drafts = []
    reply = chat.send(CFG, "1초 기다려", lambda t: None, drafts.append)
    assert drafts and "넣었습니다" in reply


def test_rejected_edit_then_success_claim_is_corrected(monkeypatch):
    base = [{"command": "Thread", "args": {"thread_type": "EVENT_GENERAL"}, "children": [{"command": "Repeat", "args": {"count": -1}, "children": [{"command": "Wait", "args": {"second": 1}}]}]}]
    fake = _FakeClient([
        _tool_turn("remove_steps", {"at": ["1.1"]}),
        _text_turn("무한 반복을 제거했습니다."),
        _text_turn("반복을 지우면 스레드가 비어서 지우지 못했어요. 안에 무엇을 넣을까요?"),
    ])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.catalog = program.Catalog([{"command": "Thread", "rules": {"requireChildren": True}}, {"command": "Repeat", "rules": {"requireChildren": True}}, {"command": "Wait"}])
    chat.current_tree = base
    reply = chat.send(CFG, "무한 반복 지워", lambda t: None, lambda d: None)
    assert "지우지 못했어요" in reply and chat.draft is None


def test_tool_call_written_as_text_is_pushed_to_call(monkeypatch):
    steps = [{"command": "Wait", "args": {"second": 1}}]
    fake = _FakeClient([_text_turn('program({"steps":[{"command":"Wait"}]})'), _tool_turn("program", {"steps": steps}), _text_turn("1초 대기를 넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    drafts = []
    assert "넣었습니다" in chat.send(CFG, "1초 기다려", lambda t: None, drafts.append) and drafts


def test_json_program_in_text_counts_as_text_call():
    assert ai._written_tool_call('프로그램 이름: Rotate_90\n{\n  "name": "Rotate_90",\n  "steps": [ {"command": "Rotate"} ]\n}')
    assert ai._written_tool_call('[{"command":"Memo","args":{"memo":"Program cleared."}}]')
    assert ai._written_tool_call('program({"steps": []})')
    assert ai._written_tool_call('{"steps":[{"command":"MoveJ","children":[]}]}] }')
    assert ai._written_tool_call('{\n  "tool": "ask_to_move_robot",\n  "arguments": {"message": "옮겨 주세요"}\n}')
    assert ai._written_tool_call('{\n  "message": "목표 위치로 로봇을 이동하고 아래 버튼을 눌러 주세요."\n}')
    assert not ai._written_tool_call("90도 회전하도록 추가했습니다.")
    assert not ai._written_tool_call('설정값은 {"speed": 50} 입니다')
    assert not ai._written_tool_call("P1 좌표를 알려 주세요 (예: [300, 0, 400])")


ROBOT = {"components": {"left_arm": {"axes": 7, "alias": "Left Arm", "be_service": "manipulate"},
                        "right_arm": {"axes": 7, "alias": "Right Arm", "be_service": "manipulate"},
                        "base": {"alias": "AMR", "be_service": "amr"}}}


def _task(c, *steps):
    return {"command": "Task", "component": c, "children": list(steps)}


def test_whole_robot_program_is_one_task_per_component(monkeypatch):
    cat = program.Catalog([{"command": "PosHome", "source": "manipulate", "defaultData": {"args": {"robot_model": ""}}},
                           {"command": "Sync", "source": "common", "defaultData": {"args": {"flag": "1"}}},
                           {"command": "AmrGoal", "source": "amr", "defaultData": {"args": {}}}])
    home = {"command": "PosHome", "args": {}}
    bare = [home]
    lone = [_task("left_arm", home, {"command": "Sync", "args": {"flag": "1"}})]
    wrong_kind = [_task("base", home)]
    good = [_task("left_arm", home, {"command": "Sync", "args": {"flag": "1"}}), _task("right_arm", {"command": "Sync", "args": {"flag": "1"}}, home)]
    for steps, error in ((bare, 'one {"command":"Task"'), (wrong_kind, "base (AMR) is amr")):
        with pytest.raises(program.ProgramValidationError, match=re.escape(error)):
            program.to_robot_tree(steps, cat, ROBOT)
    fake = _FakeClient([_tool_turn("program", {"steps": s}) for s in (lone, good)] + [_text_turn("왼팔 다음 오른팔")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.catalog, chat.robot = cat, ROBOT
    chat.current_tree = program.wrap_tasks({"base": [{"command": "AmrGoal", "args": {}}]}, ROBOT)
    chat.send(CFG, "왼팔 홈 다음 오른팔 홈", lambda t: None, lambda d: None)
    errors = [r["content"] for m in cast(list, chat.messages) if m["role"] == "user" and isinstance(m["content"], list) for r in m["content"] if r.get("is_error")]
    assert "flag 1 is only in left_arm" in errors[0]
    tree = (chat.draft or {})["steps"]
    assert [t["component"] for t in tree] == ["left_arm", "right_arm", "base"]  # left out: kept as it was
    assert tree[2]["children"][0]["command"] == "AmrGoal" and tree[1]["children"][0]["command"] == "Sync"
    assert "Left Arm" in chat.system_prompt() and "Sync" in chat.system_prompt()


def test_context_switch_rules():
    assert ai.context_switch(None, "p1|t1") is None
    assert ai.context_switch("p1|t1", "p2|t1") == "program"
    assert ai.context_switch("p1|t1", "p1|t2") == "task"
    assert ai.context_switch("p1|t1", "p1|") is None  # toolbar panel after a tab keeps the conversation
    assert ai.context_switch("p1|", "p1|t1") is None
    assert ai.merge_context_key("p1|t1", "p1|") == "p1|t1"


def _turn(i):
    return [
        {"role": "user", "content": f"요청 {i}\n\n{ai.SNAPSHOT_MARK} — build on it…\n[{{}}]"},
        {"role": "assistant", "content": [{"type": "tool_use", "id": f"t{i}", "name": "program", "input": {"steps": []}}]},
        {"role": "user", "content": [{"type": "tool_result", "tool_use_id": f"t{i}", "content": "ok"}]},
        {"role": "assistant", "content": [{"type": "text", "text": f"답 {i}"}]},
    ]


def test_compact_keeps_recent_turns_and_shrinks_old_ones():
    msgs = [m for i in range(10) for m in _turn(i)]
    out = ai.compact_messages(msgs, keep_turns=3)
    assert out[0] == {"role": "user", "content": "요청 0"} and out[1] == {"role": "assistant", "content": "답 0"}
    assert out[-len(_turn(0)) * 3:] == msgs[-len(_turn(0)) * 3:]
    assert len(out) == 7 * 2 + 3 * 4


def test_compaction_drops_thinking_blocks_it_would_invalidate():
    think = {"type": "thinking", "thinking": "", "signature": "s"}
    msgs = [m for i in range(4) for m in _turn(i)]
    msgs[-1] = {"role": "assistant", "content": [think, {"type": "text", "text": "답 3"}]}
    msgs.insert(-1, {"role": "assistant", "content": [think]})
    assert ai.compact_messages(msgs, keep_turns=4) == msgs  # nothing rewritten: thinking stays valid
    out = ai.compact_messages(msgs, keep_turns=2)
    assert not any(isinstance(m["content"], list) and any(b["type"] == "thinking" for b in m["content"]) for m in out)
    assert out[-1] == {"role": "assistant", "content": [{"type": "text", "text": "답 3"}]} and all(m["content"] for m in out)


def test_state_round_trip_and_snapshot_reset():
    chat = ai.Chat(lambda: {})
    chat.load_state({"messages": [m for i in range(10) for m in _turn(i)], "transcript": [{"role": "user", "text": "x"}], "sent_tree": "[{}]", "context_key": "p|t"})
    state = chat.export_state(keep_turns=2, slack=0)
    assert state["context_key"] == "p|t" and state["transcript"] == [{"role": "user", "text": "x"}]
    assert state["sent_tree"] == "[{}]"  # the snapshot is still inside the kept turns
    chat.load_state({"messages": _turn(0) + [{"role": "user", "content": "다음"}, {"role": "assistant", "content": [{"type": "text", "text": "응"}]}] * 3, "sent_tree": "[{}]"})
    assert chat.export_state(keep_turns=2, slack=0)["sent_tree"] == ""  # snapshot compacted away → resend next turn


def test_compaction_waits_for_slack_turns_and_counts_only_verbatim_ones():
    """Compacting rewrites the history (a cache miss on all of it): not every turn, only every `slack` turns."""
    msgs = [m for i in range(10) for m in _turn(i)]
    assert ai.compact_messages(msgs, keep_turns=6, slack=4) == msgs
    msgs += _turn(10)
    out = ai.compact_messages(msgs, keep_turns=6, slack=4)
    assert len(out) == 5 * 2 + 6 * 4
    assert ai.compact_messages(out, keep_turns=6, slack=4) == out  # the summaries are not counted again
    grown = out + [m for i in range(11, 15) for m in _turn(i)]
    assert ai.compact_messages(grown, keep_turns=6, slack=4) == grown
    assert len(ai.compact_messages(grown + _turn(15), keep_turns=6, slack=4)) == 10 * 2 + 6 * 4


def test_request_split_over_two_edit_replies_applies_both(monkeypatch):
    home = {"after": "0", "steps": [{"command": "PosHome", "args": {}}]}
    # numbered as the model saw the program before its first edit: "1" is still the Debug step
    wait = {"after": "1", "steps": [{"command": "Wait", "args": {"second": 2}}]}
    fake = _FakeClient([_tool_turn("add_steps", home), _tool_turn("add_steps", wait), _text_turn("홈 이동과 2초 대기를 넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.current_tree = [{"command": "Debug", "args": {"option": "LOG", "log_content": "x"}}, {"command": "Debug", "args": {"option": "LOG", "log_content": "y"}}]
    reply = chat.send(CFG, "처음에 홈으로 가고 끝나면 2초 대기", lambda t: None, lambda d: None)
    steps = (chat.draft or {})["steps"]
    assert [(s["command"], s["args"].get("log_content")) for s in steps] == [("PosHome", None), ("Debug", "x"), ("Wait", None), ("Debug", "y")]
    assert reply == "홈 이동과 2초 대기를 넣었습니다."


def test_quiet_after_edit_gets_a_summary(monkeypatch):
    fake = _FakeClient([_tool_turn("program", {"steps": [{"command": "Wait", "args": {"second": 1}}]}), _text_turn(""), _text_turn("대기를 넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    assert chat.send(CFG, "hi", lambda t: None, lambda d: None) == "대기를 넣었습니다."
    # the same system and tools as the turn's calls, the ask as a message: the history before it reads from the cache
    assert fake.last_kwargs["tools"] and fake.last_kwargs["system"][0]["text"] == chat.system_prompt()
    assert str(chat.messages[-2]["content"]).startswith("(The program tool call was accepted")  # the ask, then the reply
    assert chat.usage["calls"] == 3


def test_saved_program_names_are_in_the_system_prompt():
    chat = ai.Chat(lambda: {})
    chat.program_names = ["pick-demo", "awdadw"]
    assert "pick-demo, awdadw" in chat.system_prompt()


def test_reply_is_the_final_message_not_text_before_tool_calls(monkeypatch):
    first = _Stream([_Block(type="text", text="좌표를 알려 주세요.")], _Block(content=[_Block(type="text", text="좌표를 알려 주세요."), _Block(type="tool_use", id="t1", name="describe_command", input={"commands": ["MoveL"]})], stop_reason="tool_use"))
    fake = _FakeClient([first, _text_turn("이동할 직선 좌표를 알려 주세요.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.catalog = program.Catalog([{"command": "MoveL"}])
    assert chat.send(CFG, "직선 이동", lambda t: None, lambda d: None) == "이동할 직선 좌표를 알려 주세요."


def test_ask_to_move_robot_ends_the_turn_with_a_button_question(monkeypatch):
    fake = _FakeClient([_tool_turn("ask_to_move_robot", {"message": "로봇을 놓을 위치로 옮겨 주세요."})])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    reply = chat.send(CFG, "위치는 알아서", lambda t: None, lambda d: None)
    assert reply == "로봇을 놓을 위치로 옮겨 주세요."
    assert chat.transcript[-1].get("ask_pose") is True
    assert [m["role"] for m in chat.messages] == ["user", "assistant", "user", "assistant"]


def test_failed_turn_stays_on_screen_but_not_in_model_history():
    chat = ai.Chat(lambda: {})

    def boom(*_):
        raise RuntimeError("down")

    chat._send = boom  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        chat.send({}, "2초 대기 넣어줘", lambda _: None, lambda _: None)
    assert [t["role"] for t in chat.transcript] == ["user", "assistant"]
    assert chat.transcript[0]["text"] == "2초 대기 넣어줘" and chat.transcript[1]["error"] is True
    assert chat.messages == []


def test_live_defaults_are_asked_only_for_used_commands_once_per_turn():
    chat = ai.Chat(lambda: {})
    chat.catalog = program.Catalog([
        {"command": "Point", "defaultData": None, "rules": {"hasFactoryDataFn": True}},
        {"command": "Gripper", "defaultData": None, "rules": {"hasFactoryDataFn": True}},
        {"command": "Wait", "defaultData": {"args": {"time": 1}}, "rules": {}},
    ])
    asked: list = []
    chat.defaults_reader = lambda cmds: (asked.append(cmds), {"Point": {"funcName": "f", "args": {"tar_values": [0] * 7}}})[1]
    chat._fill_defaults(["Wait", "Point", "Point"])
    chat._fill_defaults(["Point", "Wait"])
    assert asked == [["Point"]]
    assert chat.catalog.describe("Point")["default_args"] == {"tar_values": [0] * 7}
    chat._fill_defaults(["Gripper"])
    chat._fill_defaults(["Gripper"])  # the host had none: not asked again this turn
    assert asked == [["Point"], ["Gripper"]]


@pytest.mark.parametrize("base_url, cached", [("", True), ("http://127.0.0.1:11434", False)])
def test_prompt_caching_only_on_anthropic_api(monkeypatch, base_url, cached):
    fake = _FakeClient([_text_turn("hi")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    ai.Chat(lambda: {}).send({"anthropic_api_key": "k", "anthropic_base_url": base_url, "model": "m"}, "hi", lambda _: None, lambda _: None)
    assert ("cache_control" in fake.last_kwargs) is cached
    assert ("cache_control" in fake.last_kwargs["system"][0]) is cached


def test_changed_system_prompt_drops_earlier_thinking(monkeypatch):
    fake = _FakeClient([_text_turn("a"), _text_turn("b")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    cfg = {"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}
    chat = ai.Chat(lambda: {})
    chat.send(cfg, "one", lambda _: None, lambda _: None)
    state = chat.export_state()
    state["messages"][1]["content"].insert(0, {"type": "thinking", "thinking": "", "signature": "s"})
    again = ai.Chat(lambda: {})
    again.load_state(state)
    again.program_names = ["new program"]  # saved since the last message: the system prompt differs
    again.send(cfg, "two", lambda _: None, lambda _: None)
    sent = fake.last_kwargs["messages"]
    assert not any(isinstance(m["content"], list) and any(getattr(b, "type", None) == "thinking" or (isinstance(b, dict) and b.get("type") == "thinking") for b in m["content"]) for m in sent)


def test_reach_planner_is_offered_to_any_robot_with_an_arm_and_speaks_of_that_robot():
    chat = ai.Chat(lambda: {})
    offered = lambda: next((t for t in chat.tools() if t["name"] == "plan_reach"), None)  # noqa: E731
    assert offered() is None  # no robot yet
    chat.robot = testdata.robot("rby2c")
    assert offered() is None  # no model loader (the robot's URDF cannot be had)
    def broken(robot):
        raise OSError("assets server down")
    chat.model_loader = broken
    assert offered() is None
    chat.model_loader = lambda robot: None  # an AMR: nothing to plan
    assert offered() is None

    chat.model_loader = testdata.model_for
    rby, text = offered(), offered()["description"]
    target = rby["input_schema"]["properties"]["targets"]["items"]
    assert target["properties"]["arm"]["enum"] == ["right", "left"] and target["required"] == ["arm", "pos_mm"] and "inward" in target["properties"]["approach"]["enum"]
    assert set(rby["input_schema"]["properties"]) == {"targets", "move_base", "hold"}
    assert "hold {torso: [lift mm, yaw deg, pitch deg]}" in text and "the AMR, the torso and the arms" in text and "above the head" in text
    # the arm's measures are worked out from the URDF and the controller ranges, not written into the prompt
    assert "shoulder to elbow 425 mm, elbow to TCP 463 mm" in text and "bends 125° at most" in text and "about 420 mm nor farther than about 880 mm" in text and "500-750 mm" in text
    assert "use x 450, z 1100, width 150 and move_base false" in text and "+(width/2 + gripper_mm) for the left arm and -(width/2 + gripper_mm) for the right" in text
    assert "RBY2" not in text and offered() is rby  # the same object every call: the prompt cache key does not move

    chat.robot = testdata.robot("rby1a")  # another two-armed robot: its own torso joints, no base, the same words
    text = offered()["description"]
    assert "hold {torso: [roll 1 deg, pitch 1 deg, pitch 2 deg, pitch 3 deg, roll 2 deg, yaw deg]}" in text and "the torso and the arms" in text
    assert "AMR" not in text and "Lift" not in text and offered()["input_schema"]["properties"]["targets"]["items"]["properties"]["arm"]["enum"] == ["right", "left"]
    assert "then 2 more it keeps at 0" in text and "shoulder to elbow 278 mm, elbow to TCP 383 mm" in text and "bends 150° at most" in text

    chat.robot = testdata.robot("rb5_850e_7axis")
    one, text = offered(), offered()["description"]
    target = one["input_schema"]["properties"]["targets"]["items"]
    assert target["properties"]["arm"]["enum"] == ["C500920"] and target["required"] == ["pos_mm"] and "inward" not in target["properties"]["approach"]["enum"]
    assert set(one["input_schema"]["properties"]) == {"targets"}
    for absent in ("torso", "AMR", "hold", "head", "handover", "Handover", "both arms", "carriers", "Sync"):
        assert absent not in text, absent
    assert "This robot has one arm" in text and "collision shapes are not loaded" in text and "MoveJ to approach_joints, MoveL to tcp" in text


def test_plan_reach_reads_what_only_the_controller_knows_off_the_arm(monkeypatch):
    """The arm's cartesian frame and the joint behind a pose's 7th value both come from one reading of its current pose."""
    reading = {"C500880": {"joint_deg": [-3.99, -35.46, 4.22, -100.97, -6.32, 47.33, 23.79], "cartesian": [492.9, -350.08, -343.89, -20.51, -45.27, 48.68, 4.22]}}
    asked = []
    def pose(component=None):
        asked.append(component)
        if component not in reading:
            raise TimeoutError("No reply before timeout=3.0")
        return reading[component]
    call = {"targets": [{"arm": "right", "pos_mm": [600, -300, 900]}], "move_base": False}
    held = {"targets": [{"arm": "right", "pos_mm": [500, -300, 1100]}], "hold": {"torso": [100, 0, 0]}}
    fake = _FakeClient([_tool_turn("plan_reach", call), _tool_turn("plan_reach", held), _text_turn("닿습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(pose)
    chat.robot = testdata.robot("rby2c")
    model = testdata.load("rby2c")  # nothing read yet
    chat.model_loader = lambda robot: model
    chat.tool_reader = lambda component: None  # the flange is the TCP
    assert chat.send(CFG, "오른팔로 앞 60cm 오른쪽 30cm 높이 90cm", lambda t: None, lambda d: None) == "닿습니다."
    first, second = (json.loads(chat.messages[i]["content"][0]["content"]) for i in (2, 4))
    assert first["reachable"] and len(first["arms"][0]["tcp"]) == 7 and first["arms"][0]["tcp"][6] == first["arms"][0]["joints"][2]
    assert first["carriers"]["torso"]["component"] == "C502880" and len(first["carriers"]["torso"]["joints"]) == 5
    assert second["carriers"]["torso"]["joints"][:3] == [100, 0, 0]
    # a reading taken on another day gives the same frame as the recorded ones (706.33 mm above the torso pitch link)
    assert numpy.allclose(model.frames["right"], testdata.rby2().frames["right"], atol=1e-3)
    assert "right" in model.frames and "left" not in model.frames and asked == ["C500880"]  # read once; the arm the plan does not move is not asked


def test_system_prompt_changing_mid_turn_drops_the_thinking_made_under_it(monkeypatch):
    """A tool call changes what the prompt shows (here the saved programs): the next call must not replay that thinking."""
    think = _Block(type="thinking", thinking="", signature="s")
    call = _Block(type="tool_use", id="t1", name="list_programs", input={})
    fake = _FakeClient([_Stream([], _Block(content=[think, call], stop_reason="tool_use")), _text_turn("ok")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.programs_loader = lambda: {"saved meanwhile": ""}
    chat.send({"anthropic_api_key": "k", "anthropic_base_url": "", "model": "m"}, "hi", lambda _: None, lambda _: None)
    sent = fake.last_kwargs["messages"]
    assert "saved meanwhile" in fake.last_kwargs["system"][0]["text"]
    assert not any(isinstance(m["content"], list) and any(isinstance(b, dict) and b.get("type") == "thinking" for b in m["content"]) for m in sent)
    assert any(isinstance(m["content"], list) and any(isinstance(b, dict) and b.get("type") == "tool_use" for b in m["content"]) for m in sent)


def test_status_follows_the_turn(monkeypatch):
    """The panel is told what the turn is doing: writing a tool call while it streams, running it, reworking after a failure."""
    bad = {"name": "p", "steps": [{"type": "wait"}]}
    good = {"steps": [{"command": "Wait", "args": {"second": 1}}]}
    writing = _Block(type="content_block_start", content_block=_Block(type="tool_use", name="program"))
    first = _Stream([writing], _Block(content=[_Block(type="tool_use", id="t1", name="program", input=bad)], stop_reason="tool_use"))
    second = _Stream([writing], _Block(content=[_Block(type="tool_use", id="t2", name="program", input=good)], stop_reason="tool_use"))
    chat = _chat(monkeypatch, [first, second, _text_turn(""), _text_turn("넣었습니다.")])
    seen = []
    chat.on_status = seen.append
    assert chat.send(CFG, "hi", lambda t: None, lambda d: None) == "넣었습니다."
    assert [s["step"] for s in seen] == ["think", "write", "check", "fix", "write", "check", "next", "explain"]


def test_changed_tools_drop_earlier_thinking(monkeypatch):
    """A new build changed a tool's description: the stored thinking is bound to the old tools list."""
    fake = _FakeClient([_text_turn("a"), _text_turn("b")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.send(CFG, "one", lambda _: None, lambda _: None)
    state = chat.export_state()
    state["messages"][1]["content"].insert(0, {"type": "thinking", "thinking": "", "signature": "s"})
    again = ai.Chat(lambda: {})
    again.load_state(state)
    monkeypatch.setattr(ai, "TOOLS", [{**t, "description": str(t.get("description")) + " (new)"} if i == 0 else t for i, t in enumerate(ai.TOOLS)])
    again.send(CFG, "two", lambda _: None, lambda _: None)
    sent = fake.last_kwargs["messages"]
    assert not any(isinstance(m["content"], list) and any(isinstance(b, dict) and b.get("type") == "thinking" for b in m["content"]) for m in sent)


def test_a_tool_that_cannot_be_read_does_not_fail_the_turn(monkeypatch):
    """The robot did not answer the tool query: the program is still checked (without the tool box) and goes in."""
    good = {"steps": [{"command": "Task", "component": "C500880", "children": [{"command": "Wait", "args": {"second": 1}}]},
                      {"command": "Task", "component": "C501880", "children": []}, {"command": "Task", "component": "C502880", "children": []}]}
    chat = _chat(monkeypatch, [_tool_turn("program", good), _text_turn("넣었습니다.")])
    chat.robot = {"robot_model": "RBY2", "components": {"C500880": {"axes": 7}, "C501880": {"axes": 7}, "C502880": {"axes": 5}}}
    def no_reply(component):
        raise RuntimeError("[state_core] No reply before timeout=3.0")
    chat.tool_reader = no_reply
    assert chat.send(CFG, "hi", lambda t: None, lambda d: None) == "넣었습니다."
    assert chat.draft and chat.dryruns[-1]["ok"]


def test_spoken_readings_go_to_the_model_not_the_transcript(monkeypatch):
    fake = _FakeClient([_text_turn("네")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.send(CFG, "오른팔 들어", lambda _: None, lambda _: None, spoken=["오른팔 들어", "오른 발 들어"])
    sent = fake.last_kwargs["messages"][0]["content"]
    assert sent.startswith("오른팔 들어\n\n[Said aloud") and "오른 발 들어" in sent and "오른팔 들어\", \"" not in sent
    assert chat.transcript[0]["text"] == "오른팔 들어"


def test_cancel_stops_the_turn_and_rolls_it_back(monkeypatch):
    """Stop pressed while the model was answering: no further call, the history as before, a plain note in the transcript."""
    seen: list = []
    class _Live(_Stream):
        def __iter__(self):
            chat.cancel.set()  # the operator presses stop mid-stream
            return iter(self._events)
    fake = _FakeClient([_Live([_Block(type="text", text="만들")], _Block(content=[_Block(type="text", text="만들")], stop_reason="end_turn")), _text_turn("never")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    with pytest.raises(ai.Cancelled):
        chat.send(CFG, "하트", seen.append, lambda _: None)
    assert chat.messages == [] and len(fake._turns) == 1
    assert chat.transcript[-1] == {**chat.transcript[-1], "text": "요청을 취소했어요.", "error": False}



def test_fast_mode_falls_back_to_standard_speed_on_its_rate_limit():
    class Busy(anthropic.RateLimitError):
        def __init__(self):
            Exception.__init__(self, "busy")  # the SDK's own constructor wants a response

    class Manager:
        def __init__(self, params):
            self.params = params
        def __enter__(self):
            return self.params
        def __exit__(self, *exc):
            return None

    calls = []
    class Client:
        class messages:
            @staticmethod
            def stream(**params):
                calls.append(dict(params))
                if params.get("speed") == "fast":
                    raise Busy()
                return Manager(params)

    with ai._stream(Client(), model="m", speed="fast") as got:
        assert "speed" not in got
    assert [c.get("speed") for c in calls] == ["fast", None]

    class BusyClient:
        class messages:
            @staticmethod
            def stream(**params):
                raise Busy()
    with pytest.raises(anthropic.RateLimitError):
        with ai._stream(BusyClient(), model="m"):
            pass


def test_a_model_that_cannot_turn_thinking_off_is_asked_without_it(monkeypatch):
    """31 Dec 2026: with a base URL set, claude-opus-5-5 answered every request 400 '"thinking.type.disabled" is not supported for this model'."""
    class Refused(anthropic.BadRequestError):
        def __init__(self, text):
            Exception.__init__(self, text)  # the SDK's own constructor wants a response

    class Manager:
        def __init__(self, params):
            self.params = params
        def __enter__(self):
            return self.params
        def __exit__(self, *exc):
            return None

    calls = []

    class Client:
        class messages:
            @staticmethod
            def stream(**params):
                calls.append(params)
                if "thinking" in params:
                    raise Refused('"thinking.type.disabled" is not supported for this model.')
                if params.get("max_tokens") == 0:
                    raise Refused("max_tokens: must be at least 1")
                return Manager(params)

    monkeypatch.setattr(ai, "_THINKS_ANYWAY", set())
    cfg = {"anthropic_base_url": "http://proxy", "thinking": "off", "model": "m"}
    assert ai._thinking_off(cfg) == {"thinking": {"type": "disabled"}} and ai._thinking_off({**cfg, "anthropic_base_url": ""}) == {}
    with ai._stream(Client(), model="m", **ai._thinking_off(cfg)) as got:
        assert "thinking" not in got
    assert len(calls) == 2 and ai._thinking_off(cfg) == {}  # remembered: the next call does not ask that way
    assert ai._thinking_off({**cfg, "model": "local"}) == {"thinking": {"type": "disabled"}}  # another model still has it off
    with pytest.raises(anthropic.BadRequestError):  # any other 400 is the operator's to see
        with ai._stream(Client(), model="m", max_tokens=0):
            pass


def test_redundancy_index_is_the_joint_the_controller_reports_as_the_seventh_value():
    assert ai.redundancy_index({"joint_deg": [-3.99, -35.46, 4.22, -100.97, -6.32, 47.33, 23.79], "cartesian": [492.9, -350.1, -343.9, -20.5, -45.3, 48.7, 4.22]}) == 2
    assert ai.redundancy_index({"joint_deg": [0.0] * 7, "cartesian": [20, -260, -888, 0, 0, 10, 0]}) is None  # every joint 0: ambiguous
    assert ai.redundancy_index({"joint_deg": [1, 2, 3, 4, 5, 6], "cartesian": [0, 0, 0, 0, 0, 0, 0]}) is None  # a 6-axis arm


def test_edit_result_shows_labels_and_new_steps_get_one(monkeypatch):
    """IMG_5962: after remove_steps the model was told to use the `at` shown — but the result showed none, so it guessed a stale one."""
    rm = {"at": ["1"]}
    add = {"after": "2", "steps": [{"command": "Wait", "args": {"second": 2}}]}
    fake = _FakeClient([_tool_turn("remove_steps", rm), _tool_turn("add_steps", add), _text_turn("지우고 대기를 넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.current_tree = [{"command": "Debug", "args": {"option": "LOG", "log_content": "x"}}, {"command": "Debug", "args": {"option": "LOG", "log_content": "y"}}]
    assert chat.send(CFG, "첫 로그 지우고 끝에 2초 대기", lambda t: None, lambda d: None) == "지우고 대기를 넣었습니다."
    after_rm = str(chat.messages[2]["content"][0]["content"])
    assert after_rm.endswith("- [2] Debug (y)")  # "1" is gone, "2" keeps its label
    after_add = str(chat.messages[4]["content"][0]["content"])
    assert after_add.endswith("- [2] Debug (y)\n- [3] Wait (2s)")  # the new step can be addressed next call


def test_a_failed_batch_counts_once(monkeypatch):
    """Three add_steps in one reply with a bad `after` killed the turn at once: one batch, one failure, the model gets to fix it."""
    bad = {"after": "2.1.5", "steps": [{"command": "Wait", "args": {"second": 1}}]}
    batch = _Stream([], _Block(content=[_Block(type="tool_use", id=f"t{i}", name="add_steps", input=bad) for i in range(3)], stop_reason="tool_use"))
    fake = _FakeClient([batch, _tool_turn("add_steps", {"steps": [{"command": "Wait", "args": {"second": 1}}]}), _text_turn("넣었습니다.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda: {})
    chat.current_tree = [{"command": "Debug", "args": {"option": "LOG", "log_content": "x"}}]
    assert chat.send(CFG, "대기 넣어", lambda t: None, lambda d: None) == "넣었습니다."
    errors = [r for r in chat.messages[2]["content"] if r.get("is_error")]
    assert len(errors) == 3 and str(errors[0]["content"]).endswith("\n- [1] Debug")  # the error names the labels that do exist


def test_an_amr_goal_is_checked_against_its_map_and_gets_the_id_the_page_reads(monkeypatch):
    """17 Nov 2026: Goal steps came out with a name only (goal_id None), which the Program page's Goal form does not read."""
    answers = json.loads((Path(__file__).parent / "eval" / "fixtures" / "amr_map.json").read_text())
    robot = json.loads((Path(__file__).parent / "eval" / "fixtures" / "robot_amr.json").read_text())
    wrong = {"steps": [{"command": "Goal", "args": {"goal_name": "주차장"}}]}
    right = {"steps": [{"command": "Goal", "args": {"goal_name": "라인a"}}]}
    fake = _FakeClient([_tool_turn("program", wrong), _tool_turn("program", right), _tool_turn("get_current_pose", {}), _text_turn("라인 A로 가요.")])
    monkeypatch.setattr(ai.anthropic, "Anthropic", lambda api_key, base_url=None: fake)
    chat = ai.Chat(lambda c=None: {})
    chat.robot = robot
    chat.amr_sites = amr.sites(robot, lambda path: answers[path.split("&")[0]])
    assert "Its goals (name (x m, y m, heading)): 충전소 (1.2, -0.5, 90.0°), 라인 A (6.0, 2.0, 0.0°)" in chat.system_prompt()
    assert chat.send(CFG, "라인A로 가", lambda t: None, lambda d: None) == "라인 A로 가요."
    first = str(chat.messages[2]["content"][0]["content"])
    assert "'주차장' is not a goal on map 'office'" in first and "라인 A" in first
    goal = chat.draft["steps"][0]
    assert goal["args"]["goal_id"] == '"N_LA"' and goal["args"]["goal_name"] == "라인 A" and 'Goal Id: "N_LA"' in goal["summary"]
    assert json.loads(chat.messages[6]["content"][0]["content"]) == {"map": "office", "x": 1.2, "y": -0.5, "rz": 90.0, "at": "충전소"}
