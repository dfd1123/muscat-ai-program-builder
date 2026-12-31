import pytest

import program

CATALOG = program.Catalog([
    {"command": "MoveJ", "source": "manipulate", "defaultData": {"args": {"robot_model": "", "move_type": "J"}},
     "rules": {"requireChildren": True, "allowChildren": ["Point"]}},
    {"command": "Point", "source": "manipulate", "defaultData": None,
     "rules": {"requireParent": True, "allowParents": ["MoveJ", "MoveL"]}},
    {"command": "Wait", "source": "common", "defaultData": {"args": {"second": 1}}, "rules": {}},
    {"command": "Repeat", "source": "common", "defaultData": {"args": {"count": 1}}, "rules": {"requireChildren": True}},
])

SAMPLE = [
    {"command": "MoveJ", "children": [{"command": "Point", "args": {"tar_values": [0, 0, 90, 0, 90, 0]}}]},
    {"command": "Repeat", "args": {"count": 3}, "children": [{"command": "Wait", "args": {"second": 1.5}, "summary": "1.5s"}]},
]


def test_tree_and_point_defaults():
    tree = program.to_tree(SAMPLE, CATALOG)
    assert [n["command"] for n in tree] == ["MoveJ", "Repeat"]
    point = tree[0]["children"][0]
    assert point["args"]["tar_values"] == [0, 0, 90, 0, 90, 0, 0]
    assert point["args"]["tar_frame"] == -1 and point["args"]["robot_model"] == "$parent.robot_model"
    assert point["summary"].startswith("Absolute, 0.000")
    assert tree[1]["children"][0]["summary"] == "1.5s"
    assert tree[1]["summary"] == "3 Times"
    assert program.to_tree([{"command": "Wait", "args": {"second": 3}}])[0]["summary"] == "3s"
    assert program.to_tree([{"command": "Repeat", "args": {"count": -1}, "children": [{"command": "Wait"}]}])[0]["summary"] == "Infinity"
    rel = program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"input_method": 1, "tar_frame_reference_point": "P1", "tar_values": [0, 0, 0, 0, 0, 0]}}]}])
    assert rel[0]["children"][0]["summary"].startswith("Relative (P1), 0.000") and len(rel[0]["children"][0]["args"]["tar_values"]) == 7


def test_point_frame_follows_parent_and_explicit_frame_wins():
    tree = program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": [1, 2, 3, 4, 5, 6]}}]}])
    assert tree[0]["children"][0]["args"]["tar_frame"] == 0
    assert tree[0]["children"][0]["args"]["tar_values"] == [1, 2, 3, 4, 5, 6, 0]
    tree = program.to_tree([{"command": "MoveJ", "children": [{"command": "Point", "args": {"tar_values": [1, 2, 3, 4, 5, 6], "tar_frame": 0}}]}])
    assert tree[0]["children"][0]["args"]["tar_frame"] == 0


@pytest.mark.parametrize(
    "bad",
    [
        {"command": "Teleport"},
        {"command": "MoveJ"},
        {"command": "MoveJ", "children": [{"command": "Wait"}]},
        {"command": "Point", "args": {"tar_values": [1, 2, 3, 4, 5, 6]}},
        {"command": "MoveJ", "children": [{"command": "Point", "args": {"tar_values": [1, 2]}}]},
        {"command": "MoveJ", "children": [{"command": "Point", "args": {"tar_values": [True, 0, 0, 0, 0, 0]}}]},
        {"command": "Repeat", "args": {"count": 2}},
        {"command": "Wait", "args": "fast"},
        {"command": "Wait", "children": "x"},
        {"args": {}},
        5,
    ],
)
def test_invalid_nodes_raise(bad):
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([bad], CATALOG)


def test_joint_point_axis_count():
    axes = {"C500920": 7}
    seven = [0, 0, 90, 0, 90, 0, 0]
    tree = program.to_tree([{"command": "MoveJ", "args": {"robot_model": "C500920"}, "children": [{"command": "Point", "args": {"tar_values": seven}}]}], None, axes)
    assert tree[0]["children"][0]["args"]["tar_values"] == seven
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveJ", "children": [{"command": "Point", "args": {"tar_values": [0, 0, 90, 0, 90, 0]}}]}], None, axes)
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": [1, 2, 3]}}]}], None, axes)
    assert program.axes_map({"components": {"C500920": {"axes": 7}, "QD": {"axes": 0}}}) == {"C500920": 7, "QD": 0}


def test_relative_points_follow_move_type_and_absolute_drops_reference():
    rel = {"command": "Point", "args": {"input_method": 1, "tar_frame_reference_point": "P1", "tar_frame": 0, "tar_values": [0, 0, 50, 0, 0, 0, 0]}}
    tree = program.to_tree([{"command": "MoveJ", "children": [rel]}, {"command": "MoveL", "children": [rel]}])
    assert all(t["children"][0]["args"]["tar_frame_reference_point"] == "P1" for t in tree)
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveJB", "children": [rel]}])
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveJ", "children": [{"command": "Point", "args": {"input_method": 1, "tar_values": [0, 0, 0, 0, 0, 0, 0]}}]}])
    absolute = program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"input_method": 0, "tar_frame_reference_point": "P1", "tar_values": [1, 2, 3, 4, 5, 6]}}]}])
    assert "tar_frame_reference_point" not in absolute[0]["children"][0]["args"]


def test_pin_array_references_in_tar_values():
    refs = [f"P1[{i}]" for i in range(7)]
    tree = program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": refs}}]}], None, {"R": 7})
    pt = tree[0]["children"][0]
    assert pt["args"]["tar_values"] == refs and pt["args"]["tar_frame"] == 0 and pt["args"]["input_method"] == 0
    assert pt["summary"] == "Absolute, " + ", ".join(refs)
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": ["P1[0]+1", 0, 0, 0, 0, 0]}}]}])


def test_without_catalog_any_command_passes():
    tree = program.to_tree([{"command": "Anything", "args": {"x": 1}}])
    assert tree[0]["args"] == {"x": 1}


def test_empty_program_clears():
    assert program.to_tree([]) == []
    with pytest.raises(program.ProgramValidationError):
        program.to_tree("nope")




def test_preview_and_summary():
    tree = program.to_tree(SAMPLE, CATALOG)
    lines = program.preview_lines(tree)
    assert lines[0] == "MoveJ" and lines[1].startswith("  Point  Absolute")
    assert "Repeat" in CATALOG.summary() and "needs children ['Point']" in CATALOG.summary()


def test_describe_returns_defaults_rules_and_sdk_hint():
    cat = program.Catalog(
        [{"command": "Wait", "title": "대기", "defaultData": {"method": "Wait", "funcName": "rb_program_sdk.wait", "args": {"second": 1}}, "sdk": {"funcName": "rb_program_sdk.wait"}, "rules": {"requireChildren": False}}],
        {"rb_program_sdk.wait": "rb_program_sdk.wait(second: float)"},
    )
    d = cat.describe("Wait")
    assert d["default_args"] == {"second": 1} and d["sdk_function"].startswith("rb_program_sdk.wait(second")
    assert d["rules"] == {} and "args" not in (d["default_step"] or {})
    with pytest.raises(KeyError):
        cat.describe("Nope")


def test_subtask_resolves_saved_program_path():
    progs = {"pick-demo": "/app/data/common/scripts/C500920/C500920_pick-demo.py"}
    tree = program.to_tree([{"command": "Repeat", "args": {"count": 3}, "children": [{"command": "SubTask", "args": {"x": 1}, "sub_task": {"program": "pick-demo", "mode": "INSERT"}}]}], None, None, progs)
    sub = tree[0]["children"][0]
    assert sub["fields"] == {"subTaskType": "INSERT", "subTaskScriptPath": progs["pick-demo"]}
    assert sub["args"] == {} and sub["summary"] == "Task: pick-demo, Type: Load"
    in_args = program.to_tree([{"command": "SubTask", "args": {"sub_task": {"program": "pick-demo", "mode": "CHANGE"}}}], None, None, progs)
    assert in_args[0]["fields"]["subTaskType"] == "CHANGE" and in_args[0]["args"] == {}
    for bad in ({"program": "nope", "mode": "INSERT"}, {"program": "pick-demo", "mode": "COPY"}, None):
        with pytest.raises(program.ProgramValidationError):
            program.to_tree([{"command": "SubTask", "sub_task": bad}], None, None, progs)


def test_list_programs_excludes_current(monkeypatch):
    calls = {"/common/programs": {"programs": [{"programId": "A", "name": "cur", "robotModel": "R"}, {"programId": "B", "name": "other", "robotModel": "R"}, {"programId": "C", "name": "x", "robotModel": "Q"}]},
             "/common/program/main-tasks/B": {"tasks": [{"robotModel": "R", "scriptPath": "/s/R", "scriptName": "R_other", "extension": "py"}]}}
    monkeypatch.setattr(program, "_request", lambda base, tok, method, path, body=None: calls[path])
    assert program.list_programs("u", "", "R", "A") == {"other": "/s/R/R_other.py"}
    cat = program.Catalog([{"command": "SubTask", "label": "program.button.subTask", "title": "Sub Task", "titles": ["서브루틴", "Sub Task"]}])
    assert '"서브루틴"/"Sub Task"' in cat.summary()


def test_undeclared_pin_references():
    tree = program.to_tree([
        {"command": "PinPoint", "args": {"variable_name": {"name": "P1", "type": "array"}}},
        {"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": [f"P1[{i}]" for i in range(7)]}}]},
        {"command": "MoveL", "children": [{"command": "Point", "args": {"tar_values": [f"P2[{i}]" for i in range(7)]}}]},
    ])
    assert program.undeclared_refs(tree) == ["P2"]


def test_pin_declaration_gets_its_variable_name_and_seven_values():
    tree = program.to_tree([{"command": "PinPoint", "args": {"variable_name": {"name": "P1", "type": "array"}, "pin_type": "POINT", "target": {"tar_frame": 0, "tar_unit": 0, "tar_values": [300, 0, 400, 180, 0, 0]}}}])
    pin = tree[0]
    assert pin["fields"]["name"] == "P1" and pin["args"]["target"]["tar_values"] == [300, 0, 400, 180, 0, 0, 0]
    assert pin["summary"].startswith("Absolute , 300.000")


def test_funcname_comes_from_resolved_catalog_defaults():
    cat = program.Catalog([{"command": "PinPoint", "defaultData": {"method": "PinPoint", "funcName": "rb_manipulate_sdk.program.set_pin_point_or_joint", "args": {}}}])
    tree = program.to_tree([{"command": "PinPoint", "args": {"variable_name": {"name": "P1", "type": "array"}, "target": {"tar_frame": 0, "tar_unit": 0, "tar_values": [1, 2, 3, 4, 5, 6]}}}], cat)
    assert tree[0]["fields"]["funcName"] == "rb_manipulate_sdk.program.set_pin_point_or_joint"


def test_variables_entries_are_validated():
    ok = program.to_tree([{"command": "Variables", "args": {"variables": [{"type": "NUMERIC", "name": "cnt", "init_value": 0}]}}])
    assert ok[0]["args"]["variables"][0]["name"] == "cnt"
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "Variables", "args": {"variables": [{"name": "cnt", "type": "INTEGER", "value": 0}]}}])


def test_pattern_normalizes_refs_and_checks_corners():
    refs = lambda n: [f"{n}[{i}]" for i in range(7)]
    node = {"command": "Pattern", "args": {"type": 1, "anchor_pnt": refs("P1"), "corner_pnts": [refs("C1"), "C2", "C3", "C4"]},
            "children": [{"command": "Wait", "args": {"sec": 1}}]}
    out = program.to_tree([node])[0]
    assert out["args"]["anchor_pnt"] == "P1"
    assert out["args"]["corner_pnts"] == ["C1", "C2", "C3", "C4"]
    assert out["summary"] == "ID 0, Plane (X-Y)"
    node["args"]["corner_pnts"] = ["C1", "C3"]
    with pytest.raises(program.ProgramValidationError, match="exactly 4"):
        program.to_tree([node])


def test_thread_must_be_top_level_and_bans_motion():
    cat = program.Catalog([
        {"command": "Thread", "rules": {"requireChildren": True, "notAllowChildren": ["MoveL", "Thread"]}},
        {"command": "Repeat", "rules": {"requireChildren": True}},
        {"command": "MoveL", "rules": {}},
        {"command": "Wait", "rules": {}},
        {"command": "Alarm", "rules": {}},
    ])
    ok = {"command": "Thread", "children": [{"command": "Repeat", "args": {"count": -1}, "children": [{"command": "Wait"}, {"command": "Alarm"}]}]}
    assert program.to_tree([ok], cat)[0]["command"] == "Thread"
    bad = {"command": "Thread", "children": [{"command": "Repeat", "args": {"count": 1}, "children": [{"command": "MoveL"}]}]}
    with pytest.raises(program.ProgramValidationError, match="not allowed"):
        program.to_tree([bad], cat)
    with pytest.raises(program.ProgramValidationError, match="top-level"):
        program.to_tree([{"command": "Repeat", "args": {"count": 1}, "children": [ok]}], cat)


def test_factory_defaults_are_sent():
    cat = program.Catalog([
        {"command": "Thread", "rules": {"requireChildren": True, "hasFactoryDataFn": True}, "defaultData": {"args": {"thread_type": "GENERAL", "disable_pause": False}}},
        {"command": "Debug", "rules": {}},
    ])
    out = program.to_tree([{"command": "Thread", "children": [{"command": "Debug"}]}], cat)[0]
    assert out["args"]["thread_type"] == "GENERAL"


def test_text_args_are_quoted_and_subtask_view():
    out = program.to_tree([{"command": "Debug", "args": {"option": "LOG", "log_content": '\\"RB_D_IN4 감지\\"'}}])[0]
    assert out["args"]["log_content"] == '"RB_D_IN4 감지"'
    out = program.to_tree([{"command": "Debug", "args": {"log_content": "RB_D_IN4 감지"}}])[0]
    assert out["args"]["log_content"] == '"RB_D_IN4 감지"'
    tree = [{"command": "SubTask", "fields": {"subTaskType": "INSERT", "subTaskScriptPath": "/s/a.py"}}]
    assert program.model_view(tree, {"a": "/s/a.py"})[0]["sub_task"] == {"program": "a", "mode": "INSERT"}


def test_keep_subtasks_fills_bare_resent_subtask():
    current = [{"command": "SubTask", "fields": {"subTaskType": "INSERT", "subTaskScriptPath": "/s/a.py"}}]
    steps = [{"command": "SubTask", "args": {}}]
    program.keep_subtasks(steps, current, {"a": "/s/a.py"})
    assert program.to_tree(steps, programs={"a": "/s/a.py"})[0]["fields"]["subTaskScriptPath"] == "/s/a.py"


def test_edit_step_merges_args_at_path():
    view = program.model_view([{"command": "Thread", "children": [{"command": "Condition", "args": {"condition": "A == 1"}, "summary": "A == 1"}]}], {})
    assert view[0]["children"][0]["at"] == "1.1"
    steps = program.edit_step(view, "1.1", {"condition": "B == 1"})
    assert steps[0]["children"][0]["args"]["condition"] == "B == 1" and "summary" not in steps[0]["children"][0]
    with pytest.raises(program.ProgramValidationError):
        program.edit_step(view, "2", {})


def test_repeat_while_clears_count_and_count_clears_while():
    out = program.to_tree([{"command": "Repeat", "args": {"count": 1, "while_cond": "cnt <= 10"}, "children": [{"command": "Wait"}]}])[0]
    assert out["args"]["count"] is None and out["summary"] == "While => cnt <= 10"
    out = program.to_tree([{"command": "Repeat", "args": {"count": 3}, "children": [{"command": "Wait"}]}])[0]
    assert out["args"] == {"count": 3, "while_cond": "", "do_while": ""}
    with pytest.raises(program.ProgramValidationError, match="count"):
        program.to_tree([{"command": "Repeat", "args": {}, "children": [{"command": "Wait"}]}])


def test_thread_condition_without_loop_rejected():
    cat = program.Catalog([{"command": "Thread", "rules": {"requireChildren": True}}, {"command": "Condition", "rules": {"requireChildren": True}}, {"command": "Wait", "rules": {}}])
    bad = {"command": "Thread", "children": [{"command": "Condition", "args": {"condition": "RB_D_IN4"}, "children": [{"command": "Wait"}]}]}
    with pytest.raises(program.ProgramValidationError, match="runs once"):
        program.to_tree([bad], cat)


def test_summary_lists_option_names_and_hints():
    cat = program.Catalog([{"command": "Gripper", "options": {"gripper_type": [{"value": 0, "name": "Dynamixel Motor"}, {"value": 1, "name": "DH AG Series"}]}}, {"command": "Script"}])
    text = cat.summary()
    assert "gripper_type options: Dynamixel Motor | DH AG Series" in text and "cnt = cnt + 1" in text


def test_merge_current_restores_dropped_args():
    view = program.model_view([{"command": "PinPoint", "args": {"variable_name": {"name": "P1", "type": "array"}, "target": {"tar_values": [1, 2, 3, 4, 5, 6, 7]}}}], {})
    steps = [{"command": "PinPoint", "at": "1", "args": {"target": {"tar_values": [1, 2, 3, 4, 5, 6, 7]}}}, {"command": "Wait", "at": "9", "args": {"second": 1}}]
    program.merge_current(steps, view)
    assert steps[0]["args"]["variable_name"]["name"] == "P1" and steps[1]["args"] == {"second": 1}


def test_numeric_strings_in_tar_values_become_numbers():
    node = {"command": "MoveL", "children": [{"command": "Point", "args": {"input_method": 0, "tar_frame": 0, "tar_values": ["300", "0", "400", "180", "0", "0", "0"]}}]}
    assert program.to_tree([node])[0]["children"][0]["args"]["tar_values"] == [300.0, 0.0, 400.0, 180.0, 0.0, 0.0, 0.0]


def test_event_thread_and_call_event():
    cat = program.Catalog([{"command": "Thread", "rules": {"requireChildren": True}}, {"command": "CallEvent"}, {"command": "Debug"}, {"command": "Condition", "rules": {"requireChildren": True}}])
    ev = {"command": "Thread", "args": {"thread_type": "EVENT_GENERAL"}, "children": [{"command": "Condition", "args": {"condition": "x"}, "children": [{"command": "Debug"}]}]}
    tree = program.to_tree([ev, {"command": "CallEvent", "args": {"index": 0}}], cat)
    assert tree[0]["fields"]["name"] == "program.options.thread.type.event" and tree[1]["summary"] == "Call: Ev Th 1"
    with pytest.raises(program.ProgramValidationError, match="event thread"):
        program.to_tree([{"command": "CallEvent", "args": {"index": 0}}], cat)
    with pytest.raises(program.ProgramValidationError, match="thread_type"):
        program.to_tree([{**ev, "args": {"thread_type": "EVENT"}}], cat)


def test_insert_and_remove_steps():
    view = program.model_view([{"command": "Wait", "args": {"second": 1}}, {"command": "Repeat", "args": {"count": 2}, "children": [{"command": "Wait", "args": {"second": 2}}]}], {})
    t = program.insert_steps(view, [{"command": "Debug"}])
    assert [n["command"] for n in t] == ["Wait", "Repeat", "Debug"]
    t = program.insert_steps(view, [{"command": "Debug"}], after="1")
    assert [n["command"] for n in t] == ["Wait", "Debug", "Repeat"]
    t = program.insert_steps(view, [{"command": "Debug"}], into="2")
    assert [n["command"] for n in t[1]["children"]] == ["Wait", "Debug"]
    t = program.remove_steps(view, ["2.1", "1"])
    assert [n["command"] for n in t] == ["Repeat"] and t[0].get("children") == []
    assert program.remove_steps(view, ["1", "2"]) == []


def test_six_pin_refs_get_the_seventh_ref_not_zero():
    node = {"command": "MoveL", "children": [{"command": "Point", "args": {"input_method": 0, "tar_frame": 0, "tar_values": [f"P1[{i}]" for i in range(6)]}}]}
    assert program.to_tree([node])[0]["children"][0]["args"]["tar_values"][6] == "P1[6]"
    node["children"][0]["args"]["tar_values"] = [1, 2, 3, 4, 5, 6]
    assert program.to_tree([node])[0]["children"][0]["args"]["tar_values"][6] == 0


def test_seven_values_with_zero_tail_use_pin_seventh():
    node = {"command": "MoveL", "children": [{"command": "Point", "args": {"input_method": 0, "tar_frame": 0, "tar_values": [*(f"P1[{i}]" for i in range(6)), "0"]}}]}
    assert program.to_tree([node])[0]["children"][0]["args"]["tar_values"][6] == "P1[6]"


def test_event_thread_rejects_infinite_loop_and_placeholders():
    cat = program.Catalog([{"command": "Thread", "rules": {"requireChildren": True}}, {"command": "Repeat", "rules": {"requireChildren": True}}, {"command": "Wait"}, {"command": "Debug"}])
    with pytest.raises(program.ProgramValidationError, match="once per CallEvent"):
        program.to_tree([{"command": "Thread", "args": {"thread_type": "EVENT_GENERAL"}, "children": [{"command": "Repeat", "args": {"count": -1}, "children": [{"command": "Debug"}]}]}], cat)
    with pytest.raises(program.ProgramValidationError, match="no real action"):
        program.to_tree([{"command": "Thread", "args": {"thread_type": "EVENT_GENERAL"}, "children": [{"command": "Wait", "args": {"second": 1}}]}], cat)
    assert program.to_tree([{"command": "Thread", "args": {"thread_type": "EVENT_GENERAL"}, "children": [{"command": "Debug"}]}], cat)


def test_edits_use_the_labels_the_model_saw():
    view = program.model_view([{"command": "Wait", "args": {"second": 1}}, {"command": "Wait", "args": {"second": 2}}, {"command": "Wait", "args": {"second": 3}}], {})
    t = program.remove_steps(view, ["1"])
    t = program.insert_steps(t, [{"command": "Debug"}], after="3")  # "3" still means the third original step
    assert [n.get("args", {}).get("second") or n["command"] for n in t] == [2, 3, "Debug"]


def test_add_steps_after_zero_prepends():
    view = program.model_view([{"command": "Wait", "args": {"second": 1}}], {})
    assert [n["command"] for n in program.insert_steps(view, [{"command": "Debug"}], after="0")] == ["Debug", "Wait"]


def test_sync_only_on_multi_component_robots():
    with pytest.raises(program.ProgramValidationError, match="only one"):
        program.to_tree([{"command": "Sync", "args": {"flag": "1"}}], axes_map={"rb10": 6})
    assert program.to_tree([{"command": "Sync", "args": {"flag": "1"}}], axes_map={"left_arm": 7, "right_arm": 7})[0]["command"] == "Sync"


def test_sync_flag_names_use_direct_mode():
    two = {"left_arm": 7, "right_arm": 7}
    named, numbered = program.to_tree([{"command": "Sync", "args": {"flag": "왼팔 완료"}}, {"command": "Sync", "args": {"flag": 2}}], axes_map=two)
    assert named["args"]["select_mode"] == "Direct" and named["args"]["flag"] == "왼팔 완료" and named["summary"] == "Flag => 왼팔 완료"
    assert numbered["args"]["select_mode"] == "Select" and numbered["args"]["flag"] == "2"


def test_joint_point_in_a_task_uses_that_components_axes():
    robot = {"components": {"arm": {"axes": 7, "be_service": "manipulate"}, "torso": {"axes": 5, "be_service": "manipulate"}}}
    move = {"command": "MoveJ", "args": {"robot_model": ""}, "children": [{"command": "Point", "args": {"tar_values": [0, 10, 20, 30, 40]}}]}
    tree = program.to_robot_tree([{"command": "Task", "component": "torso", "children": [move]}], None, robot)
    assert tree[0]["children"][0]["children"][0]["args"]["tar_values"] == [0, 10, 20, 30, 40, 0, 0]
    with pytest.raises(program.ProgramValidationError, match="exactly 7"):
        program.to_robot_tree([{"command": "Task", "component": "arm", "children": [move]}], None, robot)


def test_steps_in_a_task_run_on_that_component_not_the_robot_model():
    robot = {"robot_model": "RBY2", "components": {"C500880": {"axes": 7, "be_service": "manipulate"}, "C501880": {"axes": 7, "be_service": "manipulate"}}}
    move = {"command": "MoveL", "args": {"robot_model": "RBY2"}, "children": [{"command": "Point", "args": {"robot_model": "$parent.robot_model", "tar_values": [400, 0, 300, 180, 0, 90, 12.5]}}]}  # a 7-axis arm: the 7th is its redundancy joint
    tree = program.to_robot_tree([{"command": "Task", "component": "C500880", "children": [move]}], None, robot)
    assert tree[0]["children"][0]["args"]["robot_model"] == "C500880"
    assert tree[0]["children"][0]["children"][0]["args"]["robot_model"] == "$parent.robot_model"


def test_summaries_follow_the_program_page_forms_over_the_model():
    def one(command, args, summary="model text"):
        return program.to_tree([{"command": command, "args": args, "summary": summary}], axes_map={"a": 7, "b": 7})[0]["summary"]
    assert one("Wait", {"second": 1.5}) == "1.5s"
    assert one("PosHome", {"home_type": 0, "move_type": 0}) == "Move-J, Top-Level (Main) Project"
    assert one("Debug", {"option": "LOG", "log_content": '"start"'}) == "start"
    assert one("Alarm", {"option": "ALARM", "title": "check"}) == "Alarm - check"
    assert one("Variables", {"variables": [{"type": "NUMERIC", "name": "cnt", "init_value": 0}]}) == "NUMERIC: cnt=0"
    assert one("Timer", {"timer_no": 1, "reset_time": 5}) == "Timer 1, Reset Time: 5sec"
    assert one("Sync", {"flag": "pick done", "timeout": 3}) == "Flag => pick done, Timeout:3"
    assert one("MoveL", {}) == "model text"  # the Program page has no format for moves: the model's summary stays


def test_movexb_points_say_joint_or_linear():
    joint = {"command": "Point", "args": {"tar_frame": -1, "tar_values": [0, 0, 90, 0, 90, 0, 0]}}
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveXB", "children": [joint]}])
    tree = program.to_tree([{"command": "MoveXB", "children": [{**joint, "args": {**joint["args"], "method": 0}}]}])
    assert tree[0]["children"][0]["args"]["method"] == 0


def test_joint_point_written_back_padded_to_seven_slots_is_accepted():
    """A 5-axis torso Point is saved with 7 slots (zeros past its axes); editing the program sends it back like that."""
    axes = {"C502880": 5}
    tree = program.to_tree([{"command": "MoveJ", "args": {"robot_model": "C502880"}, "children": [{"command": "Point", "args": {"tar_values": [100, 10, 0, 0, 0]}}]}], None, axes)
    again = program.to_tree(tree, None, axes)
    assert again[0]["children"][0]["args"]["tar_values"] == [100, 10, 0, 0, 0, 0, 0]
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "MoveJ", "args": {"robot_model": "C502880"}, "children": [{"command": "Point", "args": {"tar_values": [100, 10, 0, 0, 0, 5, 0]}}]}], None, axes)


def test_full_ratio_speed_is_capped_below_the_limit():
    """100 % plans the slowest joint at exactly the limit the core checks with ">" (rounding fails it): cap it."""
    point = lambda vel, mode=0: {"command": "Point", "args": {"tar_frame": -1, "tar_values": [0] * 7, "spd_mode": mode, "spd_vel_para": vel, "spd_acc_para": 0.9}}
    tree = [{"command": "Task", "component": "C502880", "children": [{"command": "MoveJB", "children": [point(1), point(0.4)]}]},
            {"command": "Task", "component": "C500880", "children": [{"command": "MoveJB", "children": [point(1.0), point(60, 1)]}]}]
    program.cap_speeds(tree)
    vel = lambda t, i: tree[t]["children"][0]["children"][i]["args"]["spd_vel_para"]
    assert vel(0, 0) == 0.95 and vel(0, 1) == 0.4 and vel(1, 0) == 0.95
    assert vel(1, 1) == 60 and tree[1]["children"][0]["children"][0]["args"]["spd_acc_para"] == 0.9  # deg/s values and acc untouched


def test_vocabulary_comes_from_the_robot_and_the_catalog():
    catalog = program.Catalog([{"command": "MoveJ", "title": "Move J", "titles": ["동작 J", "Move J"]}, {"command": "Gripper", "title": "그리퍼"}])
    robot = {"components": {"C500880": {"alias": "Right Arm"}, "C502880": {"alias": "Torso"}}}
    words = program.vocabulary(catalog, robot, ["pick-demo"])
    assert {"동작", "Move", "그리퍼", "Right", "Arm", "Torso", "pick-demo"} <= set(words) and "J" not in words
    assert words == sorted(words, key=len, reverse=True)


def test_seven_axis_cartesian_points_need_their_redundancy_value():
    seven, six = {"C500880": 7}, {"C500920": 6}
    movel = lambda values, extra={}: [{"command": "MoveL", "children": [{"command": "Point", "args": {"tar_frame": 0, "tar_values": values, **extra}}]}]  # noqa: E731
    with pytest.raises(program.ProgramValidationError, match="redundancy joint"):
        program.to_tree(movel([493, -60, -344, -20.5, -45.3, 48.7]), None, seven, task="C500880")
    assert program.to_tree(movel([493, -60, -344, -20.5, -45.3, 48.7, 4.22]), None, seven, task="C500880")[0]["children"][0]["args"]["tar_values"][6] == 4.22
    assert program.to_tree(movel([493, -60, -344, -20.5, -45.3, 48.7]), None, six, task="C500920")[0]["children"][0]["args"]["tar_values"][6] == 0
    rel = movel([0, 0, 50, 0, 0, 0], {"input_method": 1, "tar_frame_reference_point": "P1"})
    assert program.to_tree(rel, None, seven, task="C500880")[0]["children"][0]["args"]["tar_values"][6] == 0


def test_weaving_is_off_by_default_and_on_with_any_weave_arg():
    cat = program.Catalog([{"command": "Weaving", "defaultData": {"method": "Weaving", "summary": "Off", "funcName": "rb_manipulate_sdk.move.call_tcp_weaving_off", "args": {}}, "rules": {}}])
    off, on = program.to_tree([{"command": "Weaving"}, {"command": "Weaving", "args": {"magnitude_1": 8, "time_1": 0.5, "time_3": 0.5, "time_5": 0.5, "time_7": 0.5}}], cat)
    assert off["args"] == {} and off["fields"]["funcName"].endswith("weaving_off") and off["summary"] == "Off"
    assert on["fields"]["funcName"] == program.WEAVE_ON and on["summary"] == "Sine wave, On"
    assert on["args"]["magnitude_1"] == 8 and on["args"]["time_1"] == 0.5 and on["args"]["type"] == 2 and on["args"]["scale_rate"] == 1 and on["args"]["axis_torch"] == 5
    with pytest.raises(program.ProgramValidationError):
        program.to_tree([{"command": "Weaving", "args": {"width": 5}}], cat)


def test_label_new_keeps_seen_labels_and_numbers_added_steps():
    view = [{"command": "Repeat", "at": "2", "children": [{"command": "Wait", "at": "2.1"}, {"command": "Wait", "at": "2.3"}, {"command": "Debug"}]}, {"command": "Wait"}]
    out = program.label_new(view)
    assert [n["at"] for n in out] == ["2", "3"]
    assert [n["at"] for n in out[0]["children"]] == ["2.1", "2.3", "2.4"]
