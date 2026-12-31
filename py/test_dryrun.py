import dryrun
import program


class _Point:
    def set_point(self, *, robot_model: str, move_type: str, tar_frame: int, tar_unit: int, tar_values: list[float], spd_mode: int = 0, flow_manager_args=None):
        """point"""


class _Program:
    def set_pin_point_or_joint(self, *, robot_model: str, target: dict, pin_type: str = "POINT", flow_manager_args=None):
        """pin"""


class _Mani:
    point = _Point()
    program = _Program()


ROOTS = {"rb_manipulate_sdk": _Mani()}


def _move(var: str):
    return {"command": "MoveL", "args": {"robot_model": "R", "move_type": "L"}, "children": [
        {"command": "Point", "fields": {"funcName": "rb_manipulate_sdk.point.set_point"},
         "args": {"robot_model": "$parent.robot_model", "move_type": "$parent.move_type", "tar_frame": 0, "tar_unit": 0, "tar_values": [f"{var}[{i}]" for i in range(7)]}}]}


def _pin(name: str):
    return {"command": "PinPoint", "fields": {"funcName": "rb_manipulate_sdk.program.set_pin_point_or_joint"},
            "args": {"variable_name": {"name": name, "type": "array"}, "target": {"tar_frame": 0, "tar_unit": 0, "tar_values": [300, 0, 400, 180, 0, 0, 0]}}}


def test_declared_pin_passes():
    assert dryrun.run([_pin("P1"), _move("P1")], ROOTS) == []


def test_undeclared_pin_is_caught_like_the_runtime_error():
    problems = dryrun.run([_move("P1")], ROOTS)
    assert problems and "tar_values must be numbers" in problems[0]


def test_assumed_pins_are_not_reported():
    assert dryrun.run([_move("P1")], ROOTS, assume_declared=["P1"]) == []


def test_bad_condition_and_missing_function():
    tree = [
        {"command": "Variables", "args": {"variables": [{"type": "NUMERIC", "name": "cnt", "init_value": 0}]}},
        {"command": "Condition", "args": {"condition": "get('cnt') > 10"}, "children": []},
        {"command": "Wait", "fields": {"funcName": "rb_manipulate_sdk.point.nope"}, "args": {}},
    ]
    problems = dryrun.run(tree, ROOTS)
    assert any("condition" in p for p in problems) and any("not found in this SDK build" in p for p in problems)
    assert dryrun.run([tree[0], {"command": "Condition", "args": {"condition": "cnt > 10"}}], ROOTS) == []


class _Service:
    def call_pattern_on(self, *, robot_model: str, id: int, type: int, corner_pnts: list[list[float]] | None = None, count_x: int, count_y: int, count_z: int, anchor_pnt: list[float], incremental: int, flow_manager_args=None):
        """pattern"""


class _Mani2(_Mani):
    service = _Service()


def test_pattern_uses_catalog_defaults_and_assumed_corner_pins():
    import program

    cat = program.Catalog([{"command": "Pattern", "defaultData": {"args": {"id": 0, "type": 0, "count_x": 2, "count_y": 2, "count_z": 2, "anchor_pnt": "RB_JOINT_REF", "incremental": 1, "corner_pnts": []}}}])
    node = {"command": "Pattern", "fields": {"funcName": "rb_manipulate_sdk.service.call_pattern_on"},
            "args": {"type": 1, "count_x": 3, "count_y": 2, "corner_pnts": ["C1", "C2", "C3", "C4"], "anchor_pnt": "P1"}, "children": []}
    missing = program.undeclared_refs([node])
    assert missing == ["P1", "C1", "C2", "C3", "C4"]
    assert dryrun.run([node], {"rb_manipulate_sdk": _Mani2()}, assume_declared=missing, catalog=cat) == []


def test_indexed_refs_anywhere_in_args_are_detected():
    import program

    node = {"command": "Pattern", "args": {"corner_pnts": [[f"C1[{i}]" for i in range(7)], [f"C2[{i}]" for i in range(7)]], "anchor_pnt": [f"P1[{i}]" for i in range(7)]}}
    assert program.undeclared_refs([node]) == ["C1", "C2", "P1"]


def test_operator_declared_variables_are_assumed():
    tree = [{"command": "Condition", "args": {"condition": "cnt > 3"}, "children": [{"command": "Break", "args": {}}]}]
    assert dryrun.expression_names(tree) == {"cnt"}
    assert not [p for p in dryrun.run(tree, None) if not p.startswith("warning:")]


def test_point_refs_in_conditions_stay_points():
    tree = [{"command": "Condition", "args": {"condition": "P1[2] > 300 and cnt > 3"}, "children": [{"command": "Break", "args": {}}]}]
    assert dryrun.expression_names(tree) == {"cnt"}
    assert not [p for p in dryrun.run(tree, None, assume_declared=["P1", "cnt"]) if not p.startswith("warning:")]


def test_general_script_lines_use_operator_variables_as_numbers():
    # the runtime evaluates each GENERAL line against the program variables, like a condition
    tree = [{"command": "Script", "args": {"mode": "GENERAL", "general_contents": ["cnt = cnt + 1", "update({'cnt': cnt})"]}}]
    assert dryrun.expression_names(tree) == {"cnt"}
    assert program.undeclared_refs(tree) == ["cnt"]
