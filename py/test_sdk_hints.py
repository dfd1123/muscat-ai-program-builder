import sdk_hints


class _Point:
    def set_point(self, *, robot_model: str, tar_values: list[float], flow_manager_args=None):
        """협동로봇 이동할 point 설정

        Args:
            robot_model: 로봇 모델명
            tar_values: 목표 값
            flow_manager_args: 내부용
        """


class _Mani:
    point = _Point()


def test_describe_strips_internal_args():
    hint = sdk_hints.describe({"rb_manipulate_sdk": _Mani()}, "rb_manipulate_sdk.point.set_point") or ""
    assert hint.startswith("rb_manipulate_sdk.point.set_point(robot_model: str, tar_values: list[float])")
    assert "flow_manager_args" not in hint and "협동로봇" in hint


def test_unknown_paths_are_skipped():
    roots = {"rb_manipulate_sdk": _Mani()}
    assert sdk_hints.describe(roots, "rb_manipulate_sdk.point.nope") is None
    assert sdk_hints.describe(roots, "rb_program_sdk.wait") is None
    assert sdk_hints.describe_all(roots, ["rb_manipulate_sdk.point.set_point", None, "x.y"]).keys() == {"rb_manipulate_sdk.point.set_point"}


def test_parameter_struct_types_are_expanded():
    from typing import TypedDict

    class Var(TypedDict):
        type: str
        name: str
        init_value: int

    class _Prog:
        def set_variables(self, *, variables: list[Var], flow_manager_args=None):
            """[변수 설정 함수]"""

    hint = sdk_hints.describe({"rb_program_sdk": _Prog()}, "rb_program_sdk.set_variables") or ""
    assert "Parameter types: variables: Var {type: str, name: str, init_value: int}" in hint


def test_expression_rules_mention_bare_names_and_functions():
    rules = sdk_hints.expression_rules()
    assert "bare name" in rules and "sqrt" in rules and "get()" in rules
