import inspect
import numbers
import typing

import sdk_hints

JOINT_ZERO = [0.0] * 7


def _evaluator():
    try:
        from rainbow.rb_utils.flow_manager import eval_value  # noqa: PLC0415

        return eval_value
    except Exception:  # noqa: BLE001
        return None


def _resolve_parent(args: dict, parent_args: dict) -> dict:
    out = {}
    for k, v in args.items():
        if isinstance(v, str) and v.startswith("$parent."):
            out[k] = parent_args.get(v.split(".", 1)[1])
        else:
            out[k] = v
    return out


def _flat(value):
    if isinstance(value, list):
        for v in value:
            yield from _flat(v)
    else:
        yield value


def _numeric_problem(name: str, ann, value) -> str | None:
    text = str(ann)
    if "float" not in text and "int" not in text:
        return None
    if "list" in text and isinstance(value, list):
        bad = [v for v in _flat(value) if not isinstance(v, numbers.Number) or isinstance(v, bool)]
        return f"{name} must be numbers but evaluated to {value}" if bad else None
    if "list" not in text and value is not None and (isinstance(value, str) or isinstance(value, bool)):
        return f"{name} must be a number but evaluated to {value!r}"
    return None


EXPR_KEYS = ("condition", "while_cond", "do_while", "switch_value", "case_value")
KEYWORDS = {"and", "or", "not", "in", "is", "True", "False", "None", "if", "else"}


def expression_names(tree: list) -> set[str]:
    """Bare identifiers used in conditions and GENERAL Script lines: variables the program relies on (RB_* globals and allowed functions excluded)."""
    import re  # noqa: PLC0415

    try:
        from rainbow.rb_utils.flow_manager import ALLOWED_CONSTS, ALLOWED_FUNCS  # noqa: PLC0415
    except Exception:  # noqa: BLE001
        ALLOWED_CONSTS, ALLOWED_FUNCS = {}, {}
    names: set[str] = set()
    for node in _walk(tree):
        a = node.get("args") or {}
        texts = [a.get(key) for key in EXPR_KEYS]
        if node.get("command") == "Script" and a.get("mode", "GENERAL") == "GENERAL":
            texts += list(a.get("general_contents") or [])  # each line is evaluated like a condition at runtime
        for text in texts:
            if isinstance(text, str):
                for ident in re.findall(r"(?<![\w$.'\"])[A-Za-z_]\w*(?!\s*[\[(\w])", text):
                    if not ident.startswith("RB_") and ident not in KEYWORDS and ident not in ALLOWED_FUNCS and ident not in ALLOWED_CONSTS:
                        names.add(ident)
    return names


def _walk(tree):
    for n in tree or []:
        if isinstance(n, dict):
            yield n
            yield from _walk(n.get("children") or [])


def run(tree: list, roots: dict | None, assume_declared: typing.Iterable[str] = (), catalog=None) -> list[str]:
    """Walk the program like the runtime would, without calling the robot. Returns problems."""
    eval_value = _evaluator()
    if eval_value is None:
        return []
    scalars = expression_names(tree)  # operator-declared variables used in conditions: numbers, not points
    variables: dict = {"local": {name: (0 if name in scalars else list(JOINT_ZERO)) for name in assume_declared}, "global": {}}
    for name in scalars:
        variables["local"].setdefault(name, 0)
    problems: list[str] = []

    def evaluate(value, where: str):
        try:
            return eval_value(value, variables=variables, get_global_variable=lambda _n: list(JOINT_ZERO), get_var=lambda *_a: 0)
        except Exception as e:  # noqa: BLE001
            problems.append(f"{where}: {e}")
            return None

    def _boolean(result, expr, where: str):
        if isinstance(result, str):
            problems.append(f"{where}: {expr!r} is not a valid expression (the runtime reads it as plain text, which is always true); use variable names directly, e.g. cnt > 10")

    def walk(nodes: list, parent_args: dict, path: str):
        for i, node in enumerate(nodes):
            command = node.get("command")
            where = f"{path}{i + 1}.{command}"
            defaults = {}
            if catalog is not None and command in getattr(catalog, "items", {}):
                defaults = (catalog.items[command].get("defaultData") or {}).get("args") or {}
            args = _resolve_parent({**defaults, **(node.get("args") or {})}, parent_args)
            fields = node.get("fields") or {}

            if command == "Variables":
                for v in args.get("variables") or []:
                    if isinstance(v, dict) and v.get("name"):
                        variables["local"][v["name"]] = evaluate(v.get("init_value"), f"{where} {v['name']}")
            elif command in ("PinPoint", "PinJoint"):
                var = args.get("variable_name")
                name = var.get("name") if isinstance(var, dict) else var
                target = args.get("target") or {}
                if name:
                    variables["local"][name] = evaluate(target.get("tar_values"), f"{where} {name}")
            elif command == "Condition" and args.get("condition") not in (None, ""):
                _boolean(evaluate(args.get("condition"), f"{where} condition"), args.get("condition"), f"{where} condition")
            elif command == "Repeat" and args.get("while_cond"):
                _boolean(evaluate(args.get("while_cond"), f"{where} while"), args.get("while_cond"), f"{where} while")

            func_name = fields.get("funcName")
            if func_name and roots:
                fn = sdk_hints._resolve(roots, func_name)  # noqa: SLF001
                if fn is None and func_name.split(".")[0] in roots:
                    problems.append(f"warning: {where}: {func_name} not found in this SDK build (cannot check its arguments)")
                elif fn is not None and command not in ("PinPoint", "PinJoint", "Variables") and (evaluated := evaluate(args, where)) is not None:
                    try:
                        params = inspect.signature(fn).parameters
                        hints = typing.get_type_hints(fn)
                    except Exception:  # noqa: BLE001
                        params, hints = {}, {}
                    for pname, param in params.items():
                        if pname in ("self", "flow_manager_args", "robot_model") or param.kind in (param.VAR_KEYWORD, param.VAR_POSITIONAL):
                            continue
                        if pname not in evaluated:
                            if param.default is inspect.Parameter.empty:
                                # the Program page form does not send it either: a nexus/SDK mismatch, not the model's mistake
                                tag = "warning: " if defaults and pname not in defaults else ""
                                problems.append(f"{tag}{where}: {func_name} needs {pname}")
                            continue
                        msg = _numeric_problem(pname, hints.get(pname, param.annotation), evaluated[pname])
                        if msg:
                            # only hold the model to a numeric type the form itself uses (e.g. Gcode filename is a string in the form)
                            tag = "" if pname not in defaults or isinstance(defaults.get(pname), (int, float)) or isinstance(defaults.get(pname), list) else "warning: "
                            problems.append(f"{tag}{where}: {msg} (from {args.get(pname)!r})")

            if node.get("children"):
                walk(node["children"], args, f"{where} > ")

    walk(tree, {}, "")
    return problems
