import inspect
import re


def _program_sdk():
    for path in ("rainbow.rb_sdk.program_sdk.program", "rainbow.rb_sdk.program_sdk", "rainbow.rb_sdk"):
        try:
            mod = __import__(path, fromlist=["RBProgramSDK"])
            return getattr(mod, "RBProgramSDK")()
        except Exception:  # noqa: BLE001
            continue
    return None


def build_roots(category, manipulate=None) -> dict:
    """rb_flow_manager's _ensure_sdk_roots, for one be_service or every component's (each Task runs under its own)."""
    from rainbow.rb_sdk import RBBaseSDK  # noqa: PLC0415

    cats = {category} if isinstance(category, str) else set(category)
    roots: dict = {"rb_base_sdk": RBBaseSDK(), "rb_program_sdk": _program_sdk()}
    try:
        if "manipulate" in cats:
            if manipulate is None:
                from rainbow.rb_sdk import RBManipulateSDK  # noqa: PLC0415

                manipulate = RBManipulateSDK()
            roots["rb_manipulate_sdk"] = manipulate
        if "amr" in cats:
            from rainbow.rb_sdk import RBAmrSDK  # noqa: PLC0415

            roots["rb_amr_sdk"] = RBAmrSDK()
        if "rby1" in cats:
            from rainbow.rb_sdk import RBRby1SDK  # noqa: PLC0415

            roots["rb_rby1_sdk"] = RBRby1SDK().sync
    except Exception as e:  # noqa: BLE001
        print("[ai-program] sdk root unavailable:", e)
    return roots


def _resolve(roots: dict, func_name: str):
    parts = func_name.split(".")
    if len(parts) < 2:
        return None
    obj = roots.get(parts[0])
    for part in parts[1:]:
        if obj is None or part.startswith("_") or not hasattr(obj, part):
            return None
        obj = getattr(obj, part)
    return obj if callable(obj) else None


def _struct_fields(tp, depth: int = 0) -> str | None:
    """Field list of a TypedDict / pydantic model / dataclass used as an SDK parameter type."""
    import typing  # noqa: PLC0415

    origin = typing.get_origin(tp)
    if origin in (list, typing.Union) or str(origin) == "types.UnionType":
        for arg in typing.get_args(tp):
            found = _struct_fields(arg, depth)
            if found:
                return found
        return None
    if not isinstance(tp, type):
        return None
    try:
        if hasattr(tp, "model_fields"):
            hints = {k: v.annotation for k, v in tp.model_fields.items()}
        elif hasattr(tp, "__annotations__") and (hasattr(tp, "__total__") or hasattr(tp, "__dataclass_fields__")):
            hints = typing.get_type_hints(tp)
        else:
            return None
    except Exception:  # noqa: BLE001
        return None
    parts = []
    for name, ann in hints.items():
        sub = _struct_fields(ann, depth + 1) if depth < 1 else None
        label = re.sub(r"rainbow\.[\w.]*\.|typing\.|<class '([^']+)'>", r"\1", str(ann))
        parts.append(f"{name}: {sub or label}")
    return f"{tp.__name__} {{{', '.join(parts)}}}"


def describe(roots: dict, func_name: str, max_doc: int = 1500) -> str | None:
    fn = _resolve(roots, func_name)
    if fn is None:
        return None
    try:
        sig = str(inspect.signature(fn))
    except (TypeError, ValueError):
        sig = "(...)"
    sig = sig.split(" -> ")[0]
    sig = re.sub(r"rainbow\.[\w.]*\.", "", sig)
    sig = re.sub(r",?\s*flow_manager_args(?:\s*:\s*[^,)=]*)?(?:\s*=\s*[^,)]*)?", "", sig)
    sig = re.sub(r"^\(\*,\s*", "(", sig)
    sig = re.sub(r"^\(self(:[^,)]*)?,\s*\*?,?\s*", "(", sig)
    doc = inspect.getdoc(fn) or ""
    doc = "\n".join(line for line in doc.splitlines() if "flow_manager_args" not in line)
    types = []
    try:
        import typing  # noqa: PLC0415

        for pname, ann in typing.get_type_hints(fn).items():
            if pname in ("return", "flow_manager_args"):
                continue
            fields = _struct_fields(ann)
            if fields:
                types.append(f"{pname}: {fields}")
    except Exception:  # noqa: BLE001
        pass
    out = f"{func_name}{sig}"
    if types:
        out += "\nParameter types: " + "; ".join(types)
    return out + (f"\n{doc[:max_doc]}" if doc else "")


def expression_rules() -> str:
    """How rb_flow_manager evaluates expressions (conditions, args), read from the installed runtime."""
    try:
        import rainbow.rb_utils.flow_manager as fm  # noqa: PLC0415
    except Exception:  # noqa: BLE001
        return ""
    return (
        "Expressions (Condition conditions, Repeat while conditions, any string arg) are evaluated by the program runtime: "
        "refer to program variables by bare name (cnt > 10) or $name; RB_* names are robot globals; "
        "arithmetic/comparison/and/or/not and indexing (P1[0]) work; cnt++ / ++cnt increment a variable; "
        "get_var(robot_model, name[, default]) reads another robot's variable; "
        f"allowed functions: {', '.join(sorted(fm.ALLOWED_FUNCS))}; constants: {', '.join(sorted(fm.ALLOWED_CONSTS))}. "
        "Anything else (get(), update(), imports, attribute access) is rejected."
    )


def describe_all(roots: dict, func_names) -> dict[str, str]:
    out = {}
    for name in func_names:
        if isinstance(name, str) and name:
            hint = describe(roots, name)
            if hint:
                out[name] = hint
    return out
