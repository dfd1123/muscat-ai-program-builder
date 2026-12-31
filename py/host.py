"""What the backend does itself when no panel is open to take a request's outcome: it asks the Muscat screen (the plugin
kit's host/... topics, answered for every enabled plugin, open or not) to put the program on the Program page and to
show a toast. With no Muscat screen open (or a Muscat from before those topics) nobody answers: the outcome then waits
for the panel, as it always did."""

from collections.abc import Callable

import texts

TITLE = "AI Program Builder"
BRIEF = 120  # a toast is a glance: longer replies are cut


def ask(call: Callable, topic: str, payload: dict, timeout: float = 10.0) -> dict | None:
    """The host's answer {ok, result | error}; None when no Muscat screen serves the topic or it did not answer in time."""
    try:
        res = call(topic, payload=payload, timeout=timeout)
    except Exception as e:  # noqa: BLE001
        print(f"[ai-program] {topic}: {e}", flush=True)
        return None
    return res if isinstance(res, dict) else None


def set_steps(call: Callable, commands: list, scope: dict | None = None, lang: str = "ko") -> str | None:
    """Replace the open program's steps the way the panel does: one call per component Task of a multi-component program
    (an empty Task for a component that has no main task on the page is skipped), else the one scoped task.
    None: done. "": no screen answered. Otherwise why the host refused."""
    tasks = commands if commands and all(isinstance(t, dict) and t.get("command") == "Task" for t in commands) else None
    jobs = [(t.get("children") or [], {"robotModel": t.get("component")}) for t in tasks] if tasks is not None else [(commands, scope)]
    for steps, sc in jobs:
        res = ask(call, "host/program/setSteps", {"steps": steps, **({"scope": sc} if sc else {})})
        if res is None:
            print("[ai-program] host/program/setSteps: no Muscat screen answered", flush=True)
            return ""
        if not res.get("ok"):
            why = str(res.get("error") or "")
            if tasks is not None and not steps and why.startswith("no task for component"):
                continue
            print(f"[ai-program] host/program/setSteps refused: {why}", flush=True)
            return why or texts.t(lang, "apply_failed")
    return None


def hand_over(call: Callable, draft: dict | None, scope: dict | None, reply: str = "", error: str = "", lang: str = "ko") -> bool:
    """A request ended and no panel took its outcome: the program it built goes onto the Program page and a toast says what
    happened (the reply, cut short; the error; why the program could not be put there). Returns whether the program is on
    the page now — the panel must then not put it there again when it reopens, over what the operator did since."""
    brief = lambda s: s if len(s) <= BRIEF else s[:BRIEF - 1] + "…"  # noqa: E731
    applied, refused = False, ""
    if draft:
        why = set_steps(call, draft.get("commands") or [], scope, lang)
        if why == "":
            return False  # no Muscat screen: nothing to show a toast on either
        applied, refused = why is None, why or ""
    if error:
        message, kind = brief(error), "warning"
    elif refused:
        message, kind = texts.t(lang, "not_applied", why=texts.t(lang, "open_program_first") if refused == "program not loaded" else brief(refused)), "warning"
    elif applied:
        message, kind = texts.t(lang, "applied") + (f" — {brief(reply)}" if reply else ""), "success"
    else:
        message, kind = brief(reply) or texts.t(lang, "answer_arrived"), "info"
    shown = ask(call, "host/toast", {"title": TITLE, "message": message, "type": kind}, timeout=3.0)
    print(f"[ai-program] host/toast ({kind}): {'shown' if shown and shown.get('ok') else shown or 'no Muscat screen answered'}", flush=True)
    return applied
