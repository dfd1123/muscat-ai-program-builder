import asyncio
import json
import os
import sys
import time
import threading
import traceback
from pathlib import Path

from rainbow.rb_sdk import RBManipulateSDK, RBPluginCall

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ai  # noqa: E402
import amr  # noqa: E402
import config  # noqa: E402
import host  # noqa: E402
import models  # noqa: E402
import program  # noqa: E402
import sdk_hints  # noqa: E402

plugin = RBPluginCall()
manipulate = RBManipulateSDK()

_robot: dict = {"robot_model": "", "be_service": ""}
LOG_DIR = Path(os.getenv("AI_PROGRAM_LOG_DIR") or os.getenv("RB_PLUGIN_DATA_DIR") or Path(__file__).resolve().parent.parent / "logs")


LOG_KEEP_DAYS = 90


def _rotate_logs() -> None:
    """Drop chat logs older than LOG_KEEP_DAYS (checked when a new day's file starts)."""
    cutoff = time.time() - LOG_KEEP_DAYS * 86400
    for old in LOG_DIR.glob("chat-*.jsonl"):
        try:
            if old.stat().st_mtime < cutoff:
                old.unlink()
        except OSError:
            pass


def _log(entry: dict) -> None:
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        path = LOG_DIR / time.strftime("chat-%Y%m%d.jsonl")
        if not path.exists():
            _rotate_logs()
        with path.open("a", encoding="utf-8") as f:
            f.write(json.dumps({"ts": time.strftime("%Y-%m-%dT%H:%M:%S"), **entry}, ensure_ascii=False, default=str) + "\n")
    except OSError as e:
        print("[ai-program] log failed:", e)


_warm_lock = threading.Lock()


def _warmup() -> None:
    def run():
        if not _warm_lock.acquire(blocking=False):
            return
        try:
            cfg = config.load()
            chat.robot = _refresh_robot()
            t0 = time.time()
            chat.tools()  # builds the robot's kinematic model now (URDF, collision spheres), not in the first request
            chat.warmup(cfg)
            print(f"[ai-program] warmup done in {time.time() - t0:.1f}s")
        except Exception as e:  # noqa: BLE001
            print("[ai-program] warmup skipped:", e)
        finally:
            _warm_lock.release()

    threading.Thread(target=run, daemon=True).start()


def _refresh_robot() -> dict:
    cfg = config.load()
    try:
        _robot.update(program.robot_info(cfg["muscat_base_url"], cfg["muscat_token"]))
    except program.MuscatApiError as e:
        print("[ai-program] robot info failed:", e)
    return _robot


chat = ai.Chat(lambda component=None: ai.read_pose(manipulate, component or _robot["robot_model"]))


def _load_programs() -> dict[str, str]:
    cfg = config.load()
    robot = _refresh_robot()
    return program.list_programs(cfg["muscat_base_url"], cfg["muscat_token"], robot.get("robot_model") or "", robot.get("program_id") or "")


chat.programs_loader = _load_programs
chat.tool_reader = lambda component: ai.read_tool(manipulate, component)
# reach planning for whatever robot this is: its URDF and meshes from the assets server, joint ranges from its controllers
chat.model_loader = lambda robot: models.kinematics(robot, config.load, lambda component: ai.read_limits(manipulate, component))
chat.expression_rules = sdk_hints.expression_rules()


def _draft_payload(draft: dict) -> dict:
    return {"name": draft["name"], "commands": draft["steps"], "preview": program.preview_lines(draft["steps"])}


_results: dict[str, dict] = {}  # rid -> the turn's outcome, for a panel that was closed while it ran (it reopens and asks)
_seen: dict[str, threading.Event] = {}  # rid -> set once a panel has taken the request's outcome
SEEN_WAIT_S = 2.0  # how long an open panel gets to say it took the outcome before Muscat itself is asked to show it
_running: dict[str, ai.Chat] = {}  # rid -> the turn's Chat while it runs, for the stop button
RESULTS_KEEP = 20


def _keep(rid: str, **entry) -> None:
    _results[rid] = {**_results.get(rid, {}), **entry}
    while len(_results) > RESULTS_KEEP:
        _results.pop(next(iter(_results)))


_defaults_waits: dict[str, tuple[threading.Event, dict]] = {}
DEFAULTS_TIMEOUT_S = 8


def _defaults_reader(rid: str):
    """The UI holds the host bridge: ask it for these commands' defaults and wait for catalog/defaults."""
    def read(commands: list[str]) -> dict:
        done, box = threading.Event(), {}
        _defaults_waits[rid] = (done, box)
        plugin.publish("catalog/need", {"rid": rid, "commands": commands})
        done.wait(DEFAULTS_TIMEOUT_S)
        _defaults_waits.pop(rid, None)
        return box
    return read


def _turn_chat() -> ai.Chat:
    """A fresh Chat for one request: shared robot/catalog context from the template, conversation from the browser."""
    c = ai.Chat(chat._pose_reader)  # noqa: SLF001
    for attr in ("catalog", "robot", "programs", "programs_loader", "tool_reader", "model_loader", "redundancy", "sdk_roots", "expression_rules"):
        setattr(c, attr, getattr(chat, attr))
    return c


def _run_chat(c: ai.Chat, text: str, rid: str, new_conversation: str | None, spoken: list[str] | None = None) -> None:
    cfg: dict = {}
    t0 = time.time()
    print(f"[ai-program] request {rid}: {text[:80]!r}", flush=True)
    _keep(rid, done=False, started=int(t0 * 1000), steps=[])
    _seen[rid] = threading.Event()

    def on_draft(d: dict) -> None:
        _keep(rid, draft=_draft_payload(d))
        plugin.publish("program/draft", {"rid": rid, **_draft_payload(d)})

    def on_status(s: dict) -> None:
        # kept too, so a panel reopened mid-request shows the same clock and steps
        steps = _results.get(rid, {}).get("steps") or []
        row = {**s, "at": int(time.time() * 1000)}
        _keep(rid, steps=[*steps[:-1], row] if steps and steps[-1].get("step") == s.get("step") else [*steps, row][-20:])
        plugin.publish("chat/status", {"rid": rid, **s})

    c.on_status = on_status

    try:
        cfg = config.load()
        reply = c.send(
            cfg,
            text,
            on_delta=lambda t: plugin.publish("chat/delta", {"rid": rid, "text": t}),
            on_draft=on_draft,
            spoken=spoken,
        )
        chat.programs = c.programs  # keep the saved-program cache warm for the next request
        done = {"text": reply, "state": c.export_state(), "newConversation": new_conversation}
        _keep(rid, done=True, **done)
        plugin.publish("chat/done", {"rid": rid, **done})
        _unwatched(rid, c.scope, c.lang, reply=reply)
        print(f"[ai-program] done {rid} in {time.time() - t0:.1f}s: {reply[:80]!r}", flush=True)
        _log({"model": cfg.get("model"), "robot": c.robot, "user": text, "reply": reply, "draft": c.draft, "dryruns": c.dryruns, "usage": c.usage, "turn": c.last_turn()})
    except Exception as e:  # noqa: BLE001
        traceback.print_exc()
        print(f"[ai-program] failed {rid} in {time.time() - t0:.1f}s: {ai.describe_error(e)}", flush=True)
        _log({"model": cfg.get("model"), "robot": c.robot, "user": text, "error": ai.describe_error(e), "dryruns": c.dryruns, "usage": c.usage, "turn": c.failed_turn})
        failed = {"message": ai.describe_error(e, c.lang), "state": c.export_state(), "newConversation": new_conversation, "cancelled": isinstance(e, ai.Cancelled)}
        _keep(rid, done=True, error=True, **failed)
        plugin.publish("chat/error", {"rid": rid, **failed})
        if not failed["cancelled"]:
            _unwatched(rid, c.scope, c.lang, error=failed["message"])
    finally:
        _running.pop(rid, None)
        _seen.pop(rid, None)


def _unwatched(rid: str, scope: dict | None, lang: str, reply: str = "", error: str = "") -> None:
    """The request is over. A panel that is open takes the outcome and says so (chat/seen); when none does — the operator
    closed it while the request ran — Muscat itself puts the program on the Program page and shows a toast (host.py)."""
    if _seen[rid].wait(SEEN_WAIT_S):
        print(f"[ai-program] {rid}: a panel took the outcome", flush=True)
        return
    try:
        if host.hand_over(plugin.call, _results.get(rid, {}).get("draft"), scope, reply, error, lang):
            _keep(rid, hostApplied=True)  # the panel must not put it there again when it reopens
            print(f"[ai-program] {rid}: no panel open, applied through the host", flush=True)
        else:
            print(f"[ai-program] {rid}: no panel open, nothing put on the Program page by the host", flush=True)
    except Exception:  # noqa: BLE001
        traceback.print_exc()


def serve(name: str):
    """plugin.serve swallows handler exceptions (the caller just gets None); log them so failures are visible."""
    def wrap(fn):
        def handler(payload=None):
            try:
                return fn(payload)
            except Exception:
                print(f"[ai-program] {name} failed:")
                traceback.print_exc()
                raise
        plugin.serve(name)(handler)
        return handler
    return wrap


def register_handlers():
    @serve("config/get")
    def config_get(payload=None):
        robot = _refresh_robot()  # the host may have switched robots since the last call
        comps = robot.get("components") or {}
        # which kind each component is (manipulate / amr …) — the UI picks example prompts by it
        kinds = {m: c.get("be_service") or "" for m, c in comps.items()} or ({robot["robot_model"]: robot["be_service"]} if robot.get("be_service") else {})
        aliases = {m: c.get("alias") or m for m, c in comps.items()}
        # the UI files this build ships: a panel still running an older bundle (the page was not reloaded) sees it is stale
        chunks = sorted(p.name for p in (Path(__file__).resolve().parent / "chunks").glob("*.js"))
        return {**config.public(config.load()), "robot_kinds": kinds, "robot_aliases": aliases, "robot_model": robot.get("robot_model") or "", "ui_chunks": chunks}

    @serve("config/set")
    def config_set(payload=None):
        cfg = config.save(payload or {})
        _warmup()
        return config.public(cfg)

    @serve("chat/send")
    def chat_send(payload=None):
        payload = payload or {}
        text = (payload.get("text") or "").strip()
        rid = str(payload.get("rid") or "")
        if not text:
            return {"ok": False, "error": "empty"}
        cfg = config.load()
        if not cfg["anthropic_api_key"] and not cfg["anthropic_base_url"]:
            return {"ok": False, "error": "no_api_key"}
        chat.robot = _refresh_robot()
        c = _turn_chat()
        cfg_a = config.load()
        # the AMR's maps and goals, read once for this request
        c.amr_sites = amr.sites(chat.robot, lambda path: program._request(cfg_a["muscat_base_url"], cfg_a["muscat_token"], "GET", path))
        c.load_state(payload.get("state"))
        c.lang = str(payload.get("lang") or c.lang)
        scope = payload.get("scope")
        c.scope = scope if isinstance(scope, dict) else None
        try:
            cfg_m = config.load()
            c.program_names = program.list_program_names(cfg_m["muscat_base_url"], cfg_m["muscat_token"], chat.robot.get("robot_model") or "", chat.robot.get("program_id") or "")
        except program.MuscatApiError as e:
            print("[ai-program] program list failed:", e)
        # a tab names its task and a switch starts over; a multi-component robot is edited as a whole, so its tabs share one conversation
        multi = len(program.axes_map(chat.robot)) > 1
        target = "" if multi else (c.scope or {}).get("taskId") or (c.scope or {}).get("robotModel") or ""
        key = f"{chat.robot.get('program_id') or ''}|{target}"
        why = ai.context_switch(c.context_key, key)
        if why:
            c.load_state(None)  # program or task changed: this message opens a new conversation
        c.context_key = ai.merge_context_key(c.context_key, key)
        current = payload.get("current")
        # the host's tree wins; without it, the last draft is the freshest picture of the program
        if isinstance(current, dict):  # {component: steps} of a multi-component robot
            current = program.wrap_tasks(current, chat.robot)
        c.current_tree = current if isinstance(current, list) else ((c.draft or {}).get("steps"))
        c.defaults_reader = _defaults_reader(rid)
        spoken = payload.get("spoken")
        spoken = [str(s) for s in spoken] if isinstance(spoken, list) else None
        _running[rid] = c
        threading.Thread(target=_run_chat, args=(c, text, rid, why, spoken), daemon=True).start()
        return {"ok": True, "newConversation": why}

    @serve("chat/cancel")
    def chat_cancel(payload=None):
        """The operator's stop button: the running turn ends at its next check (between model events, tool calls)."""
        c = _running.get(str((payload or {}).get("rid") or ""))
        if c:
            c.cancel.set()
        return {"ok": bool(c)}

    @serve("chat/vocabulary")
    def chat_vocabulary(payload=None):
        """Words the operator is likely to say, for the panel to pick among speech-recognition readings."""
        return program.vocabulary(chat.catalog, chat.robot, chat.program_names or sorted(chat.programs))

    @serve("chat/result")
    def chat_result(payload=None):
        """What became of a request: {} when unknown (backend restarted), done False while it runs, else its outcome and last draft."""
        rid = str((payload or {}).get("rid") or "")
        got = _results.get(rid, {})
        if got.get("done") and rid in _seen:
            _seen[rid].set()  # a panel that reopened just now has it
        return got

    @serve("chat/seen")
    def chat_seen(payload=None):
        """A panel took the outcome of this request (it applies the program and shows the reply itself)."""
        seen = _seen.get(str((payload or {}).get("rid") or ""))
        if seen:
            seen.set()
        return {"ok": True}

    @serve("catalog/defaults")
    def catalog_defaults(payload=None):
        payload = payload or {}
        wait = _defaults_waits.get(str(payload.get("rid") or ""))
        if wait:
            defaults = payload.get("defaults")
            wait[1].update(defaults if isinstance(defaults, dict) else {})
            wait[0].set()
        return {"ok": True}

    @serve("context/set")
    def context_set(payload=None):
        catalog = program.Catalog((payload or {}).get("catalog"))
        roots = sdk_hints.build_roots(_categories(_refresh_robot()), manipulate)
        chat.sdk_roots = roots
        hints = sdk_hints.describe_all(roots, catalog.func_names())
        chat.catalog = program.Catalog((payload or {}).get("catalog"), hints)
        try:  # fixture for py/eval
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            (LOG_DIR / "catalog.json").write_text(json.dumps((payload or {}).get("catalog"), ensure_ascii=False))
        except OSError:
            pass
        _warmup()
        return {"ok": True, "commands": len(chat.catalog.items), "hints": len(hints)}


def _categories(robot: dict) -> set[str]:
    """Every component's service (an RBY2 with its AMR base: manipulate and amr), else the robot's own."""
    kinds = {c.get("be_service") for c in (robot.get("components") or {}).values() if isinstance(c, dict)} - {None, ""}
    return kinds or {robot.get("be_service") or "manipulate"}


def _load_saved_catalog() -> None:
    """After a backend restart the panel may already be open and never resend context/set; start from the last catalog."""
    path = LOG_DIR / "catalog.json"
    if chat.catalog or not path.exists():
        return
    try:
        items = json.loads(path.read_text())
        roots = sdk_hints.build_roots(_categories(_refresh_robot()), manipulate)
        chat.sdk_roots = roots
        chat.catalog = program.Catalog(items, sdk_hints.describe_all(roots, program.Catalog(items).func_names()))
        print(f"[ai-program] catalog restored: {len(chat.catalog.items)} commands")
    except Exception as e:  # noqa: BLE001
        print("[ai-program] catalog restore skipped:", e)


def _reassert_handlers() -> None:
    """Re-announce every handler to the gateway now and then: a reconnect race could drop one, and announcing is idempotent."""
    try:
        client, queryables = getattr(plugin, "_client"), getattr(plugin, "_queryables")  # SDK internals; stubs hide them
        if client.connected:
            for topic in list(queryables):
                client.emit("serve_register", {"topic": topic})
    except Exception as e:  # noqa: BLE001
        print("[ai-program] reassert failed:", e)


async def main():
    register_handlers()
    _load_saved_catalog()
    _warmup()
    plugin.publish("state", {"ready": True})
    print("[ai-program] backend ready")
    tick = 0
    try:
        while True:
            await asyncio.sleep(1)
            tick += 1
            if tick % 10 == 0:
                _reassert_handlers()
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
