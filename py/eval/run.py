"""Run the regression cases against a live model.

    cd py && ../.venv/bin/python eval/run.py [--runs N] [--only name-part] [--list]

Env: EVAL_BASE_URL (default http://127.0.0.1:11434), EVAL_MODEL (default gpt-oss:120b-cloud), EVAL_THINKING (on/off), ANTHROPIC_API_KEY.
Needs fixtures/catalog.json: the installed plugin writes it to its data dir on context/set — copy it here.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import ai  # noqa: E402
import amr  # noqa: E402
import program  # noqa: E402
import sdk_hints  # noqa: E402
import testdata  # noqa: E402
from eval.cases import CASES, GLOBAL, Case, Result, fixture  # noqa: E402
from eval.coverage import COVERAGE  # noqa: E402

RESULTS = Path(__file__).parent / "results"


_ENV: dict[str, tuple[list, dict, dict]] = {}


def env_for(case: Case) -> tuple[list, dict, dict]:
    """(catalog items, sdk roots, hints) per catalog fixture, built once."""
    if case.catalog not in _ENV:
        items = json.loads((Path(__file__).parent / "fixtures" / case.catalog).read_text())
        roots = sdk_hints.build_roots(case.category)
        _ENV[case.catalog] = (items, roots, sdk_hints.describe_all(roots, program.Catalog(items).func_names()))
    return _ENV[case.catalog]


def run_case(case: Case, cfg: dict) -> Result:
    catalog_items, roots, hints = env_for(case)
    pose = case.pose or {}
    chat = ai.Chat(lambda c=None, *_: pose.get(c, pose) if isinstance(c, str) else pose)  # pose may be keyed by component
    chat.catalog = program.Catalog(catalog_items, hints)
    chat.robot = case.robot
    chat.model_loader = testdata.model_for  # the recorded URDFs stand in for the robot's assets server
    if case.amr_map:
        answers = fixture(case.amr_map)
        # the fixture is recorded as component QD: it answers for whichever AMR component the case's robot has
        chat.amr_sites = amr.sites(case.robot, lambda path: answers["/amr/QD/" + path.split("&")[0].split("/", 3)[3]])
    chat.scope = case.scope
    chat.programs = case.programs
    chat.program_names = sorted(case.programs)
    chat.sdk_roots = roots
    chat.expression_rules = sdk_hints.expression_rules()
    if case.current:
        chat.current_tree = fixture(case.current)
    elif len(program.axes_map(case.robot)) > 1:  # the panel sends every component's (empty) task
        chat.current_tree = program.wrap_tasks({}, case.robot)
    replies, drafts, turns, usage, error = [], [], [], [], None
    for text in case.turns:
        try:
            replies.append(chat.send(cfg, text, lambda _t: None, lambda _d: None))
            turns.append(chat.last_turn())
            usage.append(dict(chat.usage))
        except Exception as e:  # noqa: BLE001
            error = ai.describe_error(e)
            turns.append(chat.failed_turn)
            usage.append(dict(chat.usage))
            break
        drafts.append((chat.draft or {}).get("steps") if chat.draft and len(chat.dryruns) else (drafts[-1] if drafts else None))
        if chat.draft:  # the host would hand the applied tree back on the next turn
            chat.current_tree = chat.draft["steps"]
    return Result(replies, drafts, chat.dryruns, error, chat.catalog.items, turns, usage)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--only", default="")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--set", choices=["regression", "coverage", "all"], default="regression")
    opt = ap.parse_args()
    pool = {"regression": CASES, "coverage": COVERAGE, "all": CASES + COVERAGE}[opt.set]
    cases = [c for c in pool if opt.only in c.name]
    if opt.list:
        print("\n".join(c.name for c in cases))
        return 0
    missing = {c.catalog for c in cases if not (Path(__file__).parent / "fixtures" / c.catalog).exists()}
    if missing:
        print(f"missing fixtures: {sorted(missing)} (see module docstring)")
        return 2
    cfg = {
        "anthropic_api_key": os.getenv("ANTHROPIC_API_KEY", ""),
        "anthropic_base_url": os.getenv("EVAL_BASE_URL", "http://127.0.0.1:11434"),
        "model": os.getenv("EVAL_MODEL", "gpt-oss:120b-cloud"),
        "thinking": os.getenv("EVAL_THINKING", "off"),
    }
    RESULTS.mkdir(exist_ok=True)
    out = RESULTS / time.strftime("%Y%m%d-%H%M%S.jsonl")
    passed = total = 0
    rows = []
    for case in cases:
        ok_runs = 0
        for i in range(opt.runs):
            t0 = time.time()
            r = run_case(case, cfg)
            fails = [f for f in (c(r) for c in GLOBAL + case.checks) if f]
            ok_runs += not fails
            with out.open("a", encoding="utf-8") as f:
                f.write(json.dumps({"case": case.name, "run": i, "ok": not fails, "fails": fails, "replies": r.replies, "draft": r.draft, "dryruns": r.dryruns, "error": r.error, "turns": r.turns, "usage": r.usage, "sec": round(time.time() - t0, 1)}, ensure_ascii=False, default=str) + "\n")
            print(f"{'PASS' if not fails else 'FAIL'} {case.name} #{i + 1} {time.time() - t0:.0f}s" + (f"  <- {'; '.join(fails)}" if fails else ""), flush=True)
        rows.append((case.name, ok_runs, opt.runs))
        passed += ok_runs
        total += opt.runs
    print("\n" + "\n".join(f"{n:28} {k}/{r}" for n, k, r in rows))
    print(f"\ntotal {passed}/{total} ({100 * passed // max(total, 1)}%)  details: {out}")
    return 0 if passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
