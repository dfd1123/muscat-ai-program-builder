"""Summarise chat logs: how often generated programs pass the dry run on the first try.

python tools/log_stats.py logs/            # local copy of the plugin's logs/ folder
"""
import json
import sys
from pathlib import Path


def main(folder: str) -> None:
    turns = programs = first_try = repaired = failed = errors = 0
    problems: dict[str, int] = {}
    for path in sorted(Path(folder).glob("chat-*.jsonl")):
        for line in path.read_text(encoding="utf-8").splitlines():
            entry = json.loads(line)
            turns += 1
            if entry.get("error"):
                errors += 1
            runs = entry.get("dryruns") or []
            if not runs:
                continue
            programs += 1
            if runs[0]["ok"]:
                first_try += 1
            elif any(r["ok"] for r in runs):
                repaired += 1
            else:
                failed += 1
            for r in runs:
                for p in r["problems"]:
                    key = p.split(": ", 1)[-1][:80]
                    problems[key] = problems.get(key, 0) + 1
    print(f"turns {turns}, errors {errors}, program attempts {programs}")
    if programs:
        print(f"dry run ok first try {first_try} ({first_try * 100 // programs}%), repaired {repaired}, failed {failed}")
    for key, count in sorted(problems.items(), key=lambda kv: -kv[1])[:10]:
        print(f"  {count:3d}  {key}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "logs")
