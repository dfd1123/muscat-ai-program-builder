"""An AMR's maps, goals and pose, read over the AMR service's REST routes (the ones the Move page uses)."""

import json
import math
import urllib.parse
from collections.abc import Callable

GOALS_SHOWN = 80  # ponytail: a map with more goals shows the first 80 in the prompt; all of them are still checked
GOAL_TYPES = ("GOAL",)  # node types a Goal step can go to (ROUTE / ALIGN are waypoints of the paths between them)


class Site:
    """One AMR, read once per turn. What does not answer is unknown (None), and nothing is checked against it."""

    def __init__(self, component: str, get: Callable[[str], dict], alias: str = ""):
        self.component, self.alias, self._get = component, alias or component, get
        self._goals: dict = {}
        self._maps: list | None | bool = False  # False: not read yet
        self._current: str | None | bool = False

    def _ask(self, path: str) -> dict | None:
        try:
            got = self._get(f"/amr/{urllib.parse.quote(self.component)}{path}")
        except Exception as e:  # noqa: BLE001
            print(f"[ai-program] AMR {self.component}{path.split('?')[0]}: {e}", flush=True)
            return None
        return got if isinstance(got, dict) else None

    def maps(self) -> list[str] | None:
        if self._maps is False:
            got = self._ask("/map/list")
            self._maps = None if got is None else [str(m.get("mapName")) for m in got.get("mapList") or [] if isinstance(m, dict) and m.get("mapName")]
        return self._maps or None

    def current(self) -> str | None:
        if self._current is False:
            got = self._ask("/map/current")
            self._current = (got or {}).get("mapName") or None
        return self._current or None

    def goals(self, map_name: str | None) -> list[dict] | None:
        """[{id, name, x, y, rz}] of the map's goal nodes (m, deg), or None when the map cannot be read."""
        if not map_name:
            return None
        if map_name not in self._goals:
            got = self._ask("/map/getTopology?" + urllib.parse.urlencode({"mapName": map_name, "pageSize": 999}))
            nodes = None if got is None or (got.get("result") not in (None, "", "success") and not got.get("nodes")) else got.get("nodes") or []
            self._goals[map_name] = None if nodes is None else [
                {"id": str(n.get("id") or ""), "name": str(n.get("name") or ""), **{k: round(float((n.get("pose") or {}).get(k) or 0), 3) for k in ("x", "y")},
                 "rz": round(math.degrees(float((n.get("pose") or {}).get("rz") or 0)), 1)}
                for n in nodes if isinstance(n, dict) and str(n.get("type") or "").upper() in GOAL_TYPES and (n.get("id") or n.get("name"))]
        return self._goals[map_name]

    def pose(self) -> dict | None:
        """Where the AMR stands now on its map: {map, x, y (m), rz (deg), at (the node it is on, if any)}."""
        got = self._ask("/moveStatus")
        p = (got or {}).get("pose")
        if not isinstance(p, dict):
            return None
        node = (got.get("curNode") or {}).get("name") or (got.get("curNode") or {}).get("id") or None
        return {"map": self.current(), "x": round(float(p.get("x") or 0), 3), "y": round(float(p.get("y") or 0), 3),
                "rz": round(math.degrees(float(p.get("rz") or 0)), 1), **({"at": node} if node else {})}

    def describe(self) -> str:
        """What the model is told about this AMR's map (stable within a map, so the prompt stays cached)."""
        cur, maps = self.current(), self.maps()
        if not cur:
            return (f"AMR {self.alias} ({self.component}): its map could not be read" + (f"; maps on the robot: {', '.join(maps)}" if maps else "")
                    + ". Use the goal names the operator gives as they are.")
        goals = self.goals(cur)
        head = f"AMR {self.alias} ({self.component}) is on map '{cur}'" + (f" (maps on the robot: {', '.join(maps)})" if maps and len(maps) > 1 else "")
        if goals is None:
            return head + ". Its goals could not be read: use the goal names the operator gives as they are."
        if not goals:
            return head + ", which has no goal nodes: a Goal step cannot be built there — move by Target (map x, y, rz) or Linear / Rotate, or ask the operator to add goals on the Move page."
        listed = ", ".join(f"{g['name'] or g['id']} ({g['x']}, {g['y']}, {g['rz']}°)" for g in goals[:GOALS_SHOWN])
        more = f" and {len(goals) - GOALS_SHOWN} more" if len(goals) > GOALS_SHOWN else ""
        return (head + f". Its goals (name (x m, y m, heading)): {listed}{more}. A Goal step names one of these by goal_name, spelled as here "
                "(match what the operator says to these names, in any language or spacing); a place the operator names that is not among them "
                "is not on the map — say so and ask which goal they mean, never invent a goal. Positions given in numbers are a Target, not a Goal. "
                "Goals on another map are not listed here: after a MapLoad of that map, build the Goal by the name the operator gives — the dry run checks it against that map.")


def _walk(steps):
    for n in steps or []:
        if isinstance(n, dict):
            yield n
            yield from _walk(n.get("children"))


def _norm(s: object) -> str:
    return "".join(str(s or "").split()).lower().strip("\"'")


def check(steps: list, site: Site) -> list[str]:
    """MapLoads of maps the robot lacks and Goals not on the map in effect there. A Goal found gets goal_id (a quoted literal,
    as the Program page's Goal form writes it, which reads only the id) and goal_name filled."""
    out, on = [], site.current()
    for n in _walk(steps):
        a = n.get("args") if isinstance(n.get("args"), dict) else {}
        if n.get("command") == "MapLoad":
            want, maps = str(a.get("map_name") or "").strip("\"'"), site.maps()
            if maps is not None and want and want not in maps:
                out.append(f"MapLoad: map '{want}' is not on the robot (maps: {', '.join(maps) or 'none'})")
            on = want or None
        elif n.get("command") == "Goal":
            goals = site.goals(on)
            if goals is None:
                continue
            gid, name = _norm(a.get("goal_id")), _norm(a.get("goal_name"))
            if not gid and not name:
                out.append(f"Goal: no goal named — give goal_name, one of the goals on map '{on}': {', '.join(g['name'] or g['id'] for g in goals[:20]) or 'none'}")
                continue
            hit = next((g for g in goals if (gid and _norm(g["id"]) == gid) or (name and _norm(g["name"]) == name)), None)
            if hit is None:
                said = a.get("goal_name") or a.get("goal_id")
                if isinstance(a.get("goal_id"), str) and a["goal_id"] and not a["goal_id"].strip().startswith(("\"", "'")) and not name:
                    continue  # an expression (a variable holding the goal id): its value is known only when it runs
                out.append(f"Goal: '{said}' is not a goal on map '{on}' (goals: {', '.join(g['name'] or g['id'] for g in goals[:30]) or 'none'}) — "
                           "use one of these, or ask the operator which they mean")
                continue
            n["args"] = {**a, "goal_id": json.dumps(hit["id"], ensure_ascii=False), "goal_name": hit["name"] or a.get("goal_name") or None}
            n["summary"] = f"Move Goal - Goal Id: {n['args']['goal_id']}, Preset: {a.get('preset', 0)}, Method: {a.get('method', 'pp')}"
    return out


def sites(robot: dict | None, get: Callable[[str], dict]) -> dict[str, Site]:
    """{component: Site} for the AMR components of a robot program.robot_info describes (a lone AMR: its robot model)."""
    comps = {c: v for c, v in ((robot or {}).get("components") or {}).items() if isinstance(v, dict)}
    out = {c: Site(c, get, v.get("alias") or "") for c, v in comps.items() if v.get("be_service") == "amr"}
    if not out and (robot or {}).get("be_service") == "amr" and robot.get("robot_model"):
        out[robot["robot_model"]] = Site(robot["robot_model"], get)
    return out


def _demo() -> None:
    topo = {"nodes": [{"id": "N_1", "name": "충전소", "type": "GOAL", "pose": {"x": 1.0, "y": 2.0, "rz": math.pi / 2}},
                      {"id": "N_2", "name": "Line B", "type": "GOAL", "pose": {"x": -3.5, "y": 0.25, "rz": 0}},
                      {"id": "R_1", "name": "r1", "type": "ROUTE", "pose": {"x": 0, "y": 0, "rz": 0}}], "result": "success"}
    answers = {"/amr/QD/map/current": {"mapName": "office"}, "/amr/QD/map/list": {"mapList": [{"mapName": "office"}, {"mapName": "lab"}]},
               "/amr/QD/moveStatus": {"pose": {"x": 1.0, "y": 2.0, "rz": math.pi}, "curNode": {"id": "N_1", "name": "충전소"}}}
    asked = []

    def get(path):
        asked.append(path)
        if path.startswith("/amr/QD/map/getTopology"):
            return topo if "office" in path else {"nodes": [], "result": "success"}
        return answers[path]
    s = sites({"robot_model": "QD", "be_service": "amr", "components": {"QD": {"be_service": "amr", "axes": 0}}}, get)["QD"]
    assert s.goals("office") == [{"id": "N_1", "name": "충전소", "x": 1.0, "y": 2.0, "rz": 90.0}, {"id": "N_2", "name": "Line B", "x": -3.5, "y": 0.25, "rz": 0.0}]
    assert "충전소 (1.0, 2.0, 90.0°)" in s.describe() and "maps on the robot: office, lab" in s.describe()
    assert s.pose() == {"map": "office", "x": 1.0, "y": 2.0, "rz": 180.0, "at": "충전소"}
    steps = [{"command": "Goal", "args": {"goal_name": "line b"}}, {"command": "Repeat", "args": {}, "children": [{"command": "Goal", "args": {"goal_id": '"N_1"'}}]},
             {"command": "Goal", "args": {"goal_id": "next_goal"}}, {"command": "Goal", "args": {"goal_name": "창고"}},
             {"command": "MapLoad", "args": {"map_name": "lab"}}, {"command": "Goal", "args": {"goal_name": "충전소"}}, {"command": "MapLoad", "args": {"map_name": "nope"}}]
    found = check(steps, s)
    assert steps[0]["args"] == {"goal_name": "Line B", "goal_id": '"N_2"'} and steps[1]["children"][0]["args"]["goal_name"] == "충전소"
    assert steps[0]["summary"] == 'Move Goal - Goal Id: "N_2", Preset: 0, Method: pp'
    assert len(found) == 3 and "'창고' is not a goal on map 'office'" in found[0] and "'충전소' is not a goal on map 'lab'" in found[1] and "map 'nope' is not on the robot" in found[2]
    assert asked.count("/amr/QD/map/current") == 1  # read once per turn

    def silent(path):
        raise TimeoutError("no answer")
    quiet = Site("QD", silent)
    assert check([{"command": "Goal", "args": {"goal_name": "어디든"}}], quiet) == [] and quiet.pose() is None and "could not be read" in quiet.describe()
    print("amr ok")


if __name__ == "__main__":
    _demo()
