"""Reach planning for any robot Muscat has a URDF for, with numpy only: its arms, what carries them (a lift, a torso) and a mobile base.

Frames: the robot frame is the URDF root, x forward, y left, z up (mm). TCP poses come out in each arm controller's frame.
Controller joint value -> URDF joint value is degrees to radians for every joint, as the 3D viewer does (a lift in mm is a <mimic> gear).
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

MAX_TARGETS = 12  # ponytail: bounds one call's solve time; a gesture rarely has more strokes
AMR_CLEARANCE = 0.45  # ponytail: the AMR body radius + margin (m) taken when the base has no collision shapes
BASE = ["bx", "by", "byaw"]  # the mobile base's place on the floor, when it may move
APPROACH = {"top": (0, 0, -1)}  # gripper direction in the robot frame; "front" = level, pointing from the robot at the target
POS_TOL, ANG_TOL = 0.5e-3, math.radians(0.5)
ARM_GAP = 0.02  # m kept between two arms' covering spheres: hands that meet (a heart, a handover) end 20-45 mm apart on the surface, room for model error
CLEARANCE = 0.005  # m kept between links that could hit each other (arm vs arm, body, base)
W_BASE, W_SLIDE, W_TURN = 0.5, 0.4, 0.3  # how readily the base and what carries the arms move, against arm joints at 1: lower = moves less
MOVING = ("revolute", "prismatic", "continuous")
POINT_GAP = 0.004  # how much closer the real surfaces can be than the 5 mm-spaced sample points (0.5 mm measured against a dense sampling; 4 mm keeps a margin and stays under CLEARANCE, so a pose the planner clears is never called a hit)
FRAME_TOL = 0.002, math.radians(0.5)  # two readings of an arm's cartesian frame must agree this well
# kept clear of every joint limit (rad; m for a slide): a joint sent to the edge settles just past it and PosHome back there is refused (OVER_BOND)
# ponytail: 0.1 deg — more costs reach where the elbow must fold all the way
EDGE = math.radians(0.1), 0.0001
FLOOR = "(floor)"  # stands in for a link in contacts
FLOOR_TOL = 0.01  # m an arm may dip under it: a part picked right off the table
STEP = math.radians(2.5), 0.02  # rad; m for a slide


def _rot(axis, a):
    x, y, z = axis
    c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[t*x*x + c, t*x*y - s*z, t*x*z + s*y], [t*x*y + s*z, t*y*y + c, t*y*z - s*x], [t*x*z - s*y, t*y*z + s*x, t*z*z + c]])


def _cross(a, b):  # np.cross is slow on single 3-vectors
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def _tf(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = _rot((0, 0, 1), rpy[2]) @ _rot((0, 1, 0), rpy[1]) @ _rot((1, 0, 0), rpy[0])
    T[:3, 3] = xyz
    return T


def _parse(urdf: str) -> dict:
    """{child link: joint} with each moving joint's driver: (var, gain, bias) so that its value = gain * var + bias
    (itself for a plain joint, the joint it mimics — through any chain of mimics — otherwise)."""
    joints = {}
    for j in ET.fromstring(urdf).findall("joint"):
        def attr(tag, key, default="0 0 0"):
            el = j.find(tag)
            return el.get(key, default) if el is not None else default
        lim, mim = j.find("limit"), j.find("mimic")
        free = lim is None or j.get("type") == "continuous" or lim.get("lower") is None or lim.get("upper") is None
        joints[attr("child", "link", "")] = {
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": attr("parent", "link", ""),
            "child": attr("child", "link", ""),
            "origin": _tf([float(v) for v in attr("origin", "xyz").split()], [float(v) for v in attr("origin", "rpy").split()]),
            "axis": np.array([float(v) for v in attr("axis", "xyz", "1 0 0").split()]),
            "lim": (-2 * math.pi, 2 * math.pi) if free or lim is None else (float(lim.get("lower", 0)), float(lim.get("upper", 0))),
            "mimic": None if mim is None else (mim.get("joint"), float(mim.get("multiplier", 1)), float(mim.get("offset", 0))),
        }
    by_name = {j["name"]: j for j in joints.values()}

    def drive(j, seen=()):
        if j["type"] not in MOVING:
            return None
        m = j["mimic"]
        if not m or m[0] not in by_name or m[0] in seen:
            return j["name"], 1.0, 0.0
        up = drive(by_name[m[0]], (*seen, j["name"]))
        return (up[0], m[1] * up[1], m[1] * up[2] + m[2]) if up else None
    for j in joints.values():
        j["var"], j["gain"], j["bias"] = drive(j) or (None, 0.0, 0.0)
    return joints


@dataclass
class Arm:
    name: str  # what the operator and the model call it (from the component's alias)
    component: str
    tcp: str  # the link the controller's tool offset starts from
    points: np.ndarray  # which way the tool points, in the TCP's frame: from the last link out to the TCP (RBY: -z, an RB arm: -y)
    last: str  # the link its last joint moves
    joints: list  # its joints in the controller's order
    carried: list  # other components' joints between the root and this arm, root first
    carriers: list  # their components' names
    anchor: str  # the link the arm hangs from (its cartesian frame rides on it)
    shoulder: str  # the link its first joint sits on
    shoulder_at: np.ndarray  # that joint's place on the link: the shoulder itself
    elbow: str
    elbow_var: str
    links: set = field(default_factory=set)  # everything its first joint moves
    mounts: set = field(default_factory=set)  # fixed links between the anchor and that joint
    gripper: list = field(default_factory=list)  # fixed links past its last joint (the gripper body, the TCP link)


class Model:
    """A robot as the planner sees it. robot: program.robot_info's dict. spheres / points: collision.spheres' output (none = no
    self-collision check). limits {component: [(lo, hi)]} replaces a URDF <limit> known to be loose; set_user_limits narrows it."""

    def __init__(self, urdf: str, robot: dict, spheres: dict | None = None, points: dict | None = None, limits: dict | None = None, log=None):
        self.log = log or (lambda _m: None)
        self.joints = _parse(urdf)
        self.by_name = {j["name"]: j for j in self.joints.values()}
        self.kids: dict = {}
        for j in self.joints.values():
            self.kids.setdefault(j["parent"], []).append(j["child"])
        self.root = next((p for p in self.kids if p not in self.joints), "")
        self.spheres = {k: np.array(v) for k, v in (spheres or {}).items()}
        self.points = {k: np.array(v) for k, v in (points or {}).items()}
        self.limits = {c: [tuple(r) for r in v] for c, v in (limits or {}).items() if v}
        self.user: dict = {}  # component -> the joint limits the operator saved on its controller (Joint Kinematic Limit)
        self.frames: dict = {}  # arm -> its cartesian frame relative to its anchor link, once read off the controller (observe)
        self.pairs: dict = {}  # (arms, base, tools) -> (links, link pairs to keep apart, which pairs are two different arms)
        self._zero: dict = {}
        self._bent: dict = {}
        self._odd: dict = {}  # arm -> how often two readings of its frame disagreed
        comps = {c: v for c, v in ((robot or {}).get("components") or {}).items() if isinstance(v, dict)}
        self.owner: dict = {}  # var -> (component, its place in that component's joint list)
        for cid, c in comps.items():
            for k, n in enumerate(c.get("joints") or []):
                j = self.by_name.get(n)
                if j and j["var"]:
                    self.owner.setdefault(j["var"], (cid, k))
        self.base = next((c for c, v in comps.items() if v.get("be_service") == "amr"), None)
        self.arms: dict[str, Arm] = {}
        self.carriers: dict = {}  # name -> {component, joints (controller order), path (the ones that move an arm, root first)}
        self.name_of: dict = {}
        self.driven: dict = {}  # var -> the joints it moves on the way to some TCP
        for cid, c in comps.items():
            self._add_arm(cid, c)
        # ponytail: a component that carries another arm (a torso with its own TCP) is no target itself: as an arm it would own the other arms' links
        for n in [n for n, a in self.arms.items() if any(set(a.joints) & set(b.carried) for k, b in self.arms.items() if k != n)]:
            self.log(f"{self.arms[n].component} carries other arms: planned as what carries them, its own TCP is not a target")
            del self.arms[n]
        for a in self.arms.values():
            for v in a.carried:
                cid = self.owner[v][0]
                name = self.name_of.get(cid) or self._name(comps[cid].get("alias"), cid, False)
                self.name_of[cid] = name
                car = self.carriers.setdefault(name, {"component": cid, "joints": [(self.by_name.get(n) or {}).get("var") for n in comps[cid].get("joints") or []], "path": []})
                if v not in car["path"]:
                    car["path"].append(v)
                if name not in a.carriers:
                    a.carriers.append(name)
        trunk = {l for a in self.arms.values() for l in self._up(a.tcp)}
        limbs = {l for a in self.arms.values() for l in a.links | a.mounts}
        self._shoulder = {n: (self.zero(a.shoulder) @ a.shoulder_at)[:3, 3] for n, a in self.arms.items()}  # every joint at 0
        z = lambda link: float(self.zero(link)[2, 3])  # noqa: E731
        tips = [l for l in self._links() if not self.kids.get(l) and l not in limbs and l not in trunk]
        top = max(tips, key=z, default=None)
        # a head: something that sticks up from what carries the arms, above where they hang from
        self.head = top if top and self.arms and z(top) > max(z(a.anchor) for a in self.arms.values()) + 0.05 else None
        self.head_links = {l for l in self._up(self.head) if l not in trunk} if self.head else set()
        # the underside of the root, unless the arm hangs below it at rest (a humanoid's arm modelled on its own)
        under = lambda l: float((self.points[l][:, :3] @ self.zero(l)[2, :3]).min() + self.zero(l)[2, 3]) if l in self.points else z(l)  # noqa: E731
        bottom = min((under(l) for l in self.points if self.rigid(l) == self.root), default=0.0)
        self.floor = bottom if self.arms and all(under(l) > bottom for a in self.arms.values() for l in a.links) else None
        self.mounted = self.floor is not None and not self.base and not self.carriers  # may be on a pedestal
        self.drop = 0.0  # m of free space under the mounting surface (a pedestal), as the operator said

    def _name(self, alias, cid, arm):
        n = (alias or "").strip().lower()
        if arm and n.endswith(" arm"):
            n = n[:-4].strip()
        return n if n and n not in self.name_of.values() else cid

    def _links(self):
        return [self.root, *self.joints]

    def _up(self, link):
        """link and every link above it."""
        out = [link]
        while link in self.joints:
            link = self.joints[link]["parent"]
            out.append(link)
        return out

    def chain(self, link):
        """The joints from the root to link."""
        return [self.joints[l] for l in self._up(link)[-2::-1]]

    def rigid(self, link):
        """The link a group joined by fixed joints hangs from."""
        while link in self.joints and self.joints[link]["type"] == "fixed":
            link = self.joints[link]["parent"]
        return link

    def under(self, link):
        out, todo = set(), [link]
        while todo:
            l = todo.pop()
            out.add(l)
            todo += self.kids.get(l, [])
        return out

    def zero(self, link):
        """link's frame with every joint at 0."""
        if link not in self._zero:
            T = np.eye(4)
            for j in self.chain(link):
                T = T @ j["origin"]
                if j["var"] and j["bias"]:
                    T = T @ Body.motion(j, j["bias"])
            self._zero[link] = T
        return self._zero[link]

    def _add_arm(self, cid, c):
        tcp_joints, mapper = c.get("tcp_joints") or [], c.get("joints") or []
        if len(tcp_joints) != 1 or not mapper:
            if len(tcp_joints) > 1:
                self.log(f"{cid} has {len(tcp_joints)} TCPs in one component: not planned")  # ponytail: one arm per component; a whole-body component (RBY1) needs its own command set first
            return
        tj = self.by_name.get(tcp_joints[0])
        own = [(self.by_name.get(n) or {}).get("var") for n in mapper]
        if tj is None or not all(own):
            self.log(f"{cid}: the URDF lacks {tcp_joints[0] if tj is None else [n for n, v in zip(mapper, own) if not v]}: not planned")
            return
        path = [j for j in self.chain(tj["child"]) if j["var"]]
        mine = [j for j in path if j["var"] in own]
        if not mine or any(self.owner.get(v, (cid,))[0] != cid for v in own):
            return
        for j in path:
            if j["name"] not in [d["name"] for d in self.driven.setdefault(j["var"], [])]:
                self.driven[j["var"]].append(j)
        shoulder = mine[0]["parent"]
        anchor = self.rigid(shoulder)
        at = lambda j: (self.zero(j["parent"]) @ j["origin"])[:3, 3]  # noqa: E731
        s, t = at(mine[0]), self.zero(tj["child"])[:3, 3]
        # the elbow: the joint that splits shoulder-to-TCP most evenly (the first of equals)
        split = [round(min(float(np.linalg.norm(at(j) - s)), float(np.linalg.norm(t - at(j)))), 6) for j in mine[1:]] or [0.0]
        elbow = (mine[1:] or mine)[split.index(max(split))]
        name = self._name(c.get("alias"), cid, True)
        self.name_of[cid] = name
        last = mine[-1]["child"]
        out = np.linalg.inv(self.zero(last)) @ self.zero(tj["child"])  # the TCP as the last moving link sees it
        reach_out = float(np.linalg.norm(out[:3, 3]))
        # ponytail: a TCP sitting on the last link's origin says nothing about direction: -z is taken, as most of these arms have it
        points = out[:3, :3].T @ out[:3, 3] / reach_out if reach_out > 1e-6 else np.array([0.0, 0.0, -1.0])
        rigid_below = [l for l in self.under(last) if l != last and self.rigid(l) == self.rigid(last)]
        self.arms[name] = Arm(
            name=name, component=cid, tcp=tj["child"], points=points, last=last, joints=own,
            carried=list(dict.fromkeys(j["var"] for j in path if j["var"] not in own and j["var"] in self.owner)), carriers=[],
            anchor=anchor, shoulder=shoulder, shoulder_at=mine[0]["origin"], elbow=elbow["child"], elbow_var=elbow["var"],
            links=self.under(mine[0]["child"]), mounts=set(self._up(shoulder)[:self._up(shoulder).index(anchor)]),
            gripper=sorted(rigid_below),
        )

    def set_user_limits(self, component, lims):
        """The operator's joint limits on a controller, read after the model was built: what was worked out from the old ranges goes."""
        self.user[component] = [tuple(r) for r in lims]
        self.pairs.clear()
        self._bent.clear()

    def mapper(self, name):
        """A named part's joints (vars) in its controller's order; None where the URDF has no such joint."""
        return self.arms[name].joints if name in self.arms else self.carriers[name]["joints"]

    def limit(self, var):
        """(lo, hi) of a joint in URDF units: its mechanical range (limits, else the URDF's <limit>) inside the operator's
        own limit on the controller, when that was read — the controller refuses a target outside either."""
        cid, k = self.owner.get(var, (None, 0))
        given = lambda lims: (math.radians(lims[k][0]), math.radians(lims[k][1])) if k < len(lims) and lims[k][0] < lims[k][1] else None  # noqa: E731
        lo, hi = given(self.limits.get(cid) or []) or self.by_name[var]["lim"]
        soft = given(self.user.get(cid) or [])
        if soft and max(lo, soft[0]) < min(hi, soft[1]):
            lo, hi = max(lo, soft[0]), min(hi, soft[1])
        return lo, hi

    def ranges(self, name):
        """A carrier's moving joints' ranges as its controller takes them."""
        return [[round(math.degrees(v), 1) for v in self.limit(var)] for var in self.mapper(name) if var in self.carriers[name]["path"]]

    def slides(self, var):
        """Metres the arms move per unit of var when it is a sliding joint (through its gears), else 0."""
        js = self.driven.get(var) or []
        return sum(abs(j["gain"]) for j in js) if js and all(j["type"] == "prismatic" for j in js) else 0.0

    def labels(self, name):
        """[(what it does, unit)] for a carrier's moving joints, read off their axes: lift mm, yaw / pitch / roll deg."""
        out = []
        for var in self.mapper(name):
            if var not in self.carriers[name]["path"]:
                continue
            j = self.driven[var][0]
            axis = np.abs((self.zero(j["parent"]) @ j["origin"])[:3, :3] @ j["axis"])
            k = int(axis.argmax())
            out.append((("slide x", "slide y", "lift")[k], "mm") if self.slides(var) else (("roll", "pitch", "yaw")[k], "deg"))
        seen: dict = {}  # several joints doing the same thing are told apart by their order: pitch 1, pitch 2
        many = {w for w, _ in out if [x for x, _ in out].count(w) > 1}
        return [(f"{w} {seen.setdefault(w, []).append(1) or len(seen[w])}" if w in many else w, u) for w, u in out]

    def describe(self, name, values):
        return ", ".join(f"{what} {v:.0f}{' mm' if unit == 'mm' else '°'}" for (what, unit), v in zip(self.labels(name), self.held(name, values)))

    def held(self, name, values):
        """A carrier's moving joints' values out of its controller-order list."""
        vals = [] if values is None else list(values)
        return [float(vals[k]) if k < len(vals) else 0.0 for k, var in enumerate(self.mapper(name)) if var in self.carriers[name]["path"]]

    def arm(self, said):
        """The arm a target names (its name, alias-like spelling or component id); the only arm when none is named."""
        if said is None and len(self.arms) == 1:
            return next(iter(self.arms))
        s = str(said or "").strip().lower()
        for n, a in self.arms.items():
            if s in (n.lower(), a.component.lower(), n.lower() + " arm"):
                return n
        raise ValueError(f"each target needs arm, one of {list(self.arms)}")

    def part(self, link):
        """What a link is called in a message: '<arm> gripper', '<arm> arm', 'head', the carrier that moves it, or 'base'."""
        if link == FLOOR:
            return "surface the robot is mounted on" if self.mounted and not self.drop else "floor"
        for n, a in self.arms.items():
            if link in a.gripper:
                return f"{n} gripper"
            if link in a.links or link in a.mounts:
                return f"{n} arm"
        if link in self.head_links:
            return "head"
        for l in self._up(link):
            var = (self.joints.get(l) or {}).get("var")
            if var in self.owner:
                return self.name_of.get(self.owner[var][0], "base")
        return "base"

    def side(self, link):
        """The arm a link is part of, or None."""
        return next((n for n, a in self.arms.items() if link in a.links or link in a.mounts), None)

    def outside(self, arm):
        """The links an arm swings against when what carries it moves: everything that does not ride on its anchor."""
        return {*self._links(), FLOOR} - self.under(self.arms[arm].anchor)

    def inward(self, arm):
        """Level direction from an arm across at the other arm(s), in the robot frame; None for a lone arm."""
        others = [s for n, s in self._shoulder.items() if n != arm]
        if not others:
            return None
        v = np.mean(others, axis=0) - self._shoulder[arm]
        v[2] = 0
        n = float(np.linalg.norm(v))
        return None if n < 1e-6 else tuple(float(x) for x in np.round(v / n, 9))

    def mirror(self, a, b):
        """Signs s with b's joints = s * a's joints making b the mirror image of a, when the two arms are mirror images of
        each other (in the plane halfway between their shoulders, every joint at 0); None when they are not."""
        A = [j for j in self.chain(self.arms[a].tcp) if j["var"] in self.arms[a].joints]
        B = [j for j in self.chain(self.arms[b].tcp) if j["var"] in self.arms[b].joints]
        if len(A) != len(B) or [j["var"] for j in A] != self.arms[a].joints or [j["var"] for j in B] != self.arms[b].joints:
            return None
        frame = lambda j: self.zero(j["parent"]) @ j["origin"]  # noqa: E731
        sa, sb = frame(A[0])[:3, 3], frame(B[0])[:3, 3]
        if np.linalg.norm(sb - sa) < 1e-6:
            return None
        n = (sb - sa) / np.linalg.norm(sb - sa)
        S, mid = np.eye(3) - 2 * np.outer(n, n), (sa + sb) / 2
        signs = []
        for ja, jb in zip(A, B):
            Ta, Tb = frame(ja), frame(jb)
            if np.linalg.norm(S @ (Ta[:3, 3] - mid) + mid - Tb[:3, 3]) > 1e-3:
                return None
            xa, xb = S @ (Ta[:3, :3] @ ja["axis"]), Tb[:3, :3] @ jb["axis"]  # a turn's axis mirrors with its sign flipped
            if np.linalg.norm(xa + xb) < 1e-3:
                signs.append(1)
            elif np.linalg.norm(xa - xb) < 1e-3:
                signs.append(-1)
            else:
                return None
        return np.array(signs)

    def bent(self, arm):
        """An arm's natural posture as offsets from every joint at 0: the elbow bent 60° toward the front (away from the
        straight-arm singularity) and, for an arm at the body's side, opened 20° outward. Solutions near it are preferred."""
        if arm not in self._bent:
            a, body = self.arms[arm], Body(self, [arm])
            q0, idx, out = np.clip(np.zeros(len(body.names)), body.lo, body.hi), body.own[arm], np.zeros(len(self.arms[arm].joints))
            e = a.joints.index(a.elbow_var)

            def moved(k, v, link):
                q = q0.copy()
                q[idx[k]] += v
                return None if not body.lo[idx[k]] <= q[idx[k]] <= body.hi[idx[k]] else body.fk(q, link)[:3, 3]
            bend = min(math.radians(60), 0.5 * max(abs(body.lo[idx[e]]), abs(body.hi[idx[e]])))
            tries = [(p[0], s) for s in (bend, -bend) for p in [moved(e, s, a.tcp)] if p is not None]
            if tries:
                out[e] = max(tries)[1]
            y = float(self._shoulder[arm][1])
            if abs(y) > 0.05:  # ponytail: "the side" is y in the robot frame — a robot whose arms sit front and back gets no opening
                home = body.fk(q0, a.elbow)[:3, 3]
                out_by = [((p[1] - home[1]) * math.copysign(1, y), k, s) for k in range(e) for s in (math.radians(20), -math.radians(20))
                          for p in [moved(k, s, a.elbow)] if p is not None]
                far = max(out_by, default=None)
                if far and far[0] > 1e-3:
                    out[far[1]] = far[2]
            self._bent[arm] = out
        return self._bent[arm]

    def observe(self, arm, joints_deg, cartesian, tool=None):
        """Read an arm's cartesian frame off one controller reading (its joints and the TCP pose it reports for them).
        Kept from then on; a later reading that disagrees means the model and the controller differ: the frame is dropped
        (the arm is then planned in joints only). Returns whether the frame is known."""
        if self.frames.get(arm, 0) is None or len(joints_deg or []) < len(self.arms[arm].joints) or len(cartesian or []) < 6:
            return self.frames.get(arm) is not None
        body = Body(self, [arm], tools={arm: tool} if tool else None)
        q = body.pose({arm: joints_deg})
        rel = np.linalg.inv(body.fk(q, self.arms[arm].anchor)) @ body.tcp(q, arm) @ np.linalg.inv(_pose_T(cartesian))
        seen = self.frames.get(arm)
        if seen is None:
            self.frames[arm] = rel
        elif np.linalg.norm(rel[:3, 3] - seen[:3, 3]) > FRAME_TOL[0] or np.linalg.norm(_rotvec(rel[:3, :3] @ seen[:3, :3].T)) > FRAME_TOL[1]:
            # one reading was off (a tool changed in between) or the URDF is not this arm: unknown until read again, given up the third time
            self._odd[arm] = self._odd.get(arm, 0) + 1
            self.log(f"{arm}: the TCP the controller reports does not match the URDF ({np.linalg.norm(rel[:3, 3] - seen[:3, 3]) * 1000:.1f} mm apart between two readings): planned in joints only"
                     + (" from now on" if self._odd[arm] > 2 else " until it is read again"))
            if self._odd[arm] > 2:
                self.frames[arm] = None
            else:
                del self.frames[arm]
        return self.frames.get(arm) is not None

    def facts(self):
        """What the model is told about this robot's reach (ai.plan_reach_tool)."""
        arms = {}
        for n, a in self.arms.items():
            body = Body(self, [n])
            s, e, t = self._shoulder[n], self.zero(a.elbow)[:3, 3], self.zero(a.tcp)[:3, 3]
            i = body.index[a.elbow_var]
            arms[n] = {"component": a.component, "joints": len(a.joints), "upper_mm": round(float(np.linalg.norm(e - s)) * 1000), "fore_mm": round(float(np.linalg.norm(t - e)) * 1000),
                       "elbow_deg": round(math.degrees(max(abs(v) for v in self.limit(a.elbow_var)))), "reach_mm": list(body.reach_mm(n)), "carriers": a.carriers,
                       "shoulder_mm": [round(float(v) * 1000) for v in body.shoulder(body.zeros(), n)]}  # at rest
        carriers = {n: {"component": c["component"], "joints": [f"{what} {unit}" for what, unit in self.labels(n)], "ranges": self.ranges(n), "size": len(c["joints"])} for n, c in self.carriers.items()}
        return {"arms": arms, "carriers": carriers, "base": self.base, "head": bool(self.head), "collision": bool(self.spheres)}


def _bound(s):
    """One sphere around a link's spheres, to skip far pairs cheaply."""
    c = (s[:, :3].min(0) + s[:, :3].max(0)) / 2
    return np.array([*c, float((np.linalg.norm(s[:, :3] - c, axis=1) + s[:, 3]).max())])


def _tool_spheres(box):
    """Spheres covering the controller's tool box [type 1 sphere | 2 capsule | 3 box, x, y, z mm, rx, ry, rz deg, size...] in the flange frame.
    Sizes as the controller (and nexus) take them: sphere [diameter], capsule [diameter, -, length along y], box [x, y, z]."""
    kind, f = int(box[0]), np.array(box[1:10], dtype=float) / 1000
    T = _tf(f[:3], np.radians(np.array(box[4:7], dtype=float)))
    if kind == 1:
        local = np.array([[0, 0, 0, f[6] / 2]])
    elif kind == 2:
        n = max(2, math.ceil(f[8] / (f[6] / 2)) + 1)
        local = np.array([[0, y, 0, f[6] / 2] for y in np.linspace(-f[8] / 2, f[8] / 2, n)])
    elif kind == 3:
        size = f[6:9]
        n = np.maximum(1, np.ceil(size / 0.06)).astype(int)
        cell = size / n
        grid = np.stack(np.meshgrid(*[(np.arange(k) + 0.5) * c - s / 2 for k, c, s in zip(n, cell, size)], indexing="ij"), -1).reshape(-1, 3)
        local = np.hstack([grid, np.full((len(grid), 1), np.linalg.norm(cell) / 2)])
    else:
        raise ValueError(f"unknown tool box type {kind}")
    return np.hstack([local[:, :3] @ T[:3, :3].T + T[:3, 3], local[:, 3:]])


class Body:
    """The joints one plan moves, in URDF units: [bx, by, byaw when the base may move], what carries the arms (root first),
    then each arm's joints in its controller's order. Arms left out are not posed (their links are skipped)."""

    def __init__(self, model: Model, arms, base=False, tools=None):
        """tools: per arm the controller's active tool {tcp: [x, y, z mm, rx, ry, rz deg] from the flange, box: [type, 9 box values] or None}."""
        m = self.m = model
        self.arms = list(arms)
        self.base = base
        tools = {a: (tools or {}).get(a) or {} for a in self.arms}
        self.tool = {a: _tf(np.array(t["tcp"][:3]) / 1000, np.radians(t["tcp"][3:6])) if t.get("tcp") else np.eye(4) for a, t in tools.items()}
        # a tool that is turned or sticks out sideways points where it reaches from the last link, not where the bare flange did
        self.point = {}
        for a in self.arms:
            out = np.linalg.inv(m.zero(m.arms[a].last)) @ m.zero(m.arms[a].tcp) @ self.tool[a]
            d = float(np.linalg.norm(out[:3, 3]))
            self.point[a] = out[:3, :3].T @ out[:3, 3] / d if d > 1e-6 else m.arms[a].points
        self.spheres = {**m.spheres, **{m.arms[a].tcp: _tool_spheres(t["box"]) for a, t in tools.items() if t.get("box")}}
        self.points = {k: v for k, v in m.points.items() if self.spheres.get(k) is m.spheres.get(k)}  # a tool box is its spheres
        self.bounds = {k: _bound(v) for k, v in self.spheres.items()}
        self.tool_key = tuple(str(tools[a].get("box")) for a in self.arms)
        carried = list(dict.fromkeys(v for a in self.arms for v in m.arms[a].carried))
        names = (BASE if base else []) + carried + [v for a in self.arms for v in m.arms[a].joints]
        lims = ([(-10, 10), (-10, 10), (-4 * math.pi, 4 * math.pi)] if base else []) + [m.limit(v) for v in names[3 if base else 0:]]
        self.names = names
        self.index = {n: i for i, n in enumerate(names)}
        self.own = {a: [self.index[v] for v in m.arms[a].joints] for a in self.arms}
        self.carried = [self.index[v] for v in carried]
        # a sliding joint is solved in metres whatever its gearing, so a step (and a weight) means the same for every robot
        self.scale = np.array([1.0] * (3 if base else 0) + [m.slides(v) or 1.0 for v in names[3 if base else 0:]])
        lo, hi = np.array([l for l, _ in lims]), np.array([h for _, h in lims])
        edge = np.array([0.0] * (3 if base else 0) + [EDGE[1] / m.slides(v) if m.slides(v) else EDGE[0] for v in names[3 if base else 0:]])
        edge = np.where(hi - lo > 4 * edge, edge, 0.0)  # a joint with hardly any range keeps all of it
        self.lo, self.hi = lo + edge, hi - edge
        self.range = lo, hi  # the whole range: where a joint the operator holds may be
        self._foot = None
        self.weight = np.array([W_BASE] * (3 if base else 0) + [W_SLIDE if m.slides(v) else W_TURN for v in carried] + [1.0] * (len(names) - len(carried) - (3 if base else 0)))

    def zeros(self):
        """The rest posture: what carries the arms upright (a slide mid-way), each arm in its natural posture (Model.bent)."""
        q = np.clip(np.zeros(len(self.names)), self.lo, self.hi)
        for i in self.carried:
            if self.scale[i] != 1.0:
                q[i] = (self.lo[i] + self.hi[i]) / 2
        for a in self.arms:
            q[self.own[a]] = np.clip(q[self.own[a]] + self.m.bent(a), self.lo[self.own[a]], self.hi[self.own[a]])
        return q

    def pose(self, values):
        """q from joint values as the controllers take them, {arm or carrier name: [values]}; what is not given stays 0."""
        q = np.zeros(len(self.names))
        for name, vals in values.items():
            if vals is None or (name not in self.m.arms and name not in self.m.carriers):
                continue
            for k, var in enumerate(self.m.mapper(name)):
                i = self.index.get(var)
                if i is not None and k < len(vals):
                    q[i] = math.radians(vals[k])
        return q

    def values(self, q, name):
        """A named part's joint values as its controller takes them (joints this plan does not move: 0)."""
        return [round(math.degrees(q[self.index[var]]), 2) if var in self.index else 0.0 for var in self.m.mapper(name)]

    def fk(self, q, link) -> np.ndarray:
        return self._walk(q, link, False)[0]

    def shoulder(self, q, arm) -> np.ndarray:
        """Where an arm's shoulder (its first joint) is."""
        a = self.m.arms[arm]
        return (self.fk(q, a.shoulder) @ a.shoulder_at)[:3, 3]

    def fk_jacobian(self, q, link) -> tuple[np.ndarray, np.ndarray]:
        T, J = self._walk(q, link, True)
        assert J is not None
        return T, J

    def _value(self, q, j):
        """(joint value, the variable moving it or None) of a moving joint; None for a fixed one."""
        if not j["var"]:
            return None
        i = self.index.get(j["var"])
        return (0.0 if i is None else q[i] * j["gain"]) + j["bias"], i

    @staticmethod
    def motion(j, v):
        M = np.eye(4)
        if j["type"] == "prismatic":
            M[:3, 3] = j["axis"] * v
        else:
            M[:3, :3] = _rot(j["axis"], v)
        return M

    def _walk(self, q, link, jacobian):
        T = _tf((q[0], q[1], 0), (0, 0, q[2])) if self.base else np.eye(4)
        cols = []
        for j in self.m.chain(link):
            T = T @ j["origin"]
            vi = self._value(q, j)
            if vi is None:
                continue
            v, i = vi
            if jacobian and i is not None:
                cols.append((i, j["gain"], j["type"] == "prismatic", T[:3, :3] @ j["axis"], T[:3, 3].copy()))
            if v:
                T = T @ self.motion(j, v)
        if not jacobian:
            return T, None
        J = np.zeros((6, len(q)))
        p = T[:3, 3]
        if self.base:
            J[0, 0], J[1, 1] = 1, 1
            J[:3, 2] = _cross((0, 0, 1), p - (q[0], q[1], 0))
            J[5, 2] = 1
        for i, k, prismatic, z, o in cols:
            J[:3, i] += k * (z if prismatic else _cross(z, p - o))
            if not prismatic:
                J[3:, i] += k * z
        return T, J

    def tcp(self, q, arm):
        return self.fk(q, self.m.arms[arm].tcp) @ self.tool[arm]

    def aim(self, X, arm):
        """Which way the tool points (robot frame) when its TCP is at X."""
        return X[:3, :3] @ self.point[arm]

    def tcp_jacobian(self, q, arm):
        T, J = self.fk_jacobian(q, self.m.arms[arm].tcp)
        X = T @ self.tool[arm]
        J = J.copy()
        J[:3] += np.cross(J[3:].T, X[:3, 3] - T[:3, 3]).T
        return X, J

    def reach_mm(self, arm):
        """(nearest, farthest) the TCP can be from its shoulder as the elbow bends through its range (the other joints at 0)."""
        a, i = self.m.arms[arm], self.index[self.m.arms[arm].elbow_var]
        out, (lo, hi) = [], self.m.limit(a.elbow_var)
        for bend in np.linspace(max(lo, -math.pi), min(hi, math.pi), 73):  # every 5 deg or finer: an elbow free to fold right back is nearest in between
            q = np.zeros(len(self.names))
            q[i] = bend
            out.append(round(float(np.linalg.norm(self.tcp(q, arm)[:3, 3] - self.shoulder(q, arm))) * 1000))
        return min(out), max(out)

    def top_mm(self, arm):
        """The highest the TCP can get: its shoulder with every slide at its top, plus the straight arm."""
        q = np.zeros(len(self.names))
        for i in self.carried:
            if self.scale[i] != 1.0:
                q[i] = self.hi[i]
        return round(float(self.shoulder(q, arm)[2]) * 1000) + self.reach_mm(arm)[1]

    def gripper_mm(self, arm):
        """How far the gripper (and a tool box) reaches past the TCP along its pointing direction; 0 without collision shapes."""
        q = self.zeros()
        links = [k for k in self.m.arms[arm].gripper if k in self.spheres]
        T = self.frames(q, links)
        X = self.tcp(q, arm)
        far = [float(((self.spheres[k][:, :3] @ T[k][:3, :3].T + T[k][:3, 3] - X[:3, 3]) @ self.aim(X, arm)).max()) for k in links]
        return round(max(far, default=0) * 1000)

    def arm_frame(self, q, arm):
        """The frame the arm's controller gives cartesian poses in, or None while it has not been read (Model.observe)."""
        rel = self.m.frames.get(arm)
        return None if rel is None else self.fk(q, self.m.arms[arm].anchor) @ rel

    def frames(self, q, links):
        base = _tf((q[0], q[1], 0), (0, 0, q[2])) if self.base else np.eye(4)
        out = {}

        def at(link):
            if link not in out:
                j = self.m.joints.get(link)
                if j is None:
                    out[link] = base
                else:
                    vi = self._value(q, j)
                    T = at(j["parent"]) @ j["origin"]
                    out[link] = T if vi is None or not vi[0] else T @ self.motion(j, vi[0])
            return out[link]
        for link in links:
            at(link)
        return out

    def along(self, q, link, p, n, cache):
        """How joint motion moves point p of link along n: the row n . dp/dq."""
        if link == FLOOR:
            return np.zeros(len(q))
        if link not in cache:
            cache[link] = self.fk_jacobian(q, link)
        T, J = cache[link]
        return n @ J[:3] + _cross(p - T[:3, 3], n) @ J[3:]

    def _pairs(self):
        """Link pairs that may hit each other: one of them on a planned arm, not parent and child, and not within CLEARANCE in
        nearly every random pose (neighbours that always sit that close, as MoveIt's always-in-collision rule).
        Links of an arm left out of the plan are skipped (their pose is unknown)."""
        m, key = self.m, (tuple(self.arms), self.base, self.tool_key)
        if key not in m.pairs:
            links = [k for k in self.spheres if not any(k in a.links for n, a in m.arms.items() if n not in self.arms)]
            mine = {k for k in links if any(k in m.arms[a].links for a in self.arms)}

            def joined(a, b):  # same rigid group, or one moving joint between the groups
                ra, rb = m.rigid(a), m.rigid(b)
                up = lambda r: m.rigid(m.joints[r]["parent"]) if r in m.joints else None  # noqa: E731
                return ra == rb or up(ra) == rb or up(rb) == ra

            pairs = [(i, j) for i, a in enumerate(links) for j, b in enumerate(links) if i < j and (a in mine or b in mine) and not joined(a, b)]
            side = [m.side(k) for k in links]
            cross = lambda ps: np.array([side[i] is not None and side[j] is not None and side[i] != side[j] for i, j in ps], dtype=bool)  # noqa: E731
            m.pairs[key] = links, np.array(pairs), cross(pairs)
            rng, n, close = np.random.default_rng(0), 200, {}
            for _ in range(n):
                for a, _, b, _, _ in self.contacts(rng.uniform(self.lo, self.hi), exact=False):
                    close[a, b] = close.get((a, b), 0) + 1
            pairs = [(i, j) for i, j in pairs if close.get((links[i], links[j]), 0) < 0.9 * n]
            m.pairs[key] = links, np.array(pairs), cross(pairs)
        return m.pairs[key]

    def contacts(self, q, margin=CLEARANCE, exact=True, across=None):
        """[(link a, point a, link b, point b, gap m)] for each link pair closer than margin, at its closest spheres (robot frame).
        across: the margin between two arms instead (ARM_GAP where a pose is planned); margin when None."""
        floor = self._floor_hits(q, margin)
        links, pairs, cross = self._pairs()
        if not len(pairs):  # no collision shapes for this robot
            return floor
        margins = np.where(cross, margin if across is None else across, margin)
        T = self.frames(q, links)
        M = np.array([T[k] for k in links])
        B = np.array([self.bounds[k] for k in links])
        c = np.einsum("nij,nj->ni", M[:, :3, :3], B[:, :3]) + M[:, :3, 3]
        ia, ib = pairs[:, 0], pairs[:, 1]
        near = np.linalg.norm(c[ia] - c[ib], axis=1) - B[ia, 3] - B[ib, 3] < margins
        world, out = {}, []
        for (i, j), margin in zip(pairs[near], margins[near]):
            a, b = links[i], links[j]
            for k in (a, b):
                if k not in world:
                    world[k] = self.spheres[k][:, :3] @ T[k][:3, :3].T + T[k][:3, 3]
            ra, rb = self.spheres[a][:, 3], self.spheres[b][:, 3]
            ka = np.flatnonzero(np.linalg.norm(world[a] - c[j], axis=1) - ra < B[j, 3] + margin)  # spheres that can reach the other link at all
            kb = np.flatnonzero(np.linalg.norm(world[b] - c[i], axis=1) - rb < B[i, 3] + margin)
            if not len(ka) or not len(kb):
                continue
            pa, pb = world[a][ka], world[b][kb]
            d = _dist(pa, pb) - ra[ka][:, None] - rb[kb][None]
            u, v = np.unravel_index(d.argmin(), d.shape)
            if d[u, v] >= margin:
                continue
            if exact and a in self.points and b in self.points:  # the spheres bulge out of the surface (up to a few cm): is the real gap that small?
                su, sv = np.nonzero(d < margin)
                qa = self.points[a][np.isin(self.points[a][:, 3], ka[su])][:, :3] @ T[a][:3, :3].T + T[a][:3, 3]
                qb = self.points[b][np.isin(self.points[b][:, 3], kb[sv])][:, :3] @ T[b][:3, :3].T + T[b][:3, 3]
                if _dist(qa, qb).min() - POINT_GAP >= margin:
                    continue
            # the spheres' gap and points: signed (how deep), and a push direction that holds inside the other link
            out.append((a, pa[u], b, pb[v], float(d[u, v])))
        return out + floor

    def _floor_hits(self, q, margin):
        # ponytail: a tool box counts by its TCP only; its covering spheres would keep the tool off a table it works on
        m = self.m
        if m.floor is None:
            return []
        level, out = m.floor - FLOOR_TOL - m.drop, []
        for a in self.arms:
            T = self.frames(q, m.arms[a].links)
            for k in m.arms[a].links:
                c, r = (self.bounds[k][:3], self.bounds[k][3]) if k in self.points else (np.zeros(3), 0.0)
                if T[k][2, :3] @ c + T[k][2, 3] - r - level >= margin and k != m.arms[a].tcp:
                    continue
                P = self.points[k][:, :3] if k in self.points else np.zeros((1, 3))
                p = P[(P @ T[k][2, :3]).argmin()] @ T[k][:3, :3].T + T[k][:3, 3]
                tip = self.tcp(q, a)[:3, 3] if k == m.arms[a].tcp else p
                p = tip if tip[2] < p[2] else p
                if p[2] - level < margin:
                    out.append((k, p, FLOOR, np.array([p[0], p[1], p[2] - 1.0]), float(p[2] - level)))  # pushed straight up
        return out

    def steps(self, a, b):
        far = np.abs(b - a) * self.scale
        return np.linspace(0, 1, max(10, math.ceil(float((far / np.where(self.scale != 1.0, STEP[1], STEP[0])).max()))) + 1)[1:]

    def unwound(self, q, rest):
        """The same pose with each arm joint on the turn nearest rest."""
        q = q.copy()
        for i in (i for a in self.arms for i in self.own[a]):
            js = self.m.driven.get(self.names[i]) or []
            if js and all(j["type"] != "prismatic" and abs(j["gain"]) == 1 for j in js):
                turns = [v for v in q[i] + 2 * math.pi * np.arange(-2, 3) if self.lo[i] <= v <= self.hi[i]]
                q[i] = min(turns, key=lambda v: abs(v - rest[i]), default=q[i])
        return q

    def footprint(self):
        """How near a target the mobile base's centre may come (m): how far its body reaches forward or sideways, plus a margin.
        ponytail: not its back — the arms work in front, so the base never backs into what it reaches for."""
        if self._foot is None:
            far = 0.0
            for k in (k for k in self.m.spheres if self.m.rigid(k) == self.m.root):
                P, r = self.m.spheres[k][:, :3] @ self.m.zero(k)[:3, :3].T + self.m.zero(k)[:3, 3], self.m.spheres[k][:, 3]
                far = max(far, float((P[:, 0] + r).max()), float((np.abs(P[:, 1]) + r).max()))
            self._foot = far + 0.05 if far else AMR_CLEARANCE
        return self._foot


def _dist(pa, pb):
    d2 = (pa * pa).sum(1)[:, None] + (pb * pb).sum(1)[None] - 2 * pa @ pb.T
    return np.sqrt(np.maximum(d2, 0))


def _across(model, hit):
    """The contact is between two different arms."""
    a, b = model.side(hit[0]), model.side(hit[2])
    return a is not None and b is not None and a != b


def _what(model, hits):
    return ", ".join(sorted({" - ".join(sorted((model.part(h[0]), model.part(h[2])))) for h in hits}))


def _errors(body, q, tasks):
    m = body.m
    rows, errs, pe, ae = [], [], 0.0, 0.0
    for t in tasks:
        T, J = body.tcp_jacobian(q, t["arm"])
        e = t["pos"] - T[:3, 3]
        rows.append(J[:3])
        errs.append(e)
        pe = max(pe, float(np.linalg.norm(e)))
        if t["dir"] is not None:
            d = body.aim(T, t["arm"])
            P = np.eye(3) - np.outer(d, d)  # spinning about the gripper axis is free
            rows.append(P @ J[3:] * 0.3)
            errs.append(np.cross(d, t["dir"]) * 0.3)
            ae = max(ae, math.acos(max(-1.0, min(1.0, float(d @ t["dir"])))))
        if body.base:  # keep the base's body out of whatever the target sits on: push it back while it is too close
            v = q[:2] - t["pos"][:2]
            dist, keep = float(np.linalg.norm(v)), body.footprint()
            if dist < keep:
                row = np.zeros(len(q))
                row[:2] = v / dist if dist > 1e-9 else (1, 0)
                rows.append(row[None])
                errs.append(np.array([keep - dist]))
                pe = max(pe, keep - dist)
    cache: dict = {}
    for t in tasks:  # a light pull of the elbow toward where it is asked while the hands are still far; the last bit of the reach goes alone
        if t.get("elbow") is not None and pe > 0.02:
            a = m.arms[t["arm"]]
            e, s = body.fk(q, a.elbow)[:3, 3], body.shoulder(q, t["arm"])
            miss = s + t["elbow"] * float(np.linalg.norm(e - s)) - e
            rows.append(np.vstack([body.along(q, a.elbow, e, n, cache) for n in np.eye(3)]) * ELBOW_PULL)
            errs.append(miss * ELBOW_PULL)
    for a, pa, b, pb, gap in body.contacts(q, exact=False, across=ARM_GAP):  # links too close (by the spheres: fast, and a little wide): push them apart
        n = (pa - pb) / max(float(np.linalg.norm(pa - pb)), 1e-9)
        rows.append((body.along(q, a, pa, n, cache) - body.along(q, b, pb, n, cache))[None])
        want = ARM_GAP if _across(m, (a, pa, b)) else CLEARANCE
        errs.append(np.array([want - gap]))
        pe = max(pe, want - gap)
    return np.vstack(rows), np.concatenate(errs), pe, ae


def _solve(body, tasks, seed, free=None, iters=300, closest=None):
    """Damped least squares inside the controller ranges; returns q only when FK meets every task.
    closest: an [error, q, body] list kept at the nearest pose seen, for saying how far off an unreachable target is."""
    q = seed.copy()
    w = body.weight * (1.0 if free is None else free)
    lo, hi = (body.lo, body.hi) if free is None else (np.where(free > 0, body.lo, -np.inf), np.where(free > 0, body.hi, np.inf))  # what is held stays where it was put
    best, since = math.inf, 0
    for _ in range(iters):
        J, e, pe, ae = _errors(body, q, tasks)
        if pe < POS_TOL and ae < ANG_TOL:
            return q
        err = float(np.linalg.norm(e))
        if closest is not None and err < closest[0]:
            closest[:] = [err, q.copy(), body]
        best, since = (err, 0) if err < best * 0.99 else (best, since + 1)
        if since > 25:  # stuck against a limit or out of reach
            return None
        J = J / body.scale  # slides in metres (Body.scale)
        dq = w * (J.T @ np.linalg.solve((J * w) @ J.T + 1e-4 * np.eye(len(e)), e))
        n = np.linalg.norm(dq)
        q = np.clip(q + (dq * (0.3 / n) if n > 0.3 else dq) / body.scale, lo, hi)
    return None


def _base_seeds(body, tasks, n):
    """Base poses to start from, nearest first: facing the targets from a few stand-off distances, the arm's shoulder in line."""
    c = np.mean([t["pos"][:2] for t in tasks], axis=0)
    heading = math.atan2(c[1], c[0]) if np.linalg.norm(c) > 1e-6 else 0.0
    side = 0.0 if len(tasks) > 1 else float(body.m._shoulder[tasks[0]["arm"]][1])
    for d in (0.5, 0.7, 0.35, 0.9)[:n]:
        q = body.zeros()
        q[0] = c[0] - d * math.cos(heading) + side * math.sin(heading)
        q[1] = c[1] - d * math.sin(heading) - side * math.cos(heading)
        q[2] = heading
        yield q


ELBOW_PULL = 0.1  # weight of the elbow hint against the reach itself
FOUND = 6  # IK solutions compared before picking the most natural one


def _elbow_off(body, q, tasks):
    """How far the elbows point from where their tasks ask (elbow: a direction from the shoulder), 0 = right on, 2 = opposite."""
    off = 0.0
    for t in tasks:
        if t.get("elbow") is not None:
            a = body.m.arms[t["arm"]]
            v = body.fk(q, a.elbow)[:3, 3] - body.shoulder(q, t["arm"])
            off += 1 - float(v @ t["elbow"]) / max(float(np.linalg.norm(v)), 1e-9)
    return off


def solve(model, tasks, move_base=False, seeds=8, rng=None, hold=None, closest=None, tools=None, near=None, drives=False):
    """Joint values meeting tasks given in the robot frame (m, unit gripper directions); None when none is found.
    hold: {var: value} (URDF units) of what carries the arms, to keep it there and move only the rest.
    near: the previous pose of a gesture; the solution starts from it and stays on its side of the wrist (no flip on the way)."""
    body = Body(model, dict.fromkeys(t["arm"] for t in tasks), base=move_base, tools=tools)
    rng = rng or np.random.default_rng(0)
    starts = list(_base_seeds(body, tasks, 4)) if move_base else [body.zeros()]
    elbow = any(t.get("elbow") is not None for t in tasks)
    pair = sorted(body.arms, key=list(model.arms).index) if len(body.arms) == 2 else None
    signs = model.mirror(*pair) if pair else None
    while len(starts) < (seeds * 10 if elbow else seeds):
        q = rng.uniform(body.lo, body.hi)
        if move_base:
            q[:3] = starts[len(starts) % 4][:3]
        if signs is not None:  # the arms start mirrored, so mirrored targets come out as mirror images
            q[body.own[pair[1]]] = signs * q[body.own[pair[0]]]
        starts.append(q)
    free = None
    held = [body.index[v] for v in hold or {} if v in body.index]
    if held:
        at = np.array([hold[body.names[i]] for i in held])
        for q in starts:
            q[held] = np.clip(at, body.range[0][held], body.range[1][held])
        free = np.ones(len(body.names))
        free[held] = 0
    if elbow:  # start from the arm postures that already hold the elbows where asked
        plain = starts[:seeds]
        starts = sorted(starts, key=lambda q: _elbow_off(body, q, tasks))[:seeds]
    if near is not None:
        starts.insert(0, near.copy())
    found = []  # several seeds land on different arm postures: keep the one nearest the rest pose (no wound-up or flipped joints)
    for k, seed in enumerate([*starts, *(plain if elbow else [])]):
        if k >= len(starts) and found:  # the elbow is a wish: the other postures only when none of those reach
            break
        q = _solve(body, tasks, seed, free, closest=closest)
        if q is not None:
            found.append(q)
            if len(found) == FOUND:
                break
    rest = body.zeros() if near is None else near
    cost = lambda q: 10 * _elbow_off(body, q, tasks) + float(np.sum(body.weight * ((q - rest) * body.scale) ** 2))  # noqa: E731
    found = sorted((_unflipped(body, body.unwound(q, rest), tasks, rest, free, cost) for q in found), key=cost)
    # when the arm can swing straight to none of them, the path check finds a way around
    if drives and not move_base:  # no second choice: a far-fetched stretch would keep the base from driving up
        return body, found[0] if found else None
    return body, next((q for q in found if _swings_to(body, q, near)), found[0] if found else None)


def _unflipped(body, q, tasks, rest, free, cost):
    """Half a turn back with the next joint mirrored points a wrist the same way; solved again, so it holds for any arm."""
    for a in body.arms:
        own = body.own[a]
        for i, k in zip(own[1:], own[2:]):
            if abs(q[i] - rest[i]) > math.pi / 2:
                seed = q.copy()
                seed[i] -= math.copysign(math.pi, q[i] - rest[i])
                seed[k] = -q[k]
                seed[own] = np.clip(seed[own], body.lo[own], body.hi[own])
                p = _solve(body, tasks, seed, free, iters=60)
                p = None if p is None else body.unwound(p, rest)
                q = p if p is not None and cost(p) < cost(q) else q
    return q


def _swings_to(body, q, near):
    start = q.copy()
    for a in body.arms:
        start[body.own[a]] = 0.0 if near is None else near[body.own[a]]
    base = _gaps(body.contacts(start, 0.0))
    return not any(_new(body.contacts(start + (q - start) * s, 0.0), base) for s in body.steps(start, q))


def _pose_deg(T):
    R = T[:3, :3]
    rx, ry, rz = math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))), math.atan2(R[1, 0], R[0, 0])
    return [round(float(v), 2) for v in (*(T[:3, 3] * 1000), *map(math.degrees, (rx, ry, rz)))]


def _hold(model, hold):
    """hold {carrier name: [values as its controller takes them]} as {name: values} by the model's names, and {var: URDF value}."""
    named, at = {}, {}
    for said, vals in (hold or {}).items():
        s = str(said).strip().lower()
        name = next((n for n, c in model.carriers.items() if s in (n.lower(), c["component"].lower())), None)
        if name is None or not isinstance(vals, (list, tuple)) or not all(isinstance(v, (int, float)) for v in vals):
            raise ValueError(f"hold is {{name: [joint values]}} with a name out of {list(model.carriers)}")
        named[name] = [float(v) for v in vals]
        for k, var in enumerate(model.mapper(name)):
            if var in model.carriers[name]["path"] and k < len(vals):
                at[var] = math.radians(vals[k])
    return named, at


def plan(model, targets, move_base=True, hold=None, tools=None, redundancy=None):
    """Plan a reach for targets [{arm, pos_mm: [x,y,z], approach: top|front|inward|any, dir: [x,y,z], approach_offset_mm, elbow}] in the robot frame.
    A mobile base stays put when it can. hold {carrier name: [joint values]} keeps what carries the arms there (and the base still).
    With everything that carries an arm held (or nothing carrying it) the arm may have several targets: its positions in
    order (the strokes of a gesture), each planned on its own (the k-th of each arm together); arms then lists one entry per target, in the order given.
    tools: {arm: its active tool} (see Body). redundancy: {arm: joint index} the controller reports as a cartesian pose's 7th value; tcp then carries it as its 7th value."""
    if not targets or len(targets) > MAX_TARGETS:
        raise ValueError(f"give 1 to {MAX_TARGETS} targets")
    targets = [{**t, "arm": model.arm(t.get("arm"))} for t in targets]
    named, at = _hold(model, hold)
    arms = [t["arm"] for t in targets]
    if len(set(arms)) == len(arms):
        out = _plan_pose(model, targets, move_base, named, at, tools, redundancy=redundancy)
        out.pop("_q", None)
        return out
    loose = sorted({n for a in set(arms) for n in model.arms[a].carriers if any(v not in at for v in model.carriers[n]["path"])})
    if loose:
        example = {n: [what for what, _ in model.labels(n)] for n in loose}
        raise ValueError(f"several positions for one arm need the {' and '.join(loose)} held: give hold {example}, or one target per arm")
    by = {a: [i for i, t in enumerate(targets) if t["arm"] == a] for a in dict.fromkeys(arms)}
    poses = [[i for ids in by.values() if k < len(ids) for i in [ids[k]]] for k in range(max(map(len, by.values())))]
    merged: dict = {}
    arms_out: list = [None] * len(targets)
    near = None
    for ids in poses:
        out = _plan_pose(model, [targets[i] for i in ids], False, named, at, tools, near, redundancy)
        if not out["reachable"]:
            where = ", ".join(f"target {i + 1} ({targets[i]['arm']} at {targets[i].get('pos_mm')})" for i in ids)
            return {**out, "reason": f"{where}: {out['reason']}"}
        near = out.pop("_q")  # the next stroke starts from this pose: the same arm posture, no wrist flip between them
        for i, arm in zip(ids, out["arms"]):
            arms_out[i] = {**arm, "target": i + 1}
        merged = merged or out
    clash = _cross_clash(model, arms_out, named, tools)
    if clash:
        return {"reachable": False, "reason": clash, "arms": arms_out, "body_mm": merged["body_mm"], "gripper_mm": merged["gripper_mm"]}
    return {**merged, "arms": arms_out}


def _cross_clash(model, arms, held, tools):
    """Two arms' strokes run in separate Tasks, not in step, so any pose of one can meet any pose of the other: the first
    such pair that would collide, as a reason for the model, or None."""
    names = list(dict.fromkeys(a["arm"] for a in arms))
    for i, x in enumerate(names):
        for y in names[i + 1:]:
            body = Body(model, [x, y], tools=tools)
            for r in (a for a in arms if a["arm"] == x):
                for l in (a for a in arms if a["arm"] == y):
                    hits = [h for h in body.contacts(body.pose({**held, x: r["joints"], y: l["joints"]}), across=ARM_GAP) if _across(model, h)]
                    if hits:
                        return (f"each pose is reachable, but {x} target {r['target']} and {y} target {l['target']} would collide ({_what(model, hits[:1])}) when the arms "
                                f"are there at the same time — and they will be: the two arm Tasks run at once and not in step, so every {x} pose can meet "
                                f"every {y} pose. Keep the hands farther apart (wider in y, or one higher than the other by more), then plan again")
    return None


def _plan_pose(model, targets, move_base, named, at, tools, near=None, redundancy=None):
    if len({t["arm"] for t in targets}) != len(targets):
        raise ValueError("one target per arm for one pose")
    tasks = []
    for t in targets:
        if len(t.get("pos_mm") or []) != 3:
            raise ValueError(f"each target needs arm (one of {list(model.arms)}) and pos_mm [x, y, z]")
        top = Body(model, [t["arm"]]).top_mm(t["arm"])
        if t["pos_mm"][2] > top:
            return {"reachable": False, "reason": f"{t['pos_mm'][2]:.0f} mm is higher than the arm can reach (about {top} mm at most)"}
        approach = t.get("approach") or "top"
        d = APPROACH.get(approach)
        if approach == "inward":
            d = model.inward(t["arm"])
            if d is None:
                raise ValueError("approach inward points at the other arm: this robot has one arm, give dir instead")
        if approach == "front":
            x, y = t["pos_mm"][:2]
            d = (x / math.hypot(x, y), y / math.hypot(x, y), 0) if math.hypot(x, y) > 1 else (1, 0, 0)
        if t.get("dir"):
            if len(t["dir"]) != 3 or not np.linalg.norm(t["dir"]):
                raise ValueError("dir is a gripper direction [x, y, z]")
            d = np.array(t["dir"], dtype=float) / np.linalg.norm(t["dir"])
        offset = t.get("approach_offset_mm")
        elbow = t.get("elbow")
        if elbow is not None and (len(elbow) != 3 or not np.linalg.norm(elbow)):
            raise ValueError("elbow is a direction [x, y, z] from the shoulder")
        tasks.append({"arm": t["arm"], "pos": np.array(t["pos_mm"], dtype=float) / 1000, "dir": None if d is None else np.array(d, dtype=float),
                      "offset": (100 if offset is None else offset) / 1000,
                      "elbow": None if elbow is None else np.array(elbow, dtype=float) / np.linalg.norm(elbow)})
    arms = list(dict.fromkeys(t["arm"] for t in tasks))
    carried = list(dict.fromkeys(n for a in arms for n in model.arms[a].carriers))
    closest = [math.inf, None, None]
    backed_off = []
    drive = bool(move_base and model.base and not at)
    for base in (False, True) if drive else (False,):
        body, q = solve(model, tasks, move_base=base, seeds=24 if at else 8, hold=at, closest=closest, tools=tools, near=near, drives=drive)
        if q is None:
            continue
        pre, ok = [], True
        for t in tasks:  # approach pose: back off along the gripper axis, only that arm moving
            if t["dir"] is None or t["offset"] <= 0:
                pre.append(None)
                continue
            free = np.zeros(len(body.names))
            free[body.own[t["arm"]]] = 1.0
            p = _solve(body, [{**t, "pos": t["pos"] - t["dir"] * t["offset"]}], q, free)
            ok = ok and p is not None
            pre.append(p)
        if ok:
            return {**_result(body, q, tasks, pre, redundancy), "_q": q}
        backed_off = [t["arm"] for t, p in zip(tasks, pre) if t["dir"] is not None and t["offset"] > 0 and p is None]
    if backed_off:
        return {"reachable": False, "reason": f"the place itself is reachable, but backing the {' and '.join(backed_off)} arm off approach_offset_mm along the gripper "
                "is not (out of reach or it would hit something): plan again with a smaller approach_offset_mm, or 0 when nothing is gripped (gestures)"}
    fixed = [n for n in carried if all(v in at for v in model.carriers[n]["path"])]
    who = "/".join([n for n in carried if n not in fixed] + ["arm"])
    out = {"reachable": False, "reason": f"no {who} pose reaches this" + (f" with the {' and '.join(fixed)} held" if fixed else "")
           + ((" even after moving the base" if drive else " without moving the base") if model.base and not at else "")}
    body, q = (closest[2], closest[1]) if closest[1] is not None else (Body(model, arms, tools=tools), None)
    q = body.zeros() if q is None else q
    held = [body.index[v] for v in at if v in body.index]
    if held:
        q[held] = np.clip([at[body.names[i]] for i in held], body.range[0][held], body.range[1][held])
    out["shell"] = {}
    for t in tasks:  # the arm is long and the elbow bends only so far: a target too near the shoulder is out of its reach too
        a = model.arms[t["arm"]]
        d = round(float(np.linalg.norm(t["pos"] - body.shoulder(q, t["arm"]))) * 1000)
        lo, far = body.reach_mm(t["arm"])
        out["shell"][t["arm"]] = {"tcp_from_shoulder_mm": d, "reach_mm": [lo, far]}
        if d < lo + 15:
            out["reason"] += (f"; the {t['arm']} TCP would be {d} mm from its shoulder, but the elbow bends {round(math.degrees(max(abs(v) for v in model.limit(a.elbow_var))))}° at most, "
                              f"so the TCP is never nearer the shoulder than {lo} mm (the gripper tip {lo + body.gripper_mm(t['arm'])} mm): move the target away from the shoulder (higher, farther out or forward), not nearer the body")
        elif d > far - 15:
            out["reason"] += f"; the {t['arm']} TCP would be {d} mm from its shoulder, farther than the straight arm reaches ({far} mm): bring the target nearer"
    if closest[1] is not None:  # the nearest pose tried, so the next attempt can move toward it
        _, q, body = closest
        out["body_mm"] = _landmarks(body, q)
        out["closest"] = []
        for t in tasks:
            T = body.tcp(q, t["arm"])
            c = {"arm": t["arm"], "pos_mm": [round(float(v) * 1000) for v in T[:3, 3]], "off_mm": round(float(np.linalg.norm(T[:3, 3] - t["pos"])) * 1000)}
            if t["dir"] is not None:
                c["dir_off_deg"] = round(math.degrees(math.acos(max(-1.0, min(1.0, float(body.aim(T, t["arm"]) @ t["dir"]))))))
            out["closest"].append(c)
        # what would collide there; two arms also when they come within ARM_GAP, by the spheres as the solver keeps them apart
        close = [*body.contacts(q, 0.0), *(h for h in body.contacts(q, 0.0, exact=False, across=ARM_GAP) if _across(model, h))]
        hits = sorted({_what(model, [h]) for h in close})
        if hits:
            out["hits"] = hits
        out["gripper_mm"] = {a: body.gripper_mm(a) for a in body.arms}
    return out


def _landmarks(body, q):
    """Body points reported with a plan, for placing gestures: each planned arm's shoulder, and the head when there is one."""
    m = body.m
    marks = {**({"head": body.fk(q, m.head)[:3, 3]} if m.head else {}),
             **{f"{n}_shoulder": body.shoulder(q, n) for n, a in m.arms.items() if set(a.carried) <= set(body.names)}}
    return {k: [round(float(v) * 1000) for v in p] for k, p in marks.items()}


def _result(body, q, tasks, pre, redundancy=None):
    m = body.m
    res: dict = {"reachable": True}
    carried = list(dict.fromkeys(n for a in body.arms for n in m.arms[a].carriers))
    if carried:
        res["carriers"] = {n: {"component": m.carriers[n]["component"], "joints": body.values(q, n), "ranges": m.ranges(n)} for n in carried}
    res.update({"arms": [], "body_mm": _landmarks(body, q), "gripper_mm": {a: body.gripper_mm(a) for a in body.arms}})
    if body.base:
        bx, by, yaw = (float(v) for v in q[:3])
        heading = math.atan2(by, bx) if math.hypot(bx, by) > 1e-3 else yaw
        wrap = lambda a: math.degrees((a + math.pi) % (2 * math.pi) - math.pi)  # noqa: E731
        res["amr"] = {"component": m.base, "rotate_deg": round(wrap(heading), 2), "forward_m": round(math.hypot(bx, by), 3),
                      "then_rotate_deg": round(wrap(yaw - heading), 2)}
    for t, p in zip(tasks, pre):
        idx, frame = body.own[t["arm"]], body.arm_frame(q, t["arm"])
        arm = {"component": m.arms[t["arm"]].component, "arm": t["arm"], "joints": [round(math.degrees(q[i]), 2) for i in idx],
               "elbow_mm": [round(float(v) * 1000) for v in body.fk(q, m.arms[t["arm"]].elbow)[:3, 3]]}
        if p is not None:
            arm["approach_joints"] = [round(math.degrees(p[i]), 2) for i in idx]
        if frame is not None:  # the controller's cartesian frame is known: the TCP poses for linear moves
            arm["tcp"] = _pose_deg(np.linalg.inv(frame) @ body.tcp(q, t["arm"]))
            if p is not None:
                arm["approach_tcp"] = _pose_deg(np.linalg.inv(body.arm_frame(p, t["arm"])) @ body.tcp(p, t["arm"]))
            red = (redundancy or {}).get(t["arm"])
            if isinstance(red, int) and 0 <= red < len(idx):  # the controller's 7th cartesian value: the pose holds this joint there
                arm["tcp"].append(round(math.degrees(q[idx[red]]), 2))
                if p is not None:
                    arm["approach_tcp"].append(round(math.degrees(p[idx[red]]), 2))
        res["arms"].append(arm)
    return res


def _joint_targets(steps):
    """[(command, summary, joint values, blend)] of the numeric joint Points under MoveJ / MoveJB / MoveXB, in program order;
    PosHome comes as (PosHome, summary, None, 0): it returns to where the program started. blend: the share of the moves
    on either side a blend Point rounds off (pnt_para %; 1 for a millimetre blend, unknown in joint space); 0 where it stops."""
    out = []
    for n in steps or []:
        if n.get("command") == "PosHome":
            out.append(("PosHome", n.get("summary") or "", None, 0.0))
        elif n.get("command") in ("MoveJ", "MoveJB", "MoveXB"):
            pts = [p for p in n.get("children") or [] if p.get("command") == "Point"]
            for k, p in enumerate(pts):
                a = p.get("args") or {}
                v = a.get("tar_values") or []
                if a.get("tar_frame", -1) == -1 and a.get("input_method", 0) == 0 and v and all(isinstance(x, (int, float)) for x in v):
                    f = 0.0 if n["command"] == "MoveJ" or k == len(pts) - 1 else min(float(a.get("pnt_para") or 0) / 100, 1.0) if a.get("pnt_type", 0) == 0 else 1.0
                    out.append((n["command"], n.get("summary") or "", [float(x) for x in v], f))
        else:
            out.extend(_joint_targets(n.get("children")))
    return out


def _events(steps):
    """_joint_targets plus the Sync flags between them, in program order: ("Sync", flag) or ("Move", target)."""
    out = []
    for n in steps or []:
        if n.get("command") == "Sync":
            out.append(("Sync", str((n.get("args") or {}).get("flag", ""))))
        elif n.get("command") in ("PosHome", "MoveJ", "MoveJB", "MoveXB"):
            out += [("Move", t) for t in _joint_targets([n])]
        else:
            out += _events(n.get("children"))
    return out


IN_STEP_DEG = 2.0  # two moves of the same joint travel (within this) take the same time: the arms stay in step through them
START_SLACK = 0.002  # a pair counts as a new hit only when it gets this much closer than it already is where the program starts


def _gaps(hits):
    """{(link a, link b): gap} of contacts, for the start pose: what is already touching there is not news on the way."""
    return {(a, b): g for a, _, b, _, g in hits}


def _new(hits, base):
    """The contacts that are closer than the same pair was at the start (sphere bloat makes some pairs touch at rest)."""
    return [h for h in hits if h[4] < base.get((h[0], h[2]), 0.0) - START_SLACK]


def _route_hits(body, pts, f, base):
    """First new contact along pts (joint poses), with a blend of f (share of each move) rounding off the interior points,
    sampled the way the path check samples a program: the legs, then the chord each blend cuts across; None when clear."""
    legs = []
    prev = pts[0]
    for k in range(1, len(pts)):
        end = pts[k] if k == len(pts) - 1 or not f else pts[k] - (pts[k] - prev) * f / 2
        legs.append((prev, end))
        if k < len(pts) - 1 and f:
            nxt = pts[k] + (pts[k + 1] - pts[k]) * f / 2
            legs.append((end, nxt))
            prev = nxt
        else:
            prev = pts[k]
    for a0, b0 in legs:
        for t in body.steps(a0, b0):
            hits = _new(body.contacts(a0 + (b0 - a0) * t, 0.0), base)
            if hits:
                return hits[0]
    return None


def _clear(body, q, base, free, wide, margin=4 * CLEARANCE):
    """q nudged (only where free is 1) until the link pairs in wide are margin apart and the rest outside skip CLEARANCE; None if it cannot be."""
    q = q.copy()
    for _ in range(80):
        # by the spheres alone (exact=False): they cover the surface, so a pose they call clear is clear, and they are fast
        hits = [(a, pa, b, pb, gap - (margin if (a, b) in wide else CLEARANCE)) for a, pa, b, pb, gap in body.contacts(q, margin, exact=False)
                if (a, b) not in base and gap < (margin if (a, b) in wide else CLEARANCE)]
        if not hits:
            return q
        cache: dict = {}
        J = np.vstack([body.along(q, a, pa, n, cache) - body.along(q, b, pb, n, cache)
                       for a, pa, b, pb, _ in hits for n in [(pa - pb) / max(float(np.linalg.norm(pa - pb)), 1e-9)]]) * free
        e = np.array([-short for *_, short in hits])
        dq = free * (J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(len(e)), e))
        n = float(np.linalg.norm(dq))
        q = np.clip(q + (dq * (0.2 / n) if n > 0.2 else dq), body.lo, body.hi)
    return None


def _detour(body, a, b, base, free, margin=4 * CLEARANCE, depth=2):
    """Joint waypoints that take the move a -> b around the robot itself ([] when the direct move is clear), or None."""
    hit = {s: {(h[0], h[2]) for h in _new(body.contacts(a + (b - a) * s, 0.0), base)} for s in body.steps(a, b)}
    bad = [s for s, h in hit.items() if h]
    if not bad:
        return []
    if depth == 0 or bad[-1] == 1.0:
        return None
    w = _clear(body, a + (b - a) * float(np.mean(bad)), base, free, set().union(*hit.values()), margin)
    if w is None:
        return None
    before, after = _detour(body, a, w, base, free, margin, depth - 1), _detour(body, w, b, base, free, margin, depth - 1)
    return None if before is None or after is None else [*before, w, *after]


def _detour_checked(body, a, b, base, free, f=0.2):
    """A detour that passes the path check it is suggested for, blended at f: pushed wider until it does, or None."""
    for k in (4, 8, 12):
        way = _detour(body, a, b, base, free, k * CLEARANCE)
        if way is None:
            return None
        # checked as it will be written back: the moved joints rounded to 0.1 degree
        way = [np.where(free > 0, np.radians(np.round(np.degrees(w), 1)), w) for w in way]
        if _route_hits(body, [a, *way, b], f, base) is None:
            return way
    return None


def _neat(v):
    """A joint value for a message: 0.1 degree, integers without the .0"""
    r = round(float(v), 1)
    return int(r) if r.is_integer() else r


def _tasks(model, tree):
    """{arm or carrier name: its steps}: the Tasks of a multi-component program, or a lone arm's whole program."""
    if tree and all(isinstance(n, dict) and n.get("command") == "Task" for n in tree):
        return {model.name_of[n.get("component")]: n.get("children") or [] for n in tree if n.get("component") in model.name_of}
    return {next(iter(model.arms)): tree} if len(model.arms) == 1 else {}


def path_problems(model, tree, tools=None, start=None, redundancy=None):
    """_path_problems from where the robot is now, and again from rest (every joint 0): the program is usually run later,
    after the robot was reset, and where it starts is also where PosHome takes it back. start: {arm or carrier name: joint
    values}; a part whose pose is not known (start lacks it, e.g. the robot did not answer) is taken to be at rest."""
    rest = {n: [0.0] * len(model.mapper(n)) for n in [*model.arms, *model.carriers]}
    start = {**rest, **{k: [float(x) for x in v] for k, v in (start or {}).items() if v and k in rest}}
    out = _path_problems(model, tree, tools, start, redundancy)
    if rest != start:
        said = {p.split(":")[0] for p in out}  # a move already reported from the start pose is not reported again from rest
        out += [p.replace("where the program starts", "at rest (all joints 0)") for p in _path_problems(model, tree, tools, rest, redundancy)
                if p.split(":")[0] not in said and p.replace("where the program starts", "at rest (all joints 0)") not in out]
    return out


def _path_problems(model, tree, tools=None, start=None, redundancy=None):
    """Joint moves where an arm would hit the robot itself, at the target or on the way from the previous joint target.
    start: {arm or carrier name: joint values} where the program starts (the robot now); it is also where PosHome returns.
    Without it the first move and PosHome are not checked. What carries the arms is taken at its first joint target (else
    its start); arms are checked against each other only when they have as many joint targets (moving in step, Sync by Sync).
    A pair already touching where the program starts (sphere bloat at rest) counts only where it gets closer than that."""
    start = start or {}
    steps_of = _tasks(model, tree)
    tasks = {n: _joint_targets(s) for n, s in steps_of.items()}
    # the arms are checked with what carries them where the program starts (its moves while the arms move: _carrier_turns);
    # without a start pose, at its first joint target
    held = {c: start.get(c) or next((t[2] for t in tasks.get(c) or [] if t[2]), None) or [0.0] * len(model.mapper(c)) for c in model.carriers}
    arms = {}
    for a in model.arms:
        seq = tasks.get(a) or []
        if any(t[2] for t in seq):
            home = start.get(a)
            seq = [(c, m, j if j is not None else home, f) for c, m, j, f in seq]
            arms[a] = ([("start", "where the program starts", home, 0.0)] if home else []) + [x for x in seq if x[2] is not None]
    # arms with as many targets are first checked in step (that path gets a detour suggestion); every other way their
    # Tasks can line up is _arm_crossings, once the in-step path is clear
    together = len(arms) > 1 and len({len(t) for t in arms.values()}) == 1
    groups = [list(arms)] if together else [[a] for a in arms]
    out = []
    for group in groups:
        body = Body(model, group, tools=tools)
        free = np.zeros(len(body.names))  # what carries the arms holds still; only the arms go around
        for a in group:
            free[body.own[a]] = 1.0
        deg = lambda x, a: [_neat(math.degrees(v)) for v in x[body.own[a]]]  # noqa: E731
        seq = list(zip(*(arms[a] for a in group)))
        qs = [body.pose({**held, **{a: t[2] for a, t in zip(group, steps)}}) for steps in seq]
        base: dict = {}
        if seq and seq[0][0][0] == "start":
            base = _gaps(body.contacts(qs[0], 0.0))
        prev = None  # where the arm comes from: the previous target, or where its blend round-off ends
        for k, steps in enumerate(seq):
            q, f = qs[k], max(t[3] for t in steps) if k + 1 < len(seq) else 0.0
            if steps[0][0] == "start":
                prev = q
                continue
            # the move to the target, then for a blend Point the chord across its round-off (the corner is cut no further in)
            end = q if prev is None or not f else q - (q - prev) * f / 2
            legs = [(prev, end, "straight")] if prev is not None else [(None, q, "straight")]
            if f:
                legs.append((end, q + (qs[k + 1] - q) * f / 2, "blend"))
            for a0, b0, kind in legs:
                hits, s = [], 1.0
                for s in (body.steps(a0, b0) if a0 is not None else [1.0]):
                    hits = _new(body.contacts(b0 if a0 is None else a0 + (b0 - a0) * s, 0.0), base)
                    if hits:
                        break
                if not hits:
                    continue
                what = _what(model, hits)
                label = " / ".join(f"{a} {t[0]} '{t[1]}'" for a, t in zip(group, steps))
                if kind == "blend":
                    out.append(f"{label}: blending past this Point (pnt_para {round(f * 100)}%) cuts the corner so the {what} would collide "
                               f"— give this Point a smaller pnt_para (pnt_type 0), e.g. {max(5, round(f * 100 / 2))}, or a planned waypoint between")
                    break
                where = "at the target" if s == 1.0 and not f else "on the way there (joint interpolation from the previous joint target)"
                way = _detour_checked(body, a0, q, base, free) if a0 is not None and where != "at the target" else None
                if way is None:
                    fix = "plan a different target, or reorder the moves"
                else:
                    pts = "; ".join(f"{a} " + " then ".join(str(deg(w, a)) for w in way) for a in group)
                    fix = (f"go around through these joint waypoints, as earlier Points (pnt_type 0, pnt_para 20) of the same MoveJB as this target "
                           f"so the arm does not stop there: {pts}")
                    if any(t[0] == "PosHome" for t in steps):
                        home = "; ".join(f"{a} {[_neat(v) for v in arms[a][0][2][:len(body.own[a])]]}" for a in group)
                        fix += f". PosHome cannot blend: replace it with one MoveJB through them whose last Point is the start pose ({home})"
                out.append(f"{label}: {where} {what} would collide — {fix}")
                break
            prev = legs[-1][1] if f else q
    in_step_clear = not out
    events = {n: _events(s) for n, s in steps_of.items()}
    for c in model.carriers:
        if any(k == "Move" and t[2] for k, t in events.get(c) or []):
            # every arm it carries, moving or not: an arm that only hangs there still swings with it
            arm_events = {a: events.get(a) or [] for a in model.arms if c in model.arms[a].carriers}
            out += _carrier_turns(model, c, arm_events, events[c], start, held, tools)
    if in_step_clear:
        names = list(arms)
        for i, x in enumerate(names):
            for y in names[i + 1:]:
                out += _arm_crossings(model, x, y, events.get(x) or [], events.get(y) or [], start, held, tools)
    out += _line_problems(model, steps_of, tools, start, held, redundancy)
    return out


def _moves(steps):
    """Each arm move in program order: ("J", summary, joint values), ("L", summary, absolute cartesian values in the arm frame,
    mm/deg, 6 or 7) or ("home", summary, None); relative Points and pin references are skipped (their place is not known here)."""
    out = []
    for n in steps or []:
        cmd = n.get("command")
        if cmd == "PosHome":
            out.append(("home", n.get("summary") or "", None))
        elif cmd in ("MoveJ", "MoveJB", "MoveXB", "MoveL", "MoveLB"):
            for p in n.get("children") or []:
                a = p.get("args") or {}
                v = a.get("tar_values") or []
                if p.get("command") != "Point" or a.get("input_method", 0) != 0 or not v or not all(isinstance(x, (int, float)) for x in v):
                    continue
                linear = cmd in ("MoveL", "MoveLB") or (cmd == "MoveXB" and a.get("method") == 1)
                if linear and a.get("tar_frame", 0) == 0 and len(v) in (6, 7):
                    out.append(("L", n.get("summary") or "", [float(x) for x in v]))
                elif not linear and a.get("tar_frame", -1) == -1:
                    out.append(("J", n.get("summary") or "", [float(x) for x in v]))
        else:
            out.extend(_moves(n.get("children")))
    return out


def _rodrigues(v):
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.eye(3)
    k = v / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def _rotvec(R):
    a = math.acos(max(-1.0, min(1.0, (float(np.trace(R)) - 1) / 2)))
    if a < 1e-9:
        return np.zeros(3)
    return a / (2 * math.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def _pose_T(values):
    """The controller's cartesian pose [x, y, z mm, rx, ry, rz deg, …] as a transform (R = Rz Ry Rx, the inverse of _pose_deg)."""
    rx, ry, rz = (math.radians(v) for v in values[3:6])
    return _tf(np.array(values[:3], dtype=float) / 1000, (rx, ry, rz))


LINE_STEP_M = 0.02  # a linear move is followed in steps of this length (and 10° of turn), the IK carried on from step to step
LINE_POS_TOL, LINE_ANG_TOL = 0.0005, math.radians(0.3)


def _line_problems(model, steps_of, tools, start, held, redundancy):
    """Linear moves (absolute cartesian Points) followed as the controller follows them: a straight TCP line from the previous
    target with the orientation turned evenly and, when a 7th value is given and the arm's redundancy joint is known, that
    joint driven evenly to it. Reported: a line the arm cannot keep to (reach, a joint limit) and one along which it hits.
    An arm whose cartesian frame has not been read is skipped (where its cartesian values point is not known)."""
    out = []
    for a in model.arms:
        moves = _moves(steps_of.get(a))
        if model.frames.get(a) is None or not any(k == "L" for k, _, _ in moves):
            continue
        body = Body(model, [a], tools=tools)
        idx = body.own[a]
        home = (start.get(a) or [0.0] * len(idx))[:len(idx)]
        q = body.pose({**held, a: home})
        base = _gaps(body.contacts(q, 0.0))
        red = (redundancy or {}).get(a)
        line = False  # the arm stands at the end of a line: the joint path check does not know that pose
        for kind, summ, vals in moves:
            if kind != "L":
                p = q.copy()
                p[idx] = np.radians(home if kind == "home" else (vals + [0.0] * len(idx))[:len(idx)])
                hits = next((h for s in body.steps(q, p) if (h := _new(body.contacts(q + (p - q) * s, 0.0), base))), None) if line else None
                if hits:
                    out.append(f"{a} {'PosHome' if kind == 'home' else 'joint move'} '{summ}': on the way there from the end of the linear move before it the "
                               f"{_what(model, hits)} would collide — back off first (MoveL to the approach pose), or plan a waypoint between")
                    break
                q, line = p, False
            else:
                line = True
                problem, q = _follow_line(body, q, a, idx, vals, red if len(vals) == 7 else None, base, summ)
                if problem:
                    out.append(problem)
                    break
    return out


def _follow_line(body, q, arm, idx, values, red, base, summ):
    """Track a MoveL's straight line from q; the first problem on the way (as text for the model) and the pose at its end."""
    q = q.copy()
    T0, T1 = body.tcp(q, arm), body.arm_frame(q, arm) @ _pose_T(values)
    p0, p1, R0 = T0[:3, 3], T1[:3, 3], T0[:3, :3]
    turn = _rotvec(T1[:3, :3] @ R0.T)
    n = max(4, math.ceil(float(np.linalg.norm(p1 - p0)) / LINE_STEP_M), math.ceil(math.degrees(float(np.linalg.norm(turn))) / 10))
    hold = isinstance(red, int) and 0 <= red < len(idx)
    free = [i for k, i in enumerate(idx) if not (hold and k == red)]
    red0, red1 = (q[idx[red]], math.radians(values[6])) if hold else (0.0, 0.0)
    lo, hi = body.range[0][free], body.range[1][free]  # as the controller follows it: the whole joint ranges
    label = f"{arm} MoveL '{summ}'"
    for k in range(1, n + 1):
        s = k / n
        pt, Rt = p0 + (p1 - p0) * s, _rodrigues(turn * s) @ R0
        if hold:
            q[idx[red]] = red0 + (red1 - red0) * s
        ok = False
        for _ in range(150):
            T, J = body.tcp_jacobian(q, arm)
            e = np.concatenate([pt - T[:3, 3], _rotvec(Rt @ T[:3, :3].T)])
            if np.linalg.norm(e[:3]) < LINE_POS_TOL and np.linalg.norm(e[3:]) < LINE_ANG_TOL:
                ok = True
                break
            Jf = J[:, free]
            dq = np.linalg.solve(Jf.T @ Jf + 1e-6 * np.eye(len(free)), Jf.T @ e)
            q[free] = np.clip(q[free] + np.clip(dq, -0.2, 0.2), lo, hi)
        where = f"{round(s * 100)}% of the way" if k < n else "at its end"
        if not ok:
            T = body.tcp(q, arm)
            off = round(float(np.linalg.norm(pt - T[:3, 3])) * 1000), round(math.degrees(float(np.linalg.norm(_rotvec(Rt @ T[:3, :3].T)))), 1)
            at = [f"J{i}" for i, j in enumerate(idx) if j in free and (q[j] <= body.range[0][j] + 1e-3 or q[j] >= body.range[1][j] - 1e-3)]
            why = f"{at} at its limit" if at else "out of reach for the arm's posture"
            held = f" with J{red} driven to {values[6]}°" if hold else ""
            return (f"{label}: the arm cannot keep to the straight line {where} ({off[0]} mm, {off[1]}° off{held}): {why} — "
                    "plan that place again (plan_reach, use its tcp as given) nearer the previous pose, or go there with MoveJ to its joints"), q
        hits = _new(body.contacts(q, 0.0), base)
        if hits:
            return (f"{label}: {where} along the straight line the {_what(body.m, hits)} would collide — move the line away from the body "
                    "(plan the place again farther out or higher), or break it with a MoveJ waypoint"), q
    return None, q


def _arm_crossings(model, x, y, x_events, y_events, start, held, tools, n=6):
    """Two arms against each other. Their Tasks run at once and not in step (each move takes its own time), so every pose
    of one arm, and the way to it, is checked with every pose of the other that can happen at the same time; a Sync flag
    both Tasks pass orders what one does before it ahead of what the other does after it (as _carrier_turns)."""
    xs, ys = _items(x_events, start.get(x), n, len(model.arms[x].joints)), _items(y_events, start.get(y), n, len(model.arms[y].joints))
    if not xs or not ys:
        return []
    # mirrored gestures stay in step: while every move so far has moved the two arms the same amount (so took the same
    # time), the k-th item of one arm meets only the k-th of the other, and that path is the in-step check's
    locked = 0
    if len(xs) == len(ys):
        travel = lambda it: max(abs(it["poses"][-1] - it["poses"][0])) if len(it["poses"]) > 1 else 0.0  # noqa: E731
        while locked < len(xs) and abs(travel(xs[locked]) - travel(ys[locked])) <= IN_STEP_DEG:
            locked += 1
    body = Body(model, [x, y], tools=tools)
    q = lambda r, l: body.pose({**held, x: r, y: l})  # noqa: E731
    base = _gaps(body.contacts(q(xs[0]["poses"][0], ys[0]["poses"][0]), 0.0))
    apart = lambda p, o: (p["after"] & o["before"]) or (o["after"] & p["before"])  # noqa: E731
    seen: dict = {}  # repeated strokes share poses: each pair of poses is checked once
    for i, ri in enumerate(xs):
        for j, li in enumerate(ys):
            if apart(ri, li) or (i < locked and j < locked):
                continue
            for r in ri["poses"]:
                for l in li["poses"]:
                    key = (tuple(np.round(r, 1)), tuple(np.round(l, 1)))
                    if key not in seen:
                        seen[key] = [h for h in _new(body.contacts(q(r, l), 0.0), base) if _across(model, h)]
                    if seen[key]:
                        h = seen[key][0]
                        return [f"{x} {ri['what'][0]} '{ri['what'][1]}' while {y} {li['what'][0]} '{li['what'][1]}': {_what(model, [h])} would collide "
                                f"({round(-h[4] * 1000)} mm into each other) — the two arm Tasks run at the same time and not in step, so any pose "
                                "of one arm (or the way to it) can meet any pose of the other between Syncs: keep the hands farther apart "
                                "(plan them again with more room between them), or make one arm wait (a Sync both Tasks pass) until the other is clear"]
    return []


def _items(events, home, n, width):
    """A task's timeline as items {poses, before, after, what}: each move (sampled on the way) and the hold after it,
    with the Sync flags that are over before it starts and the ones reached only after it ends."""
    fit = lambda v: np.array((list(v) + [0.0] * width)[:width], dtype=float)  # noqa: E731
    flags = [f for k, f in events if k == "Sync"]
    unique = {f for f in flags if flags.count(f) == 1}  # a flag used twice in one task cannot order anything
    moves = [(i, t) for i, (k, t) in enumerate(events) if k == "Move" and (t[2] is not None or home is not None)]
    idx = lambda i: {f for k, (kk, f) in enumerate(events) if kk == "Sync" and f in unique and k < i}  # noqa: E731
    after = lambda i: {f for k, (kk, f) in enumerate(events) if kk == "Sync" and f in unique and k > i}  # noqa: E731
    out, prev = [], fit(home) if home is not None else None
    if prev is not None:
        out.append({"poses": [prev], "before": set(), "after": after(moves[0][0]) if moves else set(), "what": ("start", "where the program starts")})
    for m, (i, (c, summ, j, _)) in enumerate(moves):
        j = fit(j if j is not None else home or [])  # home is set when j is None (see moves)
        # ponytail: every 10 deg, as each is checked against every pose of the other task
        way = [prev + (j - prev) * f for f in np.linspace(0, 1, max(n, math.ceil(float(np.abs(j - prev).max()) / 10)) + 1)[1:]] if prev is not None else [j]
        held_until = moves[m + 1][0] if m + 1 < len(moves) else None
        out.append({"poses": way, "before": idx(i), "after": after(i), "what": (c, summ)})
        out.append({"poses": [j], "before": idx(i), "after": after(held_until) if held_until is not None else set(), "what": (c, summ)})
        prev = j
    return out


def _carrier_turns(model, carrier, arm_events, carrier_events, start, held, tools, n=5):
    """The arms against what they ride past while what carries them (a torso, a lift) moves. The tasks run at once, so an arm
    pose (or the way to it) is checked with every pose of the carrier (or the way to it) that can happen at the same time: a
    Sync flag both tasks pass puts what one does before it ahead of what the other does after it. What already touches where
    the program starts is not news."""
    out = []
    turns = _items(carrier_events, start.get(carrier) or held[carrier], n, len(model.mapper(carrier)))
    for a, events in arm_events.items():
        items = _items(events, start.get(a), n, len(model.arms[a].joints))
        if not items or not turns:
            continue
        body = Body(model, [a], tools=tools)
        q = lambda t, j: body.pose({**held, carrier: t, a: j})  # noqa: E731
        base = _gaps(body.contacts(q(turns[0]["poses"][0], items[0]["poses"][0]), 0.0))
        apart = lambda x, y: (x["after"] & y["before"]) or (y["after"] & x["before"])  # noqa: E731
        against = model.outside(a)
        seen: dict = {}  # repeated strokes share poses: each pair of poses is checked once

        def touch(t, j):
            key = (tuple(np.round(t, 1)), tuple(np.round(j, 1)))
            if key not in seen:
                seen[key] = [h for h in _new(body.contacts(q(t, j), 0.0), base) if {h[0], h[2]} & against]
            return seen[key]
        hit = next(((ti, ai, t, j, h) for ti in turns for ai in items if not apart(ti, ai) for t in ti["poses"] for j in ai["poses"] for h in touch(t, j)), None)
        if hit:
            ti, ai, t, j, h = hit
            out.append(f"{a} {ai['what'][0]} '{ai['what'][1]}' while the {carrier} {ti['what'][0]} '{ti['what'][1]}' moves it "
                       f"({carrier} at {model.describe(carrier, t)}): {_what(model, [h])} would collide — the arm and {carrier} Tasks "
                       f"run at the same time and the arm swings with the {carrier}: make the {carrier} wait (a Sync both Tasks pass) until this arm "
                       f"is clear of the base (raised, or in front of the body), keep the arm clear while the {carrier} moves, or move the {carrier} less")
    return out
