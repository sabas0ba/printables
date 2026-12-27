"""Load and validate a design's assembly guide, the file named by `assembly` in design.toml.

Coordinates are millimetres with Z up; offsets and positions are [x, y, z].

  title, intro, notes   page heading, Markdown above the view and below the steps
  [kinds.<id>]          label, color "#rrggbb", optional dark (colour in dark mode) and
                        opacity (0..1, for reference geometry)
  [meshes]              <id> = path of an STL file relative to the guide, in assembled position
  [[joints]]            id, label, origin, axis, min and max in degrees; shown as a slider
  [[parts]]             id, label, kind, and either mesh = <mesh id> or
                        tube = { points, radius, closed = false, smooth = true };
                        optional position, rotation (degrees about x, y, z, applied before
                        position), joint (the part turns with it) and always = true
                        (reference geometry shown in every step, never added)
  [[copies]]            id, label, scale (for example [1, -1, 1] mirrors y), origin (the point
                        the scale is taken about, default [0, 0, 0]), parts and exclude (glob
                        patterns); copy instances are named "<copy>/<part>"
  [[steps]]             title, body (Markdown), camera = { target, position }, and
                        add, move, highlight (glob patterns of instances), from and to
                        (tables of pattern = offset), joints (ids shown in the step),
                        or show = "all" for an overview of every part

A part enters in the step that adds it, sliding from its `from` offset to its `to` offset
(both default to zero, the assembled position), and stays at its last offset until a step
moves it. Every part must be added once and end at its assembled position. `load` resolves
each step to the explicit state of every visible instance, so the browser script only reads
it. Markdown stays unrendered here; build_site renders it.
"""

from dataclasses import dataclass
from fnmatch import fnmatchcase
import math
from pathlib import Path, PurePosixPath
import re
import tomllib


ID = re.compile(r"[a-z0-9][a-z0-9-]*")
COLOR = re.compile(r"#[0-9a-fA-F]{6}")


class GuideError(Exception):
    pass


@dataclass(frozen=True)
class Guide:
    """A validated guide. `data` is JSON-ready; Markdown fields are rendered later."""
    path: str
    meshes: tuple[str, ...]
    data: dict

    @property
    def page(self) -> str:
        """Path of the generated HTML page inside the design directory."""
        return str(PurePosixPath(self.path).with_suffix(".html"))


def load(directory: Path, path: str) -> Guide:
    """Read `path` (relative to the design directory) and validate it."""
    name = f"{directory.name}/{path}"
    try:
        raw = tomllib.loads((directory / path).read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as error:
        raise GuideError(f"{name}: {error}") from error
    return Guide(path, *_Loader(directory, path, name).run(raw))


class _Loader:
    def __init__(self, directory: Path, path: str, name: str) -> None:
        self.directory = directory
        self.base = PurePosixPath(path).parent
        self.name = name

    def fail(self, message: str) -> None:
        raise GuideError(f"{self.name}: {message}")

    # Values ----------------------------------------------------------------

    def table(self, value, where: str) -> dict:
        if not isinstance(value, dict):
            self.fail(f"{where} must be a table")
        return value

    def items(self, value, where: str) -> list:
        if not isinstance(value, list):
            self.fail(f"{where} must be an array")
        return value

    def text(self, table: dict, key: str, where: str, default: str | None = None) -> str:
        value = table.get(key, default)
        if not isinstance(value, str) or not value.strip():
            self.fail(f"{where}: '{key}' must be a non-empty string")
        return value

    def number(self, value, where: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            self.fail(f"{where} must be a number")
        return float(value)

    def vector(self, value, where: str) -> list[float]:
        if not isinstance(value, list) or len(value) != 3:
            self.fail(f"{where} must be an array of 3 numbers")
        return [self.number(v, where) for v in value]

    def ident(self, value, where: str, seen: set[str]) -> str:
        if not isinstance(value, str) or not ID.fullmatch(value):
            self.fail(f"{where}: id must match {ID.pattern}")
        if value in seen:
            self.fail(f"{where}: duplicate id '{value}'")
        seen.add(value)
        return value

    def known(self, table: dict, keys: set[str], where: str) -> None:
        unknown = sorted(set(table) - keys)
        if unknown:
            self.fail(f"{where}: unknown key {', '.join(unknown)}")

    # Sections --------------------------------------------------------------

    def run(self, raw: dict) -> tuple[tuple[str, ...], dict]:
        self.known(raw, {"title", "intro", "notes", "kinds", "meshes", "joints", "parts",
                         "copies", "steps"}, "top level")
        kinds = self.kinds(self.table(raw.get("kinds"), "kinds"))
        meshes = self.meshes(self.table(raw.get("meshes"), "meshes"))
        joints = self.joints(self.items(raw.get("joints", []), "joints"))
        parts = self.parts(self.items(raw.get("parts"), "parts"), kinds, meshes, joints)
        copies = self.copies(self.items(raw.get("copies", []), "copies"), parts)
        instances = [p["id"] for p in parts if not p["always"]]
        instances += [f"{c['id']}/{part}" for c in copies for part in c["parts"]]
        steps = self.steps(self.items(raw.get("steps"), "steps"), instances, joints)
        added = [i for step in steps for i in step["add"]]
        missing = [i for i in instances if i not in added]
        if missing:
            self.fail(f"parts never added by a step: {', '.join(missing)}")
        for step in steps:
            del step["add"]
        used = {p["mesh"] for p in parts if "mesh" in p}
        if set(meshes) - used:
            self.fail(f"unused meshes: {', '.join(sorted(set(meshes) - used))}")
        data = {"title": self.text(raw, "title", "top level"),
                "intro": raw.get("intro", ""), "notes": raw.get("notes", ""),
                "kinds": kinds, "meshes": meshes, "joints": joints, "parts": parts,
                "copies": copies, "steps": steps}
        for key in ("intro", "notes"):
            if not isinstance(data[key], str):
                self.fail(f"'{key}' must be a string")
        return tuple(str(self.base / m) for m in meshes.values()), data

    def kinds(self, raw: dict) -> dict:
        if not raw:
            self.fail("kinds: define at least one kind")
        kinds = {}
        for key, value in raw.items():
            where = f"kinds.{key}"
            self.ident(key, where, set())
            value = self.table(value, where)
            self.known(value, {"label", "color", "dark", "opacity"}, where)
            kind = {"label": self.text(value, "label", where)}
            for name in ("color", "dark"):
                if name in value or name == "color":
                    color = value.get(name)
                    if not isinstance(color, str) or not COLOR.fullmatch(color):
                        self.fail(f"{where}: '{name}' must be a #rrggbb colour")
                    kind[name] = color.lower()
            opacity = self.number(value.get("opacity", 1), f"{where}.opacity")
            if not 0 < opacity <= 1:
                self.fail(f"{where}: 'opacity' must be in (0, 1]")
            kind["opacity"] = opacity
            kinds[key] = kind
        return kinds

    def meshes(self, raw: dict) -> dict:
        meshes = {}
        for key, value in raw.items():
            where = f"meshes.{key}"
            self.ident(key, where, set())
            if not isinstance(value, str) or PurePosixPath(value).suffix.lower() != ".stl":
                self.fail(f"{where} must be a relative path to an .stl file")
            relative = PurePosixPath(value)
            target = PurePosixPath(*(self.base / relative).parts)
            if relative.is_absolute() or ".." in target.parts:
                self.fail(f"{where}: path must stay inside the design directory")
            if not (self.directory / target).is_file():
                self.fail(f"{where}: file not found: {target}")
            meshes[key] = value
        return meshes

    def joints(self, raw: list) -> list:
        joints, seen = [], set()
        for index, value in enumerate(raw):
            where = f"joints[{index}]"
            value = self.table(value, where)
            self.known(value, {"id", "label", "origin", "axis", "min", "max"}, where)
            joint = {"id": self.ident(value.get("id"), where, seen),
                     "label": self.text(value, "label", where),
                     "origin": self.vector(value.get("origin"), f"{where}.origin"),
                     "axis": self.vector(value.get("axis"), f"{where}.axis"),
                     "min": self.number(value.get("min"), f"{where}.min"),
                     "max": self.number(value.get("max"), f"{where}.max")}
            if not any(joint["axis"]):
                self.fail(f"{where}: 'axis' must not be zero")
            if not joint["min"] <= 0 <= joint["max"] or joint["min"] == joint["max"]:
                self.fail(f"{where}: need min <= 0 <= max and min < max")
            joints.append(joint)
        return joints

    def tube(self, raw, where: str) -> dict:
        raw = self.table(raw, where)
        self.known(raw, {"points", "radius", "closed", "smooth"}, where)
        points = self.items(raw.get("points"), f"{where}.points")
        if len(points) < 2:
            self.fail(f"{where}: a tube needs at least 2 points")
        radius = self.number(raw.get("radius"), f"{where}.radius")
        if radius <= 0:
            self.fail(f"{where}: 'radius' must be positive")
        flags = {}
        for name, default in (("closed", False), ("smooth", True)):
            flags[name] = raw.get(name, default)
            if not isinstance(flags[name], bool):
                self.fail(f"{where}: '{name}' must be true or false")
        return {"points": [self.vector(p, f"{where}.points") for p in points],
                "radius": radius, **flags}

    def parts(self, raw: list, kinds: dict, meshes: dict, joints: list) -> list:
        if not raw:
            self.fail("parts: define at least one part")
        parts, seen = [], set()
        joint_ids = {j["id"] for j in joints}
        for index, value in enumerate(raw):
            where = f"parts[{index}]"
            value = self.table(value, where)
            self.known(value, {"id", "label", "kind", "mesh", "tube", "position", "rotation",
                               "joint", "always"}, where)
            part = {"id": self.ident(value.get("id"), where, seen),
                    "label": self.text(value, "label", where),
                    "kind": value.get("kind"),
                    "position": self.vector(value.get("position", [0, 0, 0]), f"{where}.position"),
                    "rotation": self.vector(value.get("rotation", [0, 0, 0]), f"{where}.rotation"),
                    "joint": value.get("joint"),
                    "always": value.get("always", False)}
            if part["kind"] not in kinds:
                self.fail(f"{where}: unknown kind '{part['kind']}'")
            if part["joint"] is not None and part["joint"] not in joint_ids:
                self.fail(f"{where}: unknown joint '{part['joint']}'")
            if not isinstance(part["always"], bool):
                self.fail(f"{where}: 'always' must be true or false")
            if ("mesh" in value) == ("tube" in value):
                self.fail(f"{where}: give exactly one of 'mesh' and 'tube'")
            if "mesh" in value:
                if value["mesh"] not in meshes:
                    self.fail(f"{where}: unknown mesh '{value['mesh']}'")
                part["mesh"] = value["mesh"]
            else:
                part["tube"] = self.tube(value["tube"], f"{where}.tube")
            parts.append(part)
        return parts

    def match(self, patterns, candidates: list[str], where: str) -> list[str]:
        """Instance ids matching any of the glob patterns, in candidate order."""
        patterns = self.items(patterns, where)
        for pattern in patterns:
            if not isinstance(pattern, str) or not any(fnmatchcase(c, pattern) for c in candidates):
                self.fail(f"{where}: pattern {pattern!r} matches no part")
        return [c for c in candidates if any(fnmatchcase(c, p) for p in patterns)]

    def copies(self, raw: list, parts: list) -> list:
        copies, seen = [], {p["id"] for p in parts}
        movable = [p["id"] for p in parts if not p["always"]]
        for index, value in enumerate(raw):
            where = f"copies[{index}]"
            value = self.table(value, where)
            self.known(value, {"id", "label", "scale", "origin", "parts", "exclude"}, where)
            copy = {"id": self.ident(value.get("id"), where, seen),
                    "label": self.text(value, "label", where),
                    "scale": self.vector(value.get("scale", [1, 1, 1]), f"{where}.scale"),
                    "origin": self.vector(value.get("origin", [0, 0, 0]), f"{where}.origin")}
            if not all(copy["scale"]):
                self.fail(f"{where}: 'scale' must not contain zero")
            chosen = self.match(value.get("parts", ["*"]), movable, f"{where}.parts")
            excluded = self.match(value.get("exclude", []), movable, f"{where}.exclude")
            copy["parts"] = [p for p in chosen if p not in excluded]
            if not copy["parts"]:
                self.fail(f"{where}: the copy has no parts")
            copies.append(copy)
        return copies

    def offsets(self, raw, allowed: list[str], where: str) -> dict:
        """Offsets keyed by instance id from a table keyed by glob pattern."""
        result = {}
        for pattern, offset in self.table(raw, where).items():
            matched = [i for i in allowed if fnmatchcase(i, pattern)]
            if not matched:
                self.fail(f"{where}: pattern {pattern!r} matches no part of this step")
            vector = self.vector(offset, f"{where}.{pattern}")
            for instance in matched:
                if instance in result:
                    self.fail(f"{where}: '{instance}' matches more than one pattern")
                result[instance] = vector
        return result

    def steps(self, raw: list, instances: list[str], joints: list) -> list:
        """Resolve each step to `shown`: {instance: {from, to, fresh}} for every visible part.

        A part enters in the step that adds it, sliding from its `from` offset to its `to`
        offset (both default to zero, the assembled position). It stays at its last offset
        in later steps until a step lists it under `move`. Parts added or moved in a step,
        and parts it highlights, are shown fresh (coloured); the others are shown as fitted.
        """
        if not raw:
            self.fail("steps: define at least one step")
        steps, placed = [], {}
        joint_ids = {j["id"] for j in joints}
        zero = [0.0, 0.0, 0.0]
        for index, value in enumerate(raw):
            where = f"steps[{index}]"
            value = self.table(value, where)
            self.known(value, {"title", "body", "camera", "show", "add", "move", "from", "to",
                               "highlight", "joints"}, where)
            camera = self.table(value.get("camera"), f"{where}.camera")
            self.known(camera, {"target", "position"}, f"{where}.camera")
            step = {"title": self.text(value, "title", where),
                    "body": self.text(value, "body", where),
                    "camera": {"target": self.vector(camera.get("target"), f"{where}.camera.target"),
                               "position": self.vector(camera.get("position"),
                                                       f"{where}.camera.position")},
                    "joints": []}
            add = self.match(value.get("add", []), instances, f"{where}.add")
            move = self.match(value.get("move", []), instances, f"{where}.move")
            for instance in add:
                if instance in placed:
                    self.fail(f"{where}: '{instance}' was added by an earlier step")
            for instance in move:
                if instance not in placed:
                    self.fail(f"{where}.move: '{instance}' has not been added yet")
                if instance in add:
                    self.fail(f"{where}: '{instance}' is both added and moved")
            starts = self.offsets(value.get("from", {}), add, f"{where}.from")
            ends = self.offsets(value.get("to", {}), add + move, f"{where}.to")
            if "show" in value and value["show"] != "all":
                self.fail(f"{where}: 'show' can only be \"all\"")
            if value.get("show") == "all":
                if add or move or starts or ends:
                    self.fail(f"{where}: a step that shows all parts cannot add or move parts")
                shown = {i: {"from": placed.get(i, zero), "to": placed.get(i, zero), "fresh": True}
                         for i in instances}
            else:
                shown = {i: {"from": v, "to": v, "fresh": False} for i, v in placed.items()}
                for instance in add:
                    end = ends.get(instance, zero)
                    shown[instance] = {"from": starts.get(instance, end), "to": end, "fresh": True}
                for instance in move:
                    shown[instance] = {"from": placed[instance], "to": ends.get(instance, zero),
                                       "fresh": True}
                for instance in self.match(value.get("highlight", []), instances,
                                           f"{where}.highlight"):
                    if instance not in shown:
                        self.fail(f"{where}.highlight: '{instance}' has not been added yet")
                    shown[instance]["fresh"] = True
                for instance, item in shown.items():
                    placed[instance] = item["to"]
            step["shown"] = shown
            step["add"] = add
            for joint in self.items(value.get("joints", []), f"{where}.joints"):
                if joint not in joint_ids:
                    self.fail(f"{where}: unknown joint '{joint}'")
                step["joints"].append(joint)
            steps.append(step)
        unplaced = [i for i, v in placed.items() if any(v)]
        if unplaced:
            self.fail(f"parts left away from their assembled position: {', '.join(unplaced)}")
        return steps
