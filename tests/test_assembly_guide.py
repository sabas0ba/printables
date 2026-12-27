"""Unit tests for scripts/assembly_guide.py and the assembly page of scripts/build_site.py."""

import json
from pathlib import Path
import re
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import assembly_guide  # noqa: E402
import build_site  # noqa: E402

DESIGN_TOML = """\
title = "Example"
summary = "Example design."
prototype = true
added = 2026-01-02
lang = "ja"
source = "OpenSCAD"
cover = "preview.png"
assembly = "assembly.toml"

[[parts]]
file = "part.stl"
quantity = 2
description = "Part"
"""

GUIDE = """\
title = "組み立て手順"
intro = "前置き。"
notes = "[設計メモ](README.md)"

[kinds.printed]
label = "印刷部品"
color = "#E07B1A"

[kinds.reference]
label = "参考"
color = "#9aa1a9"
dark = "#7d848c"
opacity = 0.3

[meshes]
base = "meshes/base.stl"
pin = "meshes/pin.stl"
robot = "meshes/robot.stl"

[[joints]]
id = "tilt"
label = "チルト"
origin = [0, 10, 5]
axis = [1, 0, 0]
min = -30
max = 30

[[parts]]
id = "robot"
label = "Robot"
kind = "reference"
mesh = "robot"
always = true

[[parts]]
id = "base"
label = "base"
kind = "printed"
mesh = "base"

[[parts]]
id = "pin-1"
label = "pin"
kind = "printed"
mesh = "pin"
position = [1, 2, 3]
rotation = [0, 0, 90]
joint = "tilt"

[[parts]]
id = "pin-2"
label = "pin"
kind = "printed"
mesh = "pin"
joint = "tilt"

[[parts]]
id = "cable"
label = "cable"
kind = "printed"
tube = { radius = 1, points = [[0, 0, 0], [0, 5, 0]] }

[[copies]]
id = "rear"
label = "後側"
scale = [1, -1, 1]
exclude = ["cable"]

[[steps]]
title = "All"
show = "all"
joints = ["tilt"]
camera = { target = [0, 0, 0], position = [100, 100, 100] }
body = "完成形。"

[[steps]]
title = "Base"
add = ["base"]
from = { base = [0, 20, 0] }
to = { base = [0, 5, 0] }
camera = { target = [0, 0, 0], position = [100, 100, 100] }
body = "1. 置く。\\n2. 押す。"

[[steps]]
title = "Pins"
move = ["base"]
add = ["pin-*", "cable"]
from = { "pin-*" = [-10, 0, 0] }
camera = { target = [0, 0, 0], position = [100, 100, 100] }
body = "ピンを差す。"

[[steps]]
title = "Rear"
add = ["rear/*"]
from = { "rear/*" = [0, 40, 0] }
highlight = ["pin-1"]
joints = ["tilt"]
camera = { target = [0, 0, 0], position = [100, 100, 100] }
body = "後側。"
"""


class GuideFixture(unittest.TestCase):
    """A temporary repository with one design and its guide, under the ignored .work/."""

    def setUp(self) -> None:
        (ROOT / ".work").mkdir(exist_ok=True)
        self.tmp = tempfile.TemporaryDirectory(dir=ROOT / ".work")
        self.root = Path(self.tmp.name)
        self.design = self.root / "example"
        (self.design / "meshes").mkdir(parents=True)
        (self.root / "README.md").write_text(
            f"# root\n{build_site.README_START}\n{build_site.README_END}\n", encoding="utf-8")
        (self.root / "LICENSE.md").write_text("license\n", encoding="utf-8")
        (self.design / "design.toml").write_text(DESIGN_TOML, encoding="utf-8")
        (self.design / "README.md").write_text("# Example\n\n[組み立て手順](assembly.toml)\n",
                                               encoding="utf-8")
        for name in ("preview.png", "part.stl", "meshes/base.stl", "meshes/pin.stl",
                     "meshes/robot.stl"):
            (self.design / name).write_bytes(b"x")
        self.write_guide(GUIDE)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def write_guide(self, text: str) -> None:
        (self.design / "assembly.toml").write_text(text, encoding="utf-8")

    def load(self) -> assembly_guide.Guide:
        return assembly_guide.load(self.design, "assembly.toml")

    def assert_error(self, text: str, message: str) -> None:
        self.write_guide(text)
        with self.assertRaisesRegex(assembly_guide.GuideError, re.escape(message)):
            self.load()


class LoadTest(GuideFixture):
    def test_values_are_normalised(self) -> None:
        guide = self.load()
        self.assertEqual(guide.page, "assembly.html")
        self.assertEqual(guide.meshes, ("meshes/base.stl", "meshes/pin.stl", "meshes/robot.stl"))
        self.assertEqual(guide.data["kinds"]["printed"],
                         {"label": "印刷部品", "color": "#e07b1a", "opacity": 1.0})
        pin = guide.data["parts"][2]
        self.assertEqual(pin["position"], [1.0, 2.0, 3.0])
        self.assertEqual(pin["joint"], "tilt")
        self.assertEqual(guide.data["parts"][4]["tube"]["smooth"], True)
        self.assertEqual(guide.data["copies"][0]["parts"], ["base", "pin-1", "pin-2"])
        self.assertEqual(guide.data["copies"][0]["origin"], [0.0, 0.0, 0.0])

    def test_copy_origin(self) -> None:
        self.write_guide(GUIDE.replace('scale = [1, -1, 1]\n', 'scale = [1, -1, -1]\norigin = [0, 0, 36.6]\n'))
        copy = self.load().data["copies"][0]
        self.assertEqual(copy["scale"], [1.0, -1.0, -1.0])
        self.assertEqual(copy["origin"], [0.0, 0.0, 36.6])

    def test_steps_are_resolved_to_positions(self) -> None:
        steps = self.load().data["steps"]
        everything = {"base", "pin-1", "pin-2", "cable", "rear/base", "rear/pin-1", "rear/pin-2"}
        self.assertEqual(set(steps[0]["shown"]), everything)
        self.assertTrue(all(item["fresh"] for item in steps[0]["shown"].values()))
        self.assertEqual(steps[1]["shown"],
                         {"base": {"from": [0.0, 20.0, 0.0], "to": [0.0, 5.0, 0.0], "fresh": True}})
        third = steps[2]["shown"]
        self.assertEqual(third["base"], {"from": [0.0, 5.0, 0.0], "to": [0.0, 0.0, 0.0],
                                         "fresh": True})
        self.assertEqual(third["pin-2"]["from"], [-10.0, 0.0, 0.0])
        self.assertEqual(third["cable"]["from"], [0.0, 0.0, 0.0])
        last = steps[3]["shown"]
        self.assertFalse(last["base"]["fresh"])
        self.assertTrue(last["pin-1"]["fresh"])
        self.assertEqual(last["rear/pin-2"]["from"], [0.0, 40.0, 0.0])
        self.assertEqual(steps[3]["joints"], ["tilt"])

    def test_guide_from_the_repository_loads(self) -> None:
        design = build_site.load_design(ROOT / "bala2-tof-mount")
        self.assertEqual(len(design.assembly.data["steps"]), 9)


class ErrorTest(GuideFixture):
    def test_unknown_kind(self) -> None:
        self.assert_error(GUIDE.replace('kind = "printed"\nmesh = "base"',
                                        'kind = "paper"\nmesh = "base"'),
                          "parts[1]: unknown kind 'paper'")

    def test_missing_mesh_file(self) -> None:
        (self.design / "meshes/pin.stl").unlink()
        self.assert_error(GUIDE, "meshes.pin: file not found: meshes/pin.stl")

    def test_mesh_outside_the_design(self) -> None:
        self.assert_error(GUIDE.replace('"meshes/pin.stl"', '"../pin.stl"'),
                          "meshes.pin: path must stay inside the design directory")

    def test_duplicate_part_id(self) -> None:
        self.assert_error(GUIDE.replace('id = "pin-2"', 'id = "pin-1"'),
                          "parts[3]: duplicate id 'pin-1'")

    def test_mesh_and_tube_together(self) -> None:
        self.assert_error(GUIDE.replace('kind = "printed"\ntube', 'kind = "printed"\nmesh = "pin"\ntube'),
                          "parts[4]: give exactly one of 'mesh' and 'tube'")

    def test_bad_copy_origin(self) -> None:
        self.assert_error(GUIDE.replace('scale = [1, -1, 1]\n', 'scale = [1, -1, 1]\norigin = [0, 0]\n'),
                          "copies[0].origin must be an array of 3 numbers")

    def test_bad_vector(self) -> None:
        self.assert_error(GUIDE.replace("position = [1, 2, 3]", "position = [1, 2]"),
                          "parts[2].position must be an array of 3 numbers")

    def test_pattern_matching_nothing(self) -> None:
        self.assert_error(GUIDE.replace('add = ["base"]', 'add = ["base", "bolt-*"]'),
                          "steps[1].add: pattern 'bolt-*' matches no part")

    def test_offset_for_a_part_not_in_the_step(self) -> None:
        self.assert_error(GUIDE.replace("from = { base = [0, 20, 0] }",
                                        "from = { base = [0, 20, 0], cable = [1, 0, 0] }"),
                          "steps[1].from: pattern 'cable' matches no part of this step")

    def test_part_added_twice(self) -> None:
        self.assert_error(GUIDE.replace('add = ["pin-*", "cable"]', 'add = ["pin-*", "cable", "base"]'),
                          "steps[2]: 'base' was added by an earlier step")

    def test_part_never_added(self) -> None:
        self.assert_error(GUIDE.replace('add = ["pin-*", "cable"]', 'add = ["pin-*"]'),
                          "parts never added by a step: cable")

    def test_part_left_away_from_its_position(self) -> None:
        self.assert_error(GUIDE.replace('move = ["base"]\n', ""),
                          "parts left away from their assembled position: base")

    def test_move_before_add(self) -> None:
        self.assert_error(GUIDE.replace('add = ["base"]', 'add = ["base"]\nmove = ["cable"]'),
                          "steps[1].move: 'cable' has not been added yet")

    def test_unknown_joint_in_step(self) -> None:
        self.assert_error(GUIDE.replace('joints = ["tilt"]\ncamera = { target = [0, 0, 0], '
                                        'position = [100, 100, 100] }\nbody = "後側。"',
                                        'joints = ["pan"]\ncamera = { target = [0, 0, 0], '
                                        'position = [100, 100, 100] }\nbody = "後側。"'),
                          "steps[3]: unknown joint 'pan'")

    def test_unknown_key(self) -> None:
        self.assert_error(GUIDE.replace('title = "Base"', 'title = "Base"\ncolour = "red"'),
                          "steps[1]: unknown key colour")

    def test_unused_mesh(self) -> None:
        (self.design / "meshes/extra.stl").write_bytes(b"x")
        self.assert_error(GUIDE.replace('[meshes]\n', '[meshes]\nextra = "meshes/extra.stl"\n'),
                          "unused meshes: extra")


class PageTest(GuideFixture):
    def build(self) -> Path:
        out = self.root / "site"
        build_site.build(out, self.root)
        return out

    def test_page_is_built_with_data_steps_and_meshes(self) -> None:
        out = self.build()
        html = (out / "example/assembly.html").read_text(encoding="utf-8")
        payload = re.search(r'<script type="application/json" id="assembly-data">(.*?)</script>',
                            html, re.S)[1]
        data = json.loads(payload)
        self.assertEqual(data["meshes"]["pin"], "meshes/pin.stl")
        self.assertEqual(len(data["steps"]), 4)
        self.assertNotIn("body", data["steps"][0])
        self.assertIn('<li class="asm-step" id="step-2">', html)
        self.assertIn("<li>置く。</li>", html)
        self.assertIn('<a href="index.html">設計メモ</a>', html)
        self.assertIn('data-joint="tilt"', html)
        self.assertIn('src="../assets/assembly.js"', html)
        for name in ("meshes/base.stl", "meshes/pin.stl", "meshes/robot.stl"):
            self.assertTrue((out / "example" / name).is_file(), name)
        self.assertEqual(build_site.broken_links(out), [])

    def test_design_page_and_readme_link_to_the_guide(self) -> None:
        out = self.build()
        html = (out / "example/index.html").read_text(encoding="utf-8")
        self.assertIn('<a href="assembly.html">Assembly guide</a> <span>(4 steps)</span>', html)
        self.assertIn('<a href="assembly.html">組み立て手順</a>', html)

    def test_payload_cannot_close_the_script_element(self) -> None:
        self.write_guide(GUIDE.replace('label = "後側"', 'label = "</script><b>"'))
        out = self.build()
        html = (out / "example/assembly.html").read_text(encoding="utf-8")
        payload = re.search(r'id="assembly-data">(.*?)</script>', html, re.S)[1]
        self.assertEqual(json.loads(payload)["copies"][0]["label"], "</script><b>")

    def test_guide_named_as_a_page_is_an_error(self) -> None:
        text = DESIGN_TOML.replace('assembly = "assembly.toml"', 'assembly = "README.md"')
        (self.design / "design.toml").write_text(text, encoding="utf-8")
        with self.assertRaisesRegex(build_site.SiteError, "'assembly' must name a .toml file"):
            build_site.load_design(self.design)


if __name__ == "__main__":
    unittest.main()
