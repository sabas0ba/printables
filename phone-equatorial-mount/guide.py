"""Assembly instructions from one list of steps.

Writes steps.png, the parts list and the instructions in README.md, and the data
of the 3D assembly page: assembly.toml with the meshes in assembly/. Positions
are the assembled ones at latitude 35 degrees, hour angle 0, declination 30.
"""

import json
import math
from pathlib import Path

import cadquery as cq
import numpy as np
from PIL import Image

import check
import generate as g
import render


DIRECTORY = Path(__file__).resolve().parent
LATITUDE, DECLINATION = 35.0, 30.0
LITE, RING = "rollercan-lite", "roller485"
KINDS = {"printed": ("印刷部品", "#e07b1a", None), "bolt": ("印刷ボルト", "#c2185b", None),
         "device": ("モータと CoreS3", "#3b4046", "#5b626b"), "screw": ("M3 のねじとナット", "#8a8f96", "#c4c9cf"),
         "phone": ("スマホ", "#2563c9", None), "cable": ("電線とケーブル", "#2e9e48", None)}
NUT = 2.4


# Shapes ------------------------------------------------------------------------------

def m3(seat, tip, length, countersunk):
    """M3 screw with its head's bearing face (socket head) or top (countersunk head) at seat."""
    body = g.cylinder("z", (0, 0, -length), 3, length)
    head = (cq.Workplane("XY", origin=(0, 0, -1.7)).circle(1.5).workplane(offset=1.7).circle(3).loft()
            if countersunk else g.cylinder("z", (0, 0, 0), 5.5, 3))
    side = (1, 0, 0) if abs(tip[0]) < 0.5 else (0, 1, 0)
    return g.place(body.union(head), seat, side, tuple(-t for t in tip))


def nut(center, axis):
    side = (1, 0, 0) if abs(axis[0]) < 0.5 else (0, 1, 0)
    return g.place(cq.Workplane("XY").polygon(6, 5.5 / math.cos(math.pi / 6)).extrude(NUT), center, side, axis)


def tube(chain, radius):
    """Cable along a chain of points."""
    points = [cq.Vector(*map(float, p)) for p in chain[::4]] + [cq.Vector(*map(float, chain[-1]))]
    return render.tube([p.toTuple() for p in points], radius)


def real_bolts(places):
    result = []
    for seat, tip in places:
        side = (1, 0, 0) if abs(tip[0]) < 0.5 else (0, 1, 0)
        result.append(g.place(g.bolt(), seat, side, tuple(-t for t in tip)))
    return check.compound(result)


def output_screws(name):
    offset = g.MOTOR_SCREW_CIRCLE / 2 / math.sqrt(2)
    motor = g.MOTORS[name]
    return check.compound([m3((g.COUPLER_FACE + motor["seat"], -g.CENTRE + y, g.DRIVES[name].WHEEL_Z + z), (-1, 0, 0), motor["screw"], True)
                           for y in (-offset, offset) for z in (-offset, offset)])


def clamp_screws(name):
    rear = g.corner_plane(name) - g.MOTOR_CORNER
    inner = rear + g.CLAMP_PRELOAD + 4.8
    return check.compound([part for y, z in g.CLAMP_SCREWS for part in (
        m3((rear - g.CLAMP_THICKNESS, -g.CENTRE + y, g.DRIVES[name].WHEEL_Z + z), (1, 0, 0), 14, True),
        nut((inner, -g.CENTRE + y, g.DRIVES[name].WHEEL_Z + z), (1, 0, 0)))])


def joint_screws(length, seat):
    return check.compound([part for x, y in g.joint_screws() for part in (
        m3((x, y, g.JOINT_SEAT), (0, 0, 1), length, False), nut((x, y, seat), (0, 0, 1)))])


def instances():
    """id: (label, kind, shape in the world)."""
    polar = lambda shape: g.world(shape, LATITUDE)                              # noqa: E731
    dec = lambda shape: polar(g.dec_place(shape))                               # noqa: E731
    size = {"width": 78.0, "thickness": 9.0, "length": 163.0}

    def pointing(shape):
        return polar(shape.rotate((0, 0, g.DEC_Z), (1, 0, g.DEC_Z), -DECLINATION))

    result = {}
    for tag, name, put, head in (("polar", LITE, polar, g.polar_head()), ("dec", RING, dec, g.dec_head())):
        parts, w = check.drive_parts(name), g.DRIVES[name]
        result[f"{tag}-motor"] = ("RollerCAN Lite" if tag == "polar" else "Roller485", "device", put(parts["motor"]))
        result[f"{tag}-coupler"] = (f"coupler-{name}", "printed", put(parts["coupler"]))
        result[f"{tag}-output-screws"] = ("M3 皿ねじ", "screw", put(output_screws(name)))
        result[f"{tag}-worm"] = ("worm", "printed", put(parts["worm"]))
        result[f"{tag}-carrier"] = (f"carrier-{name}", "printed", put(parts["carrier"]))
        result[f"{tag}-clamp"] = ("motor-clamp", "printed", put(parts["clamp"]))
        result[f"{tag}-clamp-screws"] = ("M3 × 14 皿ねじとナット", "screw", put(clamp_screws(name)))
        result[f"{tag}-head"] = (f"{tag}-head", "printed", put(head))
        result[f"{tag}-bushing"] = ("bushing", "printed", put(parts["bushing"]))
        result[f"{tag}-cap"] = (f"bearing-cap-{tag}", "printed", put(parts["cap"]))
        result[f"{tag}-carrier-bolts"] = ("bolt", "bolt", put(real_bolts(
            [((x, y, w.RAIL[1]), (0, 0, 1)) for x, y in w.CARRIER_BOLTS]
            + [((*w.BUSHING_AT, w.RAIL[1] - g.BUSHING_HEAD[1]), (0, 0, 1))])))
        result[f"{tag}-cap-bolts"] = ("bolt", "bolt", put(real_bolts([((x, g.CAP_EAR, z), (0, -1, 0)) for x, z in w.CAP_BOLTS])))
    result["polar-spindle"] = ("spindle-polar", "printed", polar(g.spindle(LITE)))
    quarter = lambda shape: g.dec_place(shape.rotate((0, 0, 0), (0, 0, 1), 90)) # noqa: E731
    result["dec-spindle"] = ("spindle-dec", "printed", pointing(quarter(g.spindle(RING))))
    result["arm"] = ("arm", "printed", polar(g.arm()))
    result["arm-bolts"] = ("bolt", "bolt", polar(real_bolts(
        [((g.DEC_X - z, -x, g.AXIAL_PLAY + g.ARM_RECESS), (0, 0, 1)) for x, z in g.ARM_BOLTS])))
    result["polar-joint-screws"] = ("M3 × 14 六角穴付きボルトとナット", "screw", polar(joint_screws(14, g.ARM_NUT)))
    result["dec-joint-screws"] = ("M3 × 10 六角穴付きボルトとナット", "screw", pointing(quarter(joint_screws(10, g.CRADLE_NUT))))
    cradle = check.cradle_parts(**size)
    labels = {"cradle": "cradle", "jaw-right": "jaw-right", "jaw-left": "jaw-left", "screw": "screw", "knob": "knob",
              "ledges": "ledge"}
    for name, label in labels.items():
        result[name] = (label, "printed", pointing(g.cradle_place(cradle[name])))
    seat = size["length"] / 2 - g.LEDGE_FOOT / 2
    result["ledge-bolts"] = ("bolt", "bolt", pointing(g.cradle_place(real_bolts(
        [((0, g.SPINE[1], side * seat), (0, -1, 0)) for side in (-1, 1)]))))
    result["phone"] = ("スマホ", "phone", pointing(g.cradle_place(cradle["phone"])))

    result["azimuth-plate"] = ("azimuth-plate", "printed", g.azimuth_plate())
    result["base"] = ("base", "printed", g.base())
    result["azimuth-screws"] = ("adjuster", "printed", check.compound([g.place(
        g.adjuster().translate((0, 0, g.ADJUSTER_LENGTH)), (side * g.AZIMUTH_TAB, *g.AZIMUTH_SCREW), (0, 1, 0), (side, 0, 0))
        for side in (-1, 1)]))
    result["core-stand"] = ("core-stand", "printed", g.core_stand())
    result["core-rail"] = ("core-rail", "printed", g.core_rail())
    result["stand-bolts"] = ("bolt", "bolt", real_bolts(
        [((dx, g.STAND_FOOT_Y, g.STAND_TOP + g.STAND_FOOT_T), (0, 0, -1)) for dx in g.STAND_BOLTS]))
    result["rail-bolts"] = ("bolt", "bolt", real_bolts(
        [((g.STACK_X + dx, g.STAND_FACE + g.STAND_WALL, g.HOLDER_BOLT), (0, -1, 0)) for dx in g.STAND_BOLTS]))
    a = math.radians(LATITUDE)
    lock = (g.LOCK_RADIUS * math.sin(a), g.HINGE_Z - g.LOCK_RADIUS * math.cos(a))
    result["hinge-bolts"] = ("bolt", "bolt", real_bolts(
        [((side * g.TOWER[1], y, z), (-side, 0, 0)) for side in (-1, 1) for y, z in ((0, g.HINGE_Z), lock)]))
    (y, z), direction = g.latitude_screw(LATITUDE)
    result["latitude-screw"] = ("adjuster", "printed", g.place(
        g.adjuster().translate((0, 0, g.ADJUSTER_LENGTH)), (g.LATITUDE_SCREW_X, y, z), (1, 0, 0), (0, -direction[0], -direction[1])))
    result["cores3"] = ("Base DIN、PwrCAN、CoreS3", "device", check.stack())
    head = g.RAIL_Y + g.INSERT_SCREW - g.INSERT_GRIP
    result["rail-screws"] = ("M3 × 12 皿ねじ", "screw", check.compound(
        [m3((g.STACK_X + dx, head, g.STACK_Z + g.STACK_WIDTH / 2), (0, -1, 0), 12, True) for dx in (-g.ports.INSERTS / 2, g.ports.INSERTS / 2)]))
    import cables
    for name, label, chain, radius, put in (
            ("xt30-cable", "XT30 ケーブル (付属)", cables.xt30(LATITUDE)[0], cables.XT30_RADIUS, None),
            ("wires-base", "Roller485 の電線", np.concatenate([cables.terminal_side()[0], cables.shaft_side(LATITUDE)[0][::-1]]), g.WIRES / 2, None),
            ("wires-arm", "Roller485 の電線", np.concatenate([c for c, _ in cables.arm_side().values()]), g.WIRES / 2, polar)):
        line = tube(chain, radius)
        result[name] = (label, "cable", put(line) if put else line)
    return result


# Directions in which parts are put on, turned into the world.
def polar_way(x, y, z):
    tilt = math.radians(LATITUDE - 90)
    return (x, y * math.cos(tilt) - z * math.sin(tilt), y * math.sin(tilt) + z * math.cos(tilt))


def dec_way(x, y, z):
    return polar_way(-z, -x, y)


# Steps: title, {part: offset it comes from}, parts shown around them, camera, instructions.

def steps():
    p, q = polar_way, dec_way
    drives = lambda *names: [f"{tag}-{n}" for tag in ("polar", "dec") for n in names]        # noqa: E731

    def both(**offsets):
        return {f"{tag}-{n.replace('_', '-')}": way(*o) for tag, way in (("polar", p), ("dec", q)) for n, o in offsets.items()}

    polar_view, dec_view = p(0.55, 0.75, -0.65), q(0.55, 0.75, -0.65)
    return [
        ("継手をモータに留める",
         both(motor=(0, 0, 0), coupler=(25, 0, 0), output_screws=(55, 0, 0)), [], p(0.9, 0.5, -0.4),
         ["RollerCAN Lite: `coupler-rollercan-lite` を出力面に当て、付属の M3 × 5 皿ねじ 4 本で留めます。",
          "Roller485: カバーのねじ 4 本を外し、カバーは付けたまま `coupler-roller485` (縁に切り欠きがある方) を当て、付属の M3 × 14 皿ねじ 4 本で留めます。",
          "モータの回転部を手で回し、ねじの先が当たらず軽く回ることを確かめます。"]),
        ("ウォームとモータを台に入れる",
         both(carrier=(0, 0, 0), worm=(0, 40, 0), motor=(-45, 0, 0), coupler=(-45, 0, 0), output_screws=(-45, 0, 0),
              clamp=(-75, 0, 0), clamp_screws=(-95, 0, 0)), [], p(-0.55, 0.9, -0.35),
         ["`worm` の軸受と、台の軸受の溝に樹脂用のグリスを塗り、溝の開いた側から `worm` を置きます。",
          "台の側面の溝に M3 ナットを 2 個入れます。継手の突起とウォームの溝の向きを合わせ、モータを後ろから差し込みます。",
          "`motor-clamp` のかぎを台の開いた側に掛け、M3 × 14 皿ねじ 2 本を軽く締めます。ウォームを手で回し、最も軽く回る位置でモータが落ち着いてから本締めします。"]),
        ("台を軸受に仮留めする",
         both(head=(0, 0, 0), carrier=(0, 0, -45), worm=(0, 0, -45), motor=(0, 0, -45), coupler=(0, 0, -45),
              output_screws=(0, 0, -45), clamp=(0, 0, -45), clamp_screws=(0, 0, -45), bushing=(0, 0, -70),
              carrier_bolts=(0, 0, -100)), [], polar_view,
         ["`carrier-rollercan-lite` は `polar-head` に、`carrier-roller485` は `dec-head` に付けます。",
          "台の四角い穴に `bushing` を入れ、印刷ボルト 1 本を通します。隣の長穴にも印刷ボルトを 1 本通し、どちらも手で動く程度に留めます。"]),
        ("軸を載せて押さえる",
         {"polar-spindle": p(0, 45, 0), "polar-cap": p(0, 85, 0), "polar-cap-bolts": p(0, 115, 0),
          "dec-spindle": q(0, 45, 0), "dec-cap": q(0, 85, 0), "dec-cap-bolts": q(0, 115, 0)},
         drives("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts"), p(0.6, 0.9, 0.55),
         ["`spindle` の軸と V 溝にグリスを塗り、歯車をウォームに合わせながら軸を V 溝に載せます。歯が当たるときは、モータを手で少し回します。",
          "`bearing-cap` を載せ、印刷ボルト 4 本を対角の順に少しずつ締めます。軸のがたが消え、手で軽く回る位置で止めます。"]),
        ("歯車のかみ合いを合わせる", {}, drives("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts"),
         polar_view,
         ["厚さ 0.1 mm 程度の紙を歯車とウォームの間に挟み、`bushing` の六角を回して、台を歯車へ軽く押し付けます。動く範囲は ±1 mm です。",
          "`bushing` を六角で押さえたまま、印刷ボルト 2 本を締めます。台は偏心で決まった位置に固定され、どちらの向きにも動きません。",
          "紙を抜き、モータを手で回して歯車を 1 周させます。重い所があれば、わずかに離して締め直します。"]),
        ("赤緯の駆動部を腕に留める",
         {"arm": p(0, 0, -45), "arm-bolts": p(0, 0, -80)},
         [f"dec-{n}" for n in ("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts")],
         p(-0.7, 0.6, -0.75),
         ["腕の広い端を `dec-head` の底に当て、下から印刷ボルト 4 本で締めます。机の上で支えやすいように、腕を極軸に付ける前に行います。"]),
        ("腕を極軸の軸に留める",
         {**{f"dec-{n}": p(0, 0, 50) for n in ("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts")},
          "arm": p(0, 0, 50), "arm-bolts": p(0, 0, 50), "polar-joint-screws": p(0, 0, -70)},
         [f"polar-{n}" for n in ("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts")],
         p(-0.8, 0.8, -0.35),
         ["腕の上面の六角の穴に M3 ナット 4 個を入れ、腕を軸の先端の平らな面に合わせて載せます。",
          "歯車の側の 4 つの穴から M3 × 14 六角穴付きボルトを入れ、軸の長さが 85 mm 以上で太さ 6 mm 以下の六角ドライバー (2.5 mm) で締めます。"]),
        ("スマホの受けを組む",
         {"cradle": (0, 0, 0), "screw": q(0, 0, 0), "jaw-right": p(0, -35, 0), "jaw-left": p(0, 35, 0), "knob": (0, 0, 0),
          "ledges": (0, 0, 0), "ledge-bolts": tuple(-40 * v for v in p(0, -math.cos(math.radians(30)), math.sin(math.radians(30))))}, [],
         p(-0.5, -0.85, 0.75),
         ["`knob` を `screw` の中央の六角にはめ、`jaw-right` と `jaw-left` を両端から同じ深さまでねじ込みます。",
          "つまみを受けの中央の窓に合わせ、爪をレールの切り欠きから入れます。つまみを回すと、左右の爪が同じだけ外へ動きます。",
          "`ledge` 2 個を背骨に載せ、裏から印刷ボルト 1 本ずつで留めます。"]),
        ("スマホの受けを赤緯の軸に留める",
         {**{n: p(-45, 0, 0) for n in ("cradle", "screw", "jaw-right", "jaw-left", "knob", "ledges", "ledge-bolts")},
          "dec-joint-screws": p(70, 0, 0)},
         ["arm"] + [f"dec-{n}" for n in ("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts")],
         p(0.8, -0.8, 0.6),
         ["受けの前後の溝に M3 ナットを 2 個ずつ入れ、受けを軸の先端の平らな面に合わせます。",
          "歯車の側から M3 × 10 六角穴付きボルト 4 本を、前と同じドライバーで締めます。"]),
        ("台座と CoreS3 の受けを組む",
         {"azimuth-plate": (0, 0, -35), "base": (0, 0, 0), "azimuth-screws": (0, 0, 0), "core-stand": (0, 0, 60), "stand-bolts": (0, 0, 100),
          "core-rail": (0, -60, 0), "rail-bolts": (0, 60, 0)}, [], (-0.7, -1.0, 0.75),
         ["`core-stand` を台座の 2 つの台に載せ、長穴の中央で印刷ボルト 2 本を留めます。",
          "`core-rail` を `core-stand` の南側に当て、裏から印刷ボルト 2 本で留めます。",
          "台座を `azimuth-plate` の丸い軸に載せ、`adjuster` 2 本を左右から突起に当てます。"]),
        ("CoreS3 をレールに付ける",
         {"cores3": (0, -60, 0), "rail-screws": (0, 60, 0)}, ["azimuth-plate", "base", "azimuth-screws", "core-stand", "core-rail", "stand-bolts", "rail-bolts"],
         (-0.9, 0.55, 0.6),
         ["Base DIN に取付用の耳が付いていれば外します。DIN レールの留め具は残します。",
          "画面を正面にした普通の向きで、Base DIN の背面の溝を `core-rail` に掛けます。下側の爪をレールの下の縁に入れてから上側を押し、留め具を閉じます。",
          "裏から M3 × 12 皿ねじ 2 本を Base DIN のねじ穴に入れます。ねじ込みは 2.2 mm です。止まったら締めるのをやめます。左右と上下の面はすべて空きます。"]),
        ("極軸の駆動部を支柱に付ける",
         {"hinge-bolts": (0, 0, 0), "latitude-screw": (0, -30, -20)},
         ["azimuth-plate", "base", "azimuth-screws", "core-stand", "core-rail", "stand-bolts", "rail-bolts", "cores3", "rail-screws", "arm", "arm-bolts",
          "cradle", "screw", "jaw-right", "jaw-left", "knob", "ledges", "ledge-bolts"]
         + drives("head", "carrier", "worm", "motor", "coupler", "clamp", "bushing", "carrier-bolts", "spindle", "cap", "cap-bolts"),
         (0.9, -1.0, 0.5),
         ["`polar-head` を支柱の間に入れ、左右の外側から印刷ボルト 2 本ずつで軽く留めます。",
          "`adjuster` を東の支柱の内側のねじ穴に入れ、受けのてこに当てます。目盛りを見て緯度を合わせます。"]),
        ("配線する",
         {"xt30-cable": (-40, 0, 0), "wires-base": (-60, 0, 0), "wires-arm": p(0, 40, 0)},
         ["azimuth-plate", "base", "azimuth-screws", "core-stand", "core-rail", "stand-bolts", "rail-bolts", "latitude-screw", "hinge-bolts", "cores3", "rail-screws",
          "arm", "arm-bolts"] + drives("head", "carrier", "worm", "motor", "coupler", "clamp", "spindle", "cap"),
         (-1.0, -0.6, 0.35),
         ["XT30 ケーブルを PwrCAN の左側の端子と RollerCAN Lite につなぎます。緯度 40° までは上の端子、それより北では下の端子を使います。張りや余りは、`core-stand` を南北に ±4 mm、`core-rail` を上下に ±4 mm 動かして調整します。",
          "Roller485 の電線は「Roller485 の電線の経路」の順に通し、結束バンドで 3 か所を留めます。",
          "AC アダプタのプラグを PwrCAN の下側の DC ジャックに差します。CoreS3 の充電や書き込みには左側の USB-C を使えます。"]),
    ]


HARDWARE = [
    ("RollerCAN Lite", "M3 × 5 皿ねじ", 4, "継手とモータ", 1), ("Roller485", "M3 × 14 皿ねじ", 4, "継手とモータ", 1),
    ("RollerCAN Lite", "M3 × 14 皿ねじ", 4, "`motor-clamp`", 2),
    ("両方 (2 本ずつ)", "M3 × 14 六角穴付きボルト", 4, "極軸の軸と腕", 7),
    ("RollerCAN Lite", "M3 × 10 六角穴付きボルト", 4, "赤緯の軸とスマホの受け", 9),
    ("RollerCAN Lite", "M3 × 12 皿ねじ", 2, "`core-rail` と Base DIN", 11),
    ("両方 (合わせて 12 個)", "M3 ナット", 12, "`motor-clamp` 4、腕 4、スマホの受け 4", "2、7、9"),
]
PURPOSE = {
    "base": ("台座。緯度を合わせる支柱と、方位の突起付き", "10"),
    "azimuth-plate": ("台座の下に敷く回転板。方位の微動ねじの受け付き", "10"),
    "adjuster": ("手回しの微動ねじ。緯度 1、方位 2", "10、12"),
    "core-stand": ("レールの脚。南北に動かして留める", "10"),
    "core-rail": ("CoreS3 を背面で留める DIN レール。上下に動かして留める", "10、11"),
    "polar-head": ("極軸の V 溝の軸受。緯度の支点とてこ付き", "3"),
    "dec-head": ("赤緯軸の V 溝の軸受", "3"),
    "bearing-cap-polar": ("極軸の押さえ。時角の指針付き", "4"),
    "bearing-cap-dec": ("赤緯軸の押さえ。赤緯の指標付き", "4"),
    "spindle-polar": ("極軸の軸と歯数 60 の歯車。長い方", "4"),
    "spindle-dec": ("赤緯軸の軸と歯数 60 の歯車。短い方", "4"),
    "carrier-rollercan-lite": ("ウォームと RollerCAN Lite の台", "2"),
    "carrier-roller485": ("ウォームと Roller485 の台。結束バンドの溝付き", "2"),
    "motor-clamp": ("モータの押さえ板", "2"),
    "coupler-rollercan-lite": ("RollerCAN Lite の継手", "1"),
    "coupler-roller485": ("Roller485 の継手。縁に切り欠き 1 つ", "1"),
    "worm": ("ウォーム。右ねじ。両軸で共通", "2"),
    "bushing": ("軸間を決める偏心ブッシュ", "3"),
    "arm": ("極軸と赤緯軸をつなぐ腕。時角の目盛りと結束バンドの溝付き", "6"),
    "cradle": ("スマホの受け", "8"),
    "ledge": ("スマホの両端の受け", "8"),
    "jaw-right": ("右側の爪。右ねじ", "8"), "jaw-left": ("左側の爪。左ねじ", "8"),
    "screw": ("爪を動かすねじ。右ねじと左ねじ", "8"), "knob": ("ねじのつまみ", "8"),
    "bolt": ("印刷ボルト。軸の押さえ 8、台 4、腕 4、支柱 4、両端の受け 2、CoreS3 の受け 4", "3、4、6、8、10、12"),
}


# Output -------------------------------------------------------------------------------

def replace_section(text, start, end, content):
    """Replace what stands between two lines of the README that both stay."""
    if text.count(f"\n{start}\n") != 1 or text.count(f"\n{end}\n") != 1:
        raise ValueError(f"README.md needs the lines {start!r} and {end!r} once")
    head, rest = text.split(f"\n{start}\n")
    _, tail = rest.split(f"\n{end}\n")
    return f"{head}\n{start}\n\n{content}\n\n{end}\n{tail}"


def readme(plan):
    total = sum(count for count, _, _ in g.PARTS.values())
    rows = [f"印刷部品は {len(g.PARTS)} 種類、{total} 個です。", "", "| 部品 | 個数 | 用途 | 使う手順 |", "| --- | ---: | --- | --- |"]
    rows += [f"| [{n}]({n}.stl) | {count} | {PURPOSE[n][0]} | {PURPOSE[n][1]} |" for n, (count, _, _) in g.PARTS.items()]
    rows += ["", "モータの付属品のうち、次のねじとナットを使います。", "", "| 付属元 | 品 | 個数 | 使う場所 | 使う手順 |", "| --- | --- | ---: | --- | --- |"]
    rows += [f"| {source} | {item} | {count} | {place} | {step} |" for source, item, count, place, step in HARDWARE]
    text = []
    for number, (title, _, _, _, body) in enumerate(plan, 1):
        text += [f"#### {number}. {title}", "", *(f"- {line}" for line in body), ""]
    path = DIRECTORY / "README.md"
    content = replace_section(path.read_text(encoding="utf-8"), "### 部品一覧", "### 工具と消耗品", "\n".join(rows))
    path.write_text(replace_section(content, "### 手順", "## 使い方", "\n".join(text).strip()), encoding="utf-8")


def picture(plan, shapes):
    """One panel per step: new parts in colour, half way along their path."""
    colors = {"printed": (240, 160, 90), "bolt": (214, 70, 120), "device": (86, 94, 104), "screw": (60, 66, 74), "phone": (70, 130, 190), "cable": (70, 160, 90)}
    meshes = {name: render.mesh(shape, "screw") for name, (_, _, shape) in shapes.items()}
    columns, width, height = 3, 580, 500
    rows = -(-len(plan) // columns)
    image = Image.new("RGB", (20 + columns * (width + 20), 20 + rows * (height + 20)), render.BACKGROUND)
    for index, (title, new, around, view, _) in enumerate(plan):
        scene = [render.with_color(*meshes[name], (170, 190, 202) if shapes[name][1] != "device" else (120, 128, 138)) for name in around]
        for name, offset in new.items():
            vertices, normals = meshes[name]
            scene.append(render.with_color(vertices + 0.75 * render.np.array(offset, float), normals, colors[shapes[name][1]]))
        if index < 3:             # both drives are alike: show the polar one
            kept = [n for n in new if n.startswith("polar")]
            scene = [render.with_color(meshes[n][0] + 0.75 * render.np.array(new[n], float), meshes[n][1], colors[shapes[n][1]]) for n in kept]
        elif index in (3, 4):
            names = [n for n in around if n.startswith("polar")]
            scene = [render.with_color(*meshes[n], (170, 190, 202)) for n in names]
            scene += [render.with_color(meshes[n][0] + 0.75 * render.np.array(o, float), meshes[n][1], colors[shapes[n][1]])
                      for n, o in new.items() if n.startswith("polar")]
        x, y = 20 + (index % columns) * (width + 20), 20 + (index // columns) * (height + 20)
        render.draw_scene(image, scene, (x, y, width, height), *render.camera(view), f"STEP {index + 1}", padding=30)
    image.save(DIRECTORY / "steps.png", optimize=True)


def page(plan, shapes):
    """assembly.toml and the meshes of the 3D assembly page (see scripts/assembly_guide.py)."""
    folder = DIRECTORY / "assembly"
    folder.mkdir(exist_ok=True)
    text = lambda value: json.dumps(value, ensure_ascii=False)                  # noqa: E731
    lines = ["# Written by guide.py. World coordinates: x east, y north, z up, in mm.", "",
             'title = "組み立て手順"',
             'intro = "手順を選ぶと、その手順で付ける部品が組み付け位置へ動きます。ドラッグで回転、スクロールかピンチで拡大できます。"',
             'notes = "部品の個数、ねじ、配線、使い方は [README](README.md) にあります。"', ""]
    for name, (label, color, dark) in KINDS.items():
        lines += [f"[kinds.{name}]", f"label = {text(label)}", f'color = "{color}"', *([f'dark = "{dark}"'] if dark else []), ""]
    lines.append("[meshes]")
    for name, (_, _, shape) in shapes.items():
        cq.exporters.export(cq.Workplane().add(g.shape_of(shape)), str(folder / f"{name}.stl"), tolerance=0.3, angularTolerance=0.8,
                            opt={"ascii": False})
        lines.append(f'{name} = "assembly/{name}.stl"')
    lines.append("")
    for name, (label, kind, _) in shapes.items():
        lines += ["[[parts]]", f'id = "{name}"', f"label = {text(label)}", f'kind = "{kind}"', f'mesh = "{name}"', ""]
    center = [0, 0, 110]
    lines += ["[[steps]]", 'title = "完成形"', 'show = "all"', f"camera = {{ target = {center}, position = [330, -330, 300] }}",
              'body = "緯度 35°、時角 0 時、赤緯 +30° の状態です。"', ""]
    present, place = set(), {}
    last = {name: number for number, step in enumerate(plan) for name in step[1]}
    for number, (title, new, _, view, body) in enumerate(plan):
        added = [n for n in new if n not in present]
        moved = [n for n in new if n in present]
        vector = lambda v: "[" + ", ".join(f"{round(c, 2):g}" for c in v) + "]"                # noqa: E731
        start = {n: new[n] for n in added}
        # A part that is used again later waits where the next step picks it up.
        end = {}
        for name in new:
            later = next((s[1][name] for s in plan[number + 1:] if name in s[1]), None)
            end[name] = later if later is not None and number < last[name] else (0, 0, 0)
        start = {n: tuple(a + b for a, b in zip(new[n], end[n])) for n in added}
        size = 1 / math.sqrt(sum(c * c for c in view))
        eye = [round(c + 330 * v * size) for c, v in zip(center, view)]
        lines += ["[[steps]]", f"title = {text(title)}"]
        if added:
            lines.append(f"add = {json.dumps(added)}")
        if moved:
            lines.append(f"move = {json.dumps(moved)}")
        if start:
            lines.append("from = { " + ", ".join(f"{n} = {vector(v)}" for n, v in start.items()) + " }")
        if any(any(v) for v in end.values()):
            lines.append("to = { " + ", ".join(f"{n} = {vector(v)}" for n, v in end.items() if any(v)) + " }")
        lines += [f"camera = {{ target = {center}, position = {eye} }}",
                  'body = """\n' + "\n".join(f"- {line}" for line in body) + '\n"""', ""]
        present.update(new)
        place.update(end)
    if missing := set(shapes) - present:
        lines_missing = sorted(missing)
        # The phone is put on last, by the user.
        lines += ["[[steps]]", 'title = "スマホを載せる"', f"add = {json.dumps(lines_missing)}",
                  "from = { " + ", ".join(f"{n} = {vector(tuple(60 * c for c in polar_way(0, -0.87, 0.5)))}" for n in lines_missing) + " }",
                  f"camera = {{ target = {center}, position = [-250, -300, 300] }}",
                  'body = "両端の受けを長さの目盛りに合わせ、つまみを回して爪で挟みます。"', ""]
    (DIRECTORY / "assembly.toml").write_text("\n".join(lines), encoding="utf-8")


def main():
    plan, shapes = steps(), instances()
    unknown = {n for step in plan for n in (*step[1], *step[2])} - set(shapes)
    if unknown:
        raise ValueError(f"unknown parts in the steps: {sorted(unknown)}")
    readme(plan)
    picture(plan, shapes)
    page(plan, shapes)


if __name__ == "__main__":
    main()
