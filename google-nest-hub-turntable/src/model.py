"""Google Nest Hub (第 2 世代) 用ターンテーブルの typedsolid モデル。

印刷部品は台座 base と回転板 platter の 2 点で、組立の位置 (回転範囲の中央) で定義する。
相手部品 (本体の底面と外形、プラグ、ケーブル) は keepout で置き、回転板に付いて回るものは
attached_to で回転板に付ける。回転は z 軸まわりの回転関節として、中央位置から左右に
MIN_TRAVEL_DEG の全域で干渉と隙間を検査する。
"""
from __future__ import annotations

from typedsolid import (
    Assembly,
    Box,
    Chamfer,
    Clearance,
    Cylinder,
    Fdm,
    Feature,
    Joint,
    Keepout,
    ManufacturingPlan,
    Model,
    Move,
    Orientation,
    Part,
    Policy,
    RevoluteJoint,
    Step,
    Sweep,
    bevel_edge,
    inner_chamfer,
    round_edge,
)

from params import *  # noqa: F403  寸法の一覧は params.py にある

TOUCH = Clearance(default=0.0)   # 相手部品に接して置くもの
EPS = 0.5                        # 重ねて結合する feature の重なり

FDM = Fdm(min_wall_mm=1.2, overhang_angle_deg=45.0, bridge_max_mm=5.0)
FDM_SOURCE = "Bambu Lab A2L、0.4 mm ノズル、PLA。45° までの張り出しと 5 mm までのブリッジを支持なしで造形する"


def box(x, y, z):
    """x, y, z の範囲 (各 (下限, 上限)) の直方体。"""
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic"):
    return Feature(id, shape, role, "add")


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def disc(radius, z):
    return Cylinder("z", (0.0, 0.0), radius, z)


# ---- 台座 ----
# 中心の円板 (すべり面) が回転板を支え、中空の軸が回転板の穴で中心を決める。回転板の下面と台座の
# 上面は LAND_HEIGHT 離れ、本体を押して回転板が傾いたときだけ外周で当たる。後側の外周の外に立つ柱に
# 回転板のタブが当たって回転が止まる。ケーブルは軸の中を下り、下面の溝から後ろへ出る。
def base_features():
    w = BASE_GROOVE_WIDTH / 2
    return (
        add("plate", disc(BASE_RADIUS, (0.0, BASE_TOP)), "base"),
        add("land", disc(LAND_RADIUS, (BASE_TOP - EPS, PLATTER_Z0)), "base"),
        add("spigot", disc(SPIGOT_R_OUT, (BASE_TOP - EPS, SPIGOT_TOP)), "wall"),
        add("post", box((-POST_WIDTH / 2, POST_WIDTH / 2), (-POST_R[1], -POST_R[0]), (BASE_TOP - EPS, POST_TOP)),
            "rib"),
        cut("cable_bore", disc(SPIGOT_R_IN, (-1.0, SPIGOT_TOP + 1.0))),
        cut("cable_groove", box((-w, w), (-BASE_RADIUS - 1.0, 0.0), (-1.0, BASE_GROOVE_WALL))),
        cut("cable_roof_p", Chamfer("y", (0.0, BASE_GROOVE_WALL), (w, w), (-BASE_RADIUS - 1.0, 0.0),
                                    ("plus_x", "plus_z"))),
        cut("cable_roof_n", Chamfer("y", (0.0, BASE_GROOVE_WALL), (w, w), (-BASE_RADIUS - 1.0, 0.0),
                                    ("minus_x", "plus_z"))),
    )


# ---- 回転板 ----
# 上面の受け皿に本体の底面が載る。前後の壁の内側は 45° の斜面で、底面は前後の斜面に載って中心に寄り、
# 受け皿の中で回ろうとすると斜面を登る。左右の壁は垂直で、底面の幅の範囲で左右の遊びを限る。
# ケーブルはジャックから後ろへ出したプラグの先で上面の溝に下り、x = 0 の溝で中心の穴へ入る。
def platter_features():
    z_wall = (DECK_Z - EPS, SEAT_TOP_Z)
    z_seat = (DECK_Z, SEAT_TOP_Z + 1.0)
    g = DECK_GROOVE_WIDTH / 2
    features = [
        add("slab", disc(PLATTER_RADIUS, (PLATTER_Z0, DECK_Z)), "base"),
        add("tab", box((-TAB_WIDTH / 2, TAB_WIDTH / 2), TAB_R, (PLATTER_Z0, PLATTER_Z0 + TAB_HEIGHT)), "rib"),
        add("wall_front", box((-SEAT_OUT_X, SEAT_OUT_X), (SEAT_IN_Y, SEAT_OUT_Y), z_wall), "wall"),
        add("wall_rear", box((-SEAT_OUT_X, SEAT_OUT_X), (-SEAT_OUT_Y, -SEAT_IN_Y), z_wall), "wall"),
        add("wall_right", box((SEAT_END_X, SEAT_OUT_X), (-SEAT_IN_Y, SEAT_IN_Y), z_wall), "wall"),
        add("wall_left", box((-SEAT_OUT_X, -SEAT_END_X), (-SEAT_IN_Y, SEAT_IN_Y), z_wall), "wall"),
        inner_chamfer("slope_front", "x", (SEAT_IN_Y, DECK_Z), SEAT_HEIGHT, (-SEAT_END_X, SEAT_END_X),
                      ("minus_y", "plus_z"), "wall"),
        inner_chamfer("slope_rear", "x", (-SEAT_IN_Y, DECK_Z), SEAT_HEIGHT, (-SEAT_END_X, SEAT_END_X),
                      ("plus_y", "plus_z"), "wall"),
        cut("bore", disc(BORE_RADIUS, (PLATTER_Z0 - 1.0, SEAT_TOP_Z + 1.0))),
        cut("groove_centre", box((-g, g), (GROOVE_BACK_Y - g, 0.0), (GROOVE_FLOOR, SEAT_TOP_Z + 1.0))),
        cut("groove_back", box((-g, GROOVE_END_X), (GROOVE_BACK_Y - g, GROOVE_BACK_Y + g),
                               (GROOVE_FLOOR, DECK_Z + 1.0))),
        bevel_edge("groove_relief", "z", (g, GROOVE_BACK_Y + g), GROOVE_RELIEF, (GROOVE_FLOOR, DECK_Z + 1.0),
                   ("plus_x", "plus_y")),
        cut("plug_opening", box(OPENING_X, (-SEAT_OUT_Y - 1.0, -SEAT_FLOOR_DEPTH / 2 + 0.5), z_seat)),
    ]
    for sx in (1, -1):
        for sy in (1, -1):
            name = f"corner_{'p' if sx > 0 else 'n'}{'p' if sy > 0 else 'n'}"
            features.append(round_edge(
                name, "z", (sx * SEAT_OUT_X, sy * SEAT_OUT_Y), SEAT_CORNER, z_seat,
                ("minus_x" if sx > 0 else "plus_x", "minus_y" if sy > 0 else "plus_y"), "wall"))
    return tuple(features)


def plan():
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up="plus_z"))


def printed_parts():
    return (
        Part("base", base_features(), manufacturing=(plan(),), adopted="fdm"),
        Part("platter", platter_features(), manufacturing=(plan(),), adopted="fdm"),
    )


# ---- 相手部品 ----
def hub_shapes(width, depth, shift_x=0.0):
    """回転板に付いて回るもの: 底面 (外接する直方体)、本体の外形、プラグの通り道、上面の溝のケーブル。"""
    z = DECK_Z + rest_height(depth)
    c = CABLE_DIAMETER / 2
    p = PLUG_DIAMETER / 2
    jack = JACK_X + shift_x
    return {
        "hub_foot": box((shift_x - width / 2, shift_x + width / 2), (-depth / 2, depth / 2), (z, z + SCREEN_LIFT)),
        "hub_body": box((shift_x - HUB_WIDTH / 2, shift_x + HUB_WIDTH / 2), (-HUB_DEPTH / 2, HUB_DEPTH / 2),
                        (z + SCREEN_LIFT, z + HUB_HEIGHT)),
        "plug": box((jack - p, jack + p), (-depth / 2 - PLUG_LENGTH, -depth / 2), (z, z + PLUG_HEIGHT)),
        "deck_cable": box((-c, c), (GROOVE_BACK_Y - c, -c), (GROOVE_FLOOR, GROOVE_FLOOR + CABLE_DIAMETER)),
        "deck_cable_back": box((-c, GROOVE_END_X - 2.0), (GROOVE_BACK_Y - c, GROOVE_BACK_Y + c),
                               (GROOVE_FLOOR, GROOVE_FLOOR + CABLE_DIAMETER)),
    }


def fixed_shapes():
    """台座側に固定のもの: 軸の中を下りるケーブルと、台座の下面の溝のケーブル。"""
    c = CABLE_DIAMETER / 2
    return {
        "shaft_cable": box((-c, c), (-c, c), (0.0, GROOVE_FLOOR - 0.1)),
        "base_cable": box((-c, c), (-BASE_RADIUS, c), (0.0, CABLE_DIAMETER)),
    }


def keepouts(width, depth, shift_x=0.0):
    items = [Keepout(k, s, TOUCH, attached_to="platter") for k, s in hub_shapes(width, depth, shift_x).items()]
    items += [Keepout(k, s, TOUCH) for k, s in fixed_shapes().items()]
    return tuple(items)


def sweeps():
    """組み立てで通す経路。プラグは台座と回転板の中心の穴を下から上へ抜け、本体とプラグは上へ抜ける。"""
    return (
        Sweep("plug_through_centre", "plus_z",
              shape=Cylinder("z", (0.0, 0.0), PLUG_DIAMETER / 2, (-5.0, 0.0)), distance_mm="exit"),
        Sweep("hub_lift", "plus_z", keepout="hub_body"),
        Sweep("foot_lift", "plus_z", keepout="hub_foot"),
        Sweep("plug_lift", "plus_z", keepout="plug"),
    )


def turn_joint():
    return Joint(
        "turn", part="platter", base="base",
        kind=RevoluteJoint("z", (0.0, 0.0), TRAVEL_RANGE, contact_radius_mm=LAND_RADIUS + 1.0),
        clearance_mm=RUN_CLEARANCE,
    )


def foot_model(width, depth, shift_x=0.0, voxel_mm=0.2):
    """底面 1 通りの検査用モデル。"""
    default = Policy().required
    return Model(
        parts=printed_parts(),
        keepouts=keepouts(width, depth, shift_x),
        sweeps=sweeps(),
        joints=(turn_joint(),),
        assembly=Assembly(steps=(Step("lift_platter", ("platter",), (Move("plus_z"),)),)),
        policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, min_neck_mm=1.2,
                      required=(*default, "mechanism_motion")),
    )


def variants():
    """検査する底面: (名前, 幅, 奥行き, 左右のずれ)。四隅は左右の壁に寄せた 2 通りも見る。"""
    items = []
    for width, depth in foot_cases():
        items.append((f"foot_{width:.0f}x{depth:.0f}", width, depth, 0.0))
    for width, depth in foot_cases()[1:]:
        play = side_play(width)
        if play > 0:
            for sign, label in ((1, "right"), (-1, "left")):
                items.append((f"foot_{width:.0f}x{depth:.0f}_{label}", width, depth, sign * play))
    return items
