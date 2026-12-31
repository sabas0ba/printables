"""Google Nest Hub (第 2 世代) 用ターンテーブルの typedsolid モデル。

組は 2 通りで、回転板だけが違う。
- 組 A: 新しい台座 base と回転板 platter。
- 組 B: PR 21 で印刷済みの台座 old-base と、それに載せる回転板 platter-old-base。

部品は組立の位置 (回転範囲の中央) で定義する。相手部品 (本体の底面と外形、プラグ、ケーブル) は keepout で置き、
回転板に付いて回るものは attached_to で回転板に付ける。回転は z 軸まわりの回転関節として、中央位置から左右に
MIN_TRAVEL_DEG の全域で干渉と隙間を検査する。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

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


def cable_groove(radius, wall, width):
    """台座の下面の -y 向きのケーブル溝。天井は 45° の山形。"""
    w = width / 2
    return (
        cut("cable_groove", box((-w, w), (-radius - 1.0, 0.0), (-1.0, wall))),
        cut("cable_roof_p", Chamfer("y", (0.0, wall), (w, w), (-radius - 1.0, 0.0), ("plus_x", "plus_z"))),
        cut("cable_roof_n", Chamfer("y", (0.0, wall), (w, w), (-radius - 1.0, 0.0), ("minus_x", "plus_z"))),
    )


# ---- 組 A の台座 ----
# 中心の円板 (すべり面) が回転板を支え、中空の軸が回転板の穴で中心を決める。回転板の下面と台座の
# 上面は LAND_HEIGHT 離れ、本体を押して回転板が傾いたときだけ外周で当たる。後側の外周の外に立つ柱に
# 回転板のタブが当たって回転が止まる。ケーブルは軸の中を下り、下面の溝から後ろへ出る。
def base_features():
    return (
        add("plate", disc(BASE_RADIUS, (0.0, BASE_TOP)), "base"),
        add("land", disc(LAND_RADIUS, (BASE_TOP - EPS, PLATTER_Z0)), "base"),
        add("spigot", disc(SPIGOT_R_OUT, (BASE_TOP - EPS, SPIGOT_TOP)), "wall"),
        add("post", box((-POST_WIDTH / 2, POST_WIDTH / 2), (-POST_R[1], -POST_R[0]), (BASE_TOP - EPS, POST_TOP)),
            "rib"),
        cut("cable_bore", disc(SPIGOT_R_IN, (-1.0, SPIGOT_TOP + 1.0))),
        *cable_groove(BASE_RADIUS, BASE_GROOVE_WALL, BASE_GROOVE_WIDTH),
    )


# ---- 組 B の台座 (印刷済み) ----
# 検査用に、実形状を含む形で置く: 外周の環 (OLD_RIM_R) は省き、すべり面の環は中まで埋めた円板、ストッパの
# 突起は山形の屋根を含む直方体にする。回転板との厳密な距離と重なりは build.py が実形状 (old_base.py) で見る。
def old_base_features():
    w = OLD_BLOCK_WIDTH / 2
    return (
        add("plate", disc(OLD_BASE_RADIUS, (0.0, OLD_BASE_TOP)), "base"),
        add("land", disc(OLD_LAND_R[1], (OLD_BASE_TOP - EPS, OLD_LAND_TOP)), "base"),
        add("spigot", disc(OLD_SPIGOT_R[1], (OLD_BASE_TOP - EPS, OLD_SPIGOT_TOP)), "wall"),
        add("block", box((-w, w), OLD_BLOCK_R, (OLD_BLOCK_Z[0], OLD_BLOCK_Z[2])), "rib"),
        cut("cable_bore", disc(OLD_SPIGOT_R[0], (-1.0, OLD_SPIGOT_TOP + 1.0))),
        *cable_groove(OLD_BASE_RADIUS, BASE_GROOVE_WALL, BASE_GROOVE_WIDTH),
    )


# ---- 受け皿 (両方の回転板に共通) ----
# 上面の受け皿に本体の底面が載る。前後の壁の内側は斜面で、底面は前後の斜面に載って中心に寄り、
# 受け皿の中で回ろうとすると斜面を登る。左右の壁は垂直で、底面の幅の範囲で左右の遊びを限る。
# ケーブルはジャックから後ろへ出したプラグの先で、受け皿の後ろの床 (上面の溝の底と同じ高さ) に下りて回り込み、
# x = 0 の溝で中心の穴へ入る。穴の中では半径 CABLE_BEND_RADIUS で下へ曲がり、軸の中を下りる。
def seat_features(seat, platter_z0, bore_radius, corner_z0):
    z_wall = (seat.deck_z - EPS, seat.top_z)
    z_seat = (seat.deck_z, seat.top_z + 1.0)
    g = DECK_GROOVE_WIDTH / 2
    slope = (seat.run, seat.height)
    features = [
        add("wall_front", box((-SEAT_OUT_X, SEAT_OUT_X), (seat.in_y, seat.out_y), z_wall), "wall"),
        add("wall_rear", box((-SEAT_OUT_X, SEAT_OUT_X), (-seat.out_y, -seat.in_y), z_wall), "wall"),
        add("wall_right", box((SEAT_END_X, SEAT_OUT_X), (-seat.in_y, seat.in_y), z_wall), "wall"),
        add("wall_left", box((-SEAT_OUT_X, -SEAT_END_X), (-seat.in_y, seat.in_y), z_wall), "wall"),
        inner_chamfer("slope_front", "x", (seat.in_y, seat.deck_z), slope, (-SEAT_END_X, SEAT_END_X),
                      ("minus_y", "plus_z"), "wall"),
        inner_chamfer("slope_rear", "x", (-seat.in_y, seat.deck_z), slope, (-SEAT_END_X, SEAT_END_X),
                      ("plus_y", "plus_z"), "wall"),
        cut("bore", disc(bore_radius, (platter_z0 - 1.0, seat.top_z + 1.0))),
        cut("groove_centre", box((-g, g), (-seat.out_y - 1.0, 0.0), (seat.groove_floor, seat.top_z + 1.0))),
        # プラグの開口は、後ろの斜面を keep_height まで残してその上だけを開ける
        cut("plug_opening", box(OPENING_X, (-seat.out_y - 1.0, -SEAT_FLOOR_DEPTH / 2 + 0.5),
                                (seat.deck_z + seat.keep_height, z_seat[1]))),
    ]
    for sx in (1, -1):
        for sy in (1, -1):
            name = f"corner_{'p' if sx > 0 else 'n'}{'p' if sy > 0 else 'n'}"
            features.append(round_edge(
                name, "z", (sx * SEAT_OUT_X, sy * seat.out_y), SEAT_CORNER, (corner_z0, seat.top_z + 1.0),
                ("minus_x" if sx > 0 else "plus_x", "minus_y" if sy > 0 else "plus_y"), "wall"))
    return features


# ---- 組 A の回転板 ----
# 下段の円板の上に、受け皿の台と後ろのケーブルの床 (円板の後ろ半分、上面は上面の溝の底の高さ) が載る。
# 前側の外周のタブが台座の柱に当たって回転を止める。
def platter_features():
    seat = SEAT_A
    r = PLATTER_RADIUS + 1.0
    features = [
        add("slab", disc(PLATTER_RADIUS, (PLATTER_Z0, SLAB_TOP)), "base"),
        add("tab", box((-TAB_WIDTH / 2, TAB_WIDTH / 2), TAB_R, (PLATTER_Z0, PLATTER_Z0 + TAB_HEIGHT)), "rib"),
        add("tray", disc(PLATTER_RADIUS, (SLAB_TOP - EPS, seat.groove_floor)), "base"),
        # 床は円板の後ろ半分に残す。切る範囲は受け皿の台の外だけにする (台の下の床は台と重なる)
        cut("tray_front", box((-r, r), (seat.out_y, r), (SLAB_TOP, seat.groove_floor + 1.0))),
        cut("tray_right", box((SEAT_OUT_X, r), (-seat.out_y + EPS, seat.out_y + 1.0), (SLAB_TOP, seat.groove_floor + 1.0))),
        cut("tray_left", box((-r, -SEAT_OUT_X), (-seat.out_y + EPS, seat.out_y + 1.0), (SLAB_TOP, seat.groove_floor + 1.0))),
        add("body", box((-SEAT_OUT_X, SEAT_OUT_X), (-seat.out_y, seat.out_y), (SLAB_TOP - EPS, seat.deck_z)), "base"),
        *seat_features(seat, PLATTER_Z0, BORE_RADIUS, seat.deck_z),
    ]
    return tuple(features)


# ---- 組 B の回転板 ----
# 台座の突起は回転板に対して全周を通るので、半径 OLD_BLOCK_R の範囲は突起の頂より上に空ける。
# 下段の円板 (半径 B_DISC_RADIUS) だけがすべり面の環に載る。その上の受け皿の台と後ろのケーブルの床は、
# 下側の辺を 45° で面取りして、下段の上面では円板の内に収める。後側 (-y) の歯が突起に当たって回転を止める。
def platter_b_features():
    seat = SEAT_B
    low = (B_DISC_TOP, seat.deck_z)
    w = B_TOOTH_WIDTH / 2
    across_x = (-SEAT_OUT_X - 1.0, SEAT_OUT_X + 1.0)
    across_y = (-seat.out_y - 1.0, seat.out_y + 1.0)
    tray_y = (B_TRAY_Y - 1.0, -seat.out_y)
    features = [
        add("disc", disc(B_DISC_RADIUS, (B_PLATTER_Z0, B_DISC_TOP)), "base"),
        add("tooth", box((-w, w), (-B_TOOTH_R[1], -B_TOOTH_R[0]), (B_PLATTER_Z0, B_DISC_TOP)), "rib"),
        add("body", box((-SEAT_OUT_X, SEAT_OUT_X), (-seat.out_y, seat.out_y), low), "base"),
        add("tray", box(B_TRAY_X, (B_TRAY_Y, -seat.out_y + EPS), (B_DISC_TOP, B_TRAY_TOP)), "base"),
        bevel_edge("body_bevel_px", "y", (SEAT_OUT_X, B_DISC_TOP), B_BEVEL, across_y, ("minus_x", "plus_z")),
        bevel_edge("body_bevel_nx", "y", (-SEAT_OUT_X, B_DISC_TOP), B_BEVEL, across_y, ("plus_x", "plus_z")),
        bevel_edge("body_bevel_py", "x", (seat.out_y, B_DISC_TOP), B_BEVEL, across_x, ("minus_y", "plus_z")),
        bevel_edge("body_bevel_ny", "x", (-seat.out_y, B_DISC_TOP), B_BEVEL, across_x, ("plus_y", "plus_z")),
        bevel_edge("tray_bevel_px", "y", (B_TRAY_X[1], B_DISC_TOP), B_TRAY_BEVEL, tray_y, ("minus_x", "plus_z")),
        bevel_edge("tray_bevel_nx", "y", (B_TRAY_X[0], B_DISC_TOP), B_TRAY_BEVEL, tray_y, ("plus_x", "plus_z")),
        bevel_edge("tray_bevel_ny", "x", (B_TRAY_Y, B_DISC_TOP), B_TRAY_BEVEL, (B_TRAY_X[0] - 1.0, B_TRAY_X[1] + 1.0),
                   ("plus_y", "plus_z")),
        cut("mark", box((-B_MARK[0] / 2, B_MARK[0] / 2), (seat.in_y + MIN_FEATURE, seat.out_y + 1.0),
                        (seat.top_z - B_MARK[1], seat.top_z + 1.0))),
        *seat_features(seat, B_PLATTER_Z0, B_BORE_RADIUS, B_DISC_TOP),
    ]
    return tuple(features)


def plan():
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up="plus_z"))


# ---- 組 ----
@dataclass(frozen=True)
class Kit:
    """台座と回転板の組。files は出力する STL の名前 (台座, 回転板)。"""
    name: str
    files: tuple[str, str]
    seat: Seat
    base_features: Callable
    platter_features: Callable
    base_radius: float
    base_top: float            # 台座の上面 (すべり面の外)
    contact_radius: float      # 回転関節の軸受 (すべり面と中心の軸) の範囲
    land: tuple[float, float]  # 回転板が載るすべり面の内径と外径の半分
    gap: float                 # すべり面の外の、回転板の下面と台座の上面の隙間
    edge_radius: float         # 傾いたとき台座の上面に当たる回転板の下面の外周


KITS = (
    Kit("new", ("base", "platter"), SEAT_A, base_features, platter_features, BASE_RADIUS, BASE_TOP, LAND_RADIUS + 1.0,
        (BORE_RADIUS, LAND_RADIUS), LAND_HEIGHT, PLATTER_RADIUS),
    Kit("printed", ("old-base", "platter-old-base"), SEAT_B, old_base_features, platter_b_features,
        OLD_BASE_RADIUS, OLD_BASE_TOP, OLD_LAND_R[1] + 1.0, (max(OLD_LAND_R[0], B_BORE_RADIUS), OLD_LAND_R[1]),
        OLD_LAND_TOP - OLD_BASE_TOP, B_DISC_RADIUS),
)


def printed_parts(kit):
    return (
        Part("base", kit.base_features(), manufacturing=(plan(),), adopted="fdm"),
        Part("platter", kit.platter_features(), manufacturing=(plan(),), adopted="fdm"),
    )


# ---- 相手部品 ----
def hub_shapes(seat, width, depth, shift_x=0.0):
    """回転板に付いて回るもの: 底面 (外接する直方体)、本体の外形、プラグの通り道、上面の溝のケーブル。"""
    z = seat.deck_z + seat.rest_height(depth)
    c = CABLE_DIAMETER / 2
    p = PLUG_DIAMETER / 2
    jack = (JACK_X_RANGE[0] + shift_x, JACK_X_RANGE[1] + shift_x)
    floor = seat.groove_floor
    return {
        "hub_foot": box((shift_x - width / 2, shift_x + width / 2), (-depth / 2, depth / 2), (z, z + SCREEN_LIFT)),
        "hub_body": box((shift_x - HUB_WIDTH / 2, shift_x + HUB_WIDTH / 2), (-HUB_DEPTH / 2, HUB_DEPTH / 2),
                        (z + SCREEN_LIFT, z + HUB_HEIGHT)),
        "plug": box((jack[0] - p, jack[1] + p), (-depth / 2 - PLUG_LENGTH, -depth / 2),
                    (z + seat.plug_floor(depth), z + PLUG_HEIGHT)),
        # 上面の溝のまっすぐな区間 (後ろの床との境から、中心の穴で下へ曲がり始める位置まで)
        "deck_cable": box((-c, c), (-seat.out_y - 2.0, -CABLE_BEND_RADIUS), (floor, floor + CABLE_DIAMETER)),
    }


def fixed_shapes(kit):
    """台座側に固定のもの: 台座の下面の溝のまっすぐな区間のケーブル。軸の中の曲げは build.py が管で検査する。"""
    c = CABLE_DIAMETER / 2
    return {
        "base_cable": box((-c, c), (-kit.base_radius - 1.0, -CABLE_BEND_RADIUS), (0.0, CABLE_DIAMETER)),
    }


def keepouts(kit, width, depth, shift_x=0.0):
    items = [Keepout(k, s, TOUCH, attached_to="platter") for k, s in hub_shapes(kit.seat, width, depth, shift_x).items()]
    items += [Keepout(k, s, TOUCH) for k, s in fixed_shapes(kit).items()]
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


def turn_joint(kit):
    return Joint(
        "turn", part="platter", base="base",
        kind=RevoluteJoint("z", (0.0, 0.0), TRAVEL_RANGE, contact_radius_mm=kit.contact_radius),
        clearance_mm=RUN_CLEARANCE,
    )


def foot_model(kit, width, depth, shift_x=0.0, voxel_mm=0.2):
    """組 kit の、底面 1 通りの検査用モデル。"""
    default = Policy().required
    return Model(
        parts=printed_parts(kit),
        keepouts=keepouts(kit, width, depth, shift_x),
        sweeps=sweeps(),
        joints=(turn_joint(kit),),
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
