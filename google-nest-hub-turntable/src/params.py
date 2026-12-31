"""Google Nest Hub (第 2 世代) 用ターンテーブルの寸法。単位は mm。

座標は机の上、回転軸の真下を原点とする。z を上、回転範囲の中央で本体の画面が向く側を +y、
本体の背面から見た右を +x とする。電源ケーブルは -y 側から出る。
"""
import math
from dataclasses import dataclass

# ---- 相手部品: Google Nest Hub (第 2 世代) ----
# 外形 (幅、奥行き、高さ) と質量は Google の公式仕様。
HUB_WIDTH = 177.4
HUB_DEPTH = 69.5
HUB_HEIGHT = 120.4
HUB_MASS_G = 558.0
# 底面は直線の辺と半円の端からなる長円。公式の寸法はなく、寸法既知の試作の受け皿に載せた写真から
# 見積もった範囲 (下限, 公称, 上限)。
FOOT_WIDTH = (115.0, 121.0, 127.0)
FOOT_DEPTH = (64.0, 67.0, HUB_DEPTH)  # 上限は公式の奥行き
SCREEN_LIFT = 10.0       # 画面の下端が底面より上にある高さの下限 (推定)
JACK_X = 30.0            # 電源ジャックの中心、背面から見て底面の中心から右 (写真からの推定)
JACK_X_RANGE = (20.0, 40.0)  # ジャックの位置の見積もりの幅。プラグの通り道はこの全域で検査する
PLUG_DIAMETER = 14.0     # プラグと根元の太さの上限 (仮定)
PLUG_LENGTH = 25.0       # 底面の後端から後ろへ出る長さ (仮定)
PLUG_HEIGHT = 30.0       # プラグの通り道として底面の高さから上に取る高さ
# 開口の部分でも後ろの斜面を残す高さ: 最も厚い底面が斜面に当たる高さからの余り。本体が横にずれても、
# 回すと後ろの斜面を登るようにする (scripts/hold.py の検査で決めた値)。
SLOPE_KEEP = 2.0
PLUG_CLEARANCE = 1.0     # 残した斜面の上面からプラグの下面まで
# 写真からの推定: 寸法既知の試作の受け皿 (底の奥行き 54、45°、壁の高さ 8) に載せた背面の写真で、
# プラグの下面は壁の上面よりおよそ 6 mm 上。底面から測ったプラグの下面の高さはこれと底面の奥行きから求める。
PROTO_FLOOR_DEPTH = 54.0
PROTO_WALL = 8.0
PLUG_GAP_PHOTO = 6.0


def plug_bottom_photo(depth):
    """写真から推定した、底面の下面からプラグの下面までの高さ。"""
    return PROTO_WALL + PLUG_GAP_PHOTO - (depth - PROTO_FLOOR_DEPTH) / 2
CABLE_DIAMETER = 4.0     # ケーブルの太さの上限 (仮定)
# HD 516 S2 (DIN VDE 0298-300) の可とうケーブルの最小曲げ半径。外径 8 mm 以下で、動く用途は 4D。
CABLE_BEND_RADIUS = 4.0 * CABLE_DIAMETER
CABLE_LOW_Z = CABLE_DIAMETER / 2   # 台座の下面の溝で机に載るケーブルの中心
SHAFT_BEND_Z = CABLE_LOW_Z + CABLE_BEND_RADIUS   # 軸の中の下の曲げの上端 (ここより上は軸の上を垂直に通る)
TRAY_MARGIN = 1.0        # ケーブルの回り込みの床の縁まで、ケーブルの外面から取る余り

# ---- 造形 ----
BED = (330.0, 320.0, 325.0)   # Bambu Lab A2L の造形範囲

# ---- 台座 (机に置く、組立の姿勢のまま印刷) ----
BASE_RADIUS = 100.0
BASE_TOP = 9.0           # 台座の上面
LAND_RADIUS = 20.0       # 回転板を支えるすべり面 (中心の円板) の外径の半分
LAND_HEIGHT = 1.0        # すべり面の、台座の上面からの高さ。回転板の下面と台座の上面の隙間になる
SPIGOT_R_OUT = 15.0      # 中心の中空の軸。ケーブルが中を通る
SPIGOT_R_IN = 11.0
SPIGOT_TOP = 16.5
BASE_GROOVE_WIDTH = 7.0  # 台座の下面のケーブル溝 (天井は 45° の山形)
BASE_GROOVE_WALL = 3.0   # 溝の側壁の高さ
POST_WIDTH = 5.0         # 後側 (-y) の外周の外に立つストッパの柱
POST_R = (91.0, 99.0)    # 柱の半径方向の範囲
POST_TOP = 18.0

# ---- 回転板 (下面を下にして印刷) ----
PLATTER_RADIUS = 88.0
PLATTER_THICKNESS = 12.0  # 下段の円板の厚さ。その上に受け皿の台と、後ろのケーブルの床が載る
BORE_CLEARANCE = 0.8     # 中心の軸と回転板の穴の半径方向の隙間 (印刷誤差を含めて詰まらない量)
TAB_WIDTH = 5.0          # 前側 (+y) の外周のタブ。柱に当たって回転を止め、正面の印を兼ねる
TAB_R = (84.0, 96.0)
TAB_HEIGHT = 6.0
# 受け皿: 前後の壁の内側は 50° の斜面、左右の壁は垂直。
SEAT_FLOOR_DEPTH = 61.0  # 斜面の下端の間隔 (前後)
SEAT_HEIGHT = 8.0        # 壁の高さ = 斜面の高さ
SLOPE_RUN = SEAT_HEIGHT / math.tan(math.radians(50.0))  # 前後の斜面の水平の幅 (50°)
SEAT_WALL = 3.0          # 壁の上端の厚さ
SEAT_END_X = 65.5        # 左右の壁の内面
SEAT_CORNER = 4.0        # 壁の外側の角の丸み
DECK_GROOVE_WIDTH = 6.0  # 回転板の上面のケーブル溝
DECK_GROOVE_DEPTH = 5.0

# ---- 印刷済みの台座 (PR 21 の台座、組 B) ----
# PR 21 の generate.py の寸法。STL は PR 21 で出力して印刷したものをそのまま output/old-base.stl に収める。
OLD_BASE_STL_SHA256 = "9f25c86cca9c04734a3b9dbe0aab7df2b105c61264875dd3cd2e0f0a473fa09b"
OLD_BASE_RADIUS = 80.0
OLD_BASE_TOP = 10.0
OLD_BASE_CHAMFER = 0.8        # 外周の上の角の面取り
OLD_LAND_R = (26.0, 30.0)     # 回転板を支える平らな環 (すべり面)
OLD_LAND_TOP = 11.5
OLD_SPIGOT_R = (11.0, 15.0)   # 中空の軸
OLD_SPIGOT_TOP = 17.5
OLD_SPIGOT_CHAMFER = 0.5
OLD_RIM_R = (72.0, 80.0)      # 外周の環
OLD_RIM_TOP = 11.1
OLD_BLOCK_WIDTH = 4.0         # 前側 (+y) のストッパの突起。接線方向の幅
OLD_BLOCK_R = (63.6, 68.4)    # 突起の半径方向の範囲
OLD_BLOCK_RIDGE_R = 66.0      # 突起の山の頂の半径
OLD_BLOCK_Z = (9.5, 13.0, 15.4)  # 突起の下端、山の肩、山の頂

# ---- 組 B の回転板 (印刷済みの台座に載せる、下面を下にして印刷) ----
# 突起は台座に対して回転板の全周を通るので、半径 OLD_BLOCK_R の範囲は突起の頂より上に空ける。
# 下段の円板だけがすべり面に載り、その上の受け皿の台は下側の辺を 45° で面取りして円板の上に収める。
B_PLATTER_Z0 = OLD_LAND_TOP   # 回転板の下面
B_DISC_RADIUS = 62.0          # 下段の円板 (突起の内側と 1.6 mm)
B_DISC_TOP = OLD_BLOCK_Z[2] + 1.0   # 下段の上面 = 突起の頂 + 隙間
B_BEVEL = 14.0                # 受け皿の台の下側の辺の 45° の面取り
B_FULL_Z = B_DISC_TOP + B_BEVEL     # 受け皿の台が全幅になる高さ
# 後ろのケーブルの床 (箱形) は下側の辺を 45° で面取りし、平らな下面を下段の円板の上に収める。
B_TRAY_X = (-28.0, 52.0)
B_TRAY_Y = -85.0
B_TRAY_BEVEL = 28.1
B_TRAY_TOP = B_DISC_TOP + B_TRAY_BEVEL + 2.0   # 床の上面 = 上面のケーブル溝の底
B_DECK_Z = B_TRAY_TOP + 5.0  # 受け皿の底
B_SEAT_HEIGHT = 10.5          # 前後の斜面の高さ
B_SLOPE_RUN = B_SEAT_HEIGHT / math.tan(math.radians(60.0))  # 前後の斜面の水平の幅 (60°)
B_TOOTH_WIDTH = 3.5           # 後側 (-y) の歯。台座の突起に当たって回転を止める
B_TOOTH_R = (B_DISC_RADIUS - 0.5, 68.6)
B_MARK = (3.0, 2.0)           # 前側の壁の上端の外側の切り欠き (幅, 深さ)。画面を向ける側の印

# ---- 回転と検査 ----
MIN_TRAVEL_DEG = 176.0   # 中央位置から左右に要する回転角
TRAVEL_RANGE = (-MIN_TRAVEL_DEG, MIN_TRAVEL_DEG)
RUN_CLEARANCE = 0.5      # 回転中に軸受の外で要求する隙間
FRICTION = 0.3           # すべり面の PLA どうしの摩擦係数 (仮定)
PLA_DENSITY = 1.24       # g/cm3
MIN_FEATURE = 1.2

# ---- 導出値 ----
PLATTER_Z0 = BASE_TOP + LAND_HEIGHT           # 回転板の下面
SLAB_TOP = PLATTER_Z0 + PLATTER_THICKNESS     # 下段の円板の上面
# 受け皿の底。上面の溝のケーブルの中心が、軸の中を半径 CABLE_BEND_RADIUS の曲げ 2 つで台座の下面の溝まで下りる高さ。
DECK_Z = SHAFT_BEND_Z + CABLE_BEND_RADIUS - CABLE_DIAMETER / 2 + DECK_GROOVE_DEPTH
SEAT_OUT_X = SEAT_END_X + SEAT_WALL
BORE_RADIUS = SPIGOT_R_OUT + BORE_CLEARANCE
# 後側の壁の、プラグを通す開口: ジャックの見積もりの幅、プラグの太さ、底面の左右の遊びの全域 + 片側 1 mm
_PLUG_REACH = PLUG_DIAMETER / 2 + (SEAT_END_X - FOOT_WIDTH[0] / 2) + 1.0
_OPENING_LO = JACK_X_RANGE[0] - _PLUG_REACH
# 上面の溝との間に薄い壁が残る位置まで来たら、溝の縁までつなげる
OPENING_X = (-DECK_GROOVE_WIDTH / 2 if _OPENING_LO < DECK_GROOVE_WIDTH / 2 + 2.0 else _OPENING_LO,
             JACK_X_RANGE[1] + _PLUG_REACH)
B_BORE_RADIUS = OLD_SPIGOT_R[1] + BORE_CLEARANCE
BASE_GROOVE_PEAK = BASE_GROOVE_WALL + BASE_GROOVE_WIDTH / 2


def foot_cases():
    """見積もった底面の範囲の公称と四隅。(幅, 奥行き)。"""
    corners = [(w, d) for w in (FOOT_WIDTH[0], FOOT_WIDTH[2]) for d in (FOOT_DEPTH[0], FOOT_DEPTH[2])]
    return [(FOOT_WIDTH[1], FOOT_DEPTH[1])] + corners


def side_play(width):
    """左右の壁までの片側の遊び。"""
    return SEAT_END_X - width / 2


@dataclass(frozen=True)
class Seat:
    """受け皿。前後の壁の内側は斜面 (高さ height、水平の幅 run)、左右の壁は垂直。"""
    deck_z: float
    height: float
    run: float

    @property
    def in_y(self):
        return SEAT_FLOOR_DEPTH / 2 + self.run   # 前後の壁の内面 (斜面の上端)

    @property
    def out_y(self):
        return self.in_y + SEAT_WALL

    @property
    def top_z(self):
        return self.deck_z + self.height

    @property
    def groove_floor(self):
        return self.deck_z - DECK_GROOVE_DEPTH

    @property
    def slope_deg(self):
        import math
        return math.degrees(math.atan2(self.height, self.run))

    def rest_height(self, depth):
        """前後の斜面に載る底面の、受け皿の底からの高さ。"""
        return (depth - SEAT_FLOOR_DEPTH) / 2 * self.height / self.run

    @property
    def keep_height(self):
        """プラグの開口で残す後ろの斜面の、受け皿の底からの高さ。"""
        return min(self.height, self.rest_height(FOOT_DEPTH[-1]) + SLOPE_KEEP)

    def plug_floor(self, depth):
        """プラグの下面が、底面の下面より少なくともこれだけ上にあればよい高さ。"""
        return self.keep_height - self.rest_height(depth) + PLUG_CLEARANCE


SEAT_A = Seat(DECK_Z, SEAT_HEIGHT, SLOPE_RUN)        # 組 A (新しい台座): 50° の斜面
SEAT_B = Seat(B_DECK_Z, B_SEAT_HEIGHT, B_SLOPE_RUN)  # 組 B (印刷済みの台座): 60° の斜面
