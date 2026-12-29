"""Google Nest Hub (第 2 世代) 用ターンテーブルの寸法。単位は mm。

座標は机の上、回転軸の真下を原点とする。z を上、回転範囲の中央で本体の画面が向く側を +y、
本体の背面から見た右を +x とする。電源ケーブルは -y 側から出る。
"""

# ---- 相手部品: Google Nest Hub (第 2 世代) ----
# 外形 (幅、奥行き、高さ) と質量は Google の公式仕様。
HUB_WIDTH = 177.4
HUB_DEPTH = 69.5
HUB_HEIGHT = 120.4
HUB_MASS_G = 558.0
# 底面は直線の辺と半円の端からなる長円。公式の寸法はなく、寸法既知の試作の受け皿に載せた写真から
# 見積もった範囲 (下限, 公称, 上限)。
FOOT_WIDTH = (115.0, 121.0, 127.0)
FOOT_DEPTH = (64.0, 67.0, 70.0)
SCREEN_LIFT = 10.0       # 画面の下端が底面より上にある高さの下限 (推定)
JACK_X = 30.0            # 電源ジャックの中心、背面から見て底面の中心から右 (写真からの推定)
PLUG_DIAMETER = 14.0     # プラグと根元の太さの上限 (仮定)
PLUG_LENGTH = 25.0       # 底面の後端から後ろへ出る長さ (仮定)
PLUG_HEIGHT = 30.0       # プラグの通り道として底面の高さから上に取る高さ
CABLE_DIAMETER = 4.0     # ケーブルの太さの上限 (仮定)

# ---- 造形 ----
BED = (330.0, 320.0, 325.0)   # Bambu Lab A2L の造形範囲

# ---- 台座 (机に置く、組立の姿勢のまま印刷) ----
BASE_RADIUS = 92.0
BASE_TOP = 9.0           # 台座の上面
LAND_RADIUS = 20.0       # 回転板を支えるすべり面 (中心の円板) の外径の半分
LAND_HEIGHT = 1.0        # すべり面の、台座の上面からの高さ。回転板の下面と台座の上面の隙間になる
SPIGOT_R_OUT = 15.0      # 中心の中空の軸。ケーブルが中を通る
SPIGOT_R_IN = 11.0
SPIGOT_TOP = 16.5
BASE_GROOVE_WIDTH = 7.0  # 台座の下面のケーブル溝 (天井は 45° の山形)
BASE_GROOVE_WALL = 3.0   # 溝の側壁の高さ
POST_WIDTH = 5.0         # 後側 (-y) の外周の外に立つストッパの柱
POST_R = (83.0, 91.0)    # 柱の半径方向の範囲
POST_TOP = 18.0

# ---- 回転板 (下面を下にして印刷) ----
PLATTER_RADIUS = 80.0
PLATTER_THICKNESS = 12.0
BORE_CLEARANCE = 0.5     # 中心の軸と回転板の穴の半径方向の隙間
TAB_WIDTH = 5.0          # 前側 (+y) の外周のタブ。柱に当たって回転を止め、正面の印を兼ねる
TAB_R = (76.0, 88.0)
TAB_HEIGHT = 6.0
# 受け皿: 前後の壁の内側は 45° の斜面、左右の壁は垂直。
SEAT_FLOOR_DEPTH = 61.0  # 斜面の下端の間隔 (前後)
SEAT_HEIGHT = 8.0        # 壁の高さ = 斜面の高さ
SEAT_WALL = 3.0          # 壁の上端の厚さ
SEAT_END_X = 64.5        # 左右の壁の内面
SEAT_CORNER = 4.0        # 壁の外側の角の丸み
DECK_GROOVE_WIDTH = 6.0  # 回転板の上面のケーブル溝
DECK_GROOVE_DEPTH = 5.0
GROOVE_BACK_Y = -62.0    # 溝が中心から後ろへ下がる位置 (溝の中心)
GROOVE_END_X = 40.0      # 横向きの溝の端
GROOVE_RELIEF = 8.0      # L 字の内角の面取り
OPENING_X = (15.0, 45.0) # 後側の壁の、プラグを通す開口

# ---- 回転と検査 ----
MIN_TRAVEL_DEG = 176.0   # 中央位置から左右に要する回転角
TRAVEL_RANGE = (-MIN_TRAVEL_DEG, MIN_TRAVEL_DEG)
RUN_CLEARANCE = 0.5      # 回転中に軸受の外で要求する隙間
FRICTION = 0.3           # すべり面の PLA どうしの摩擦係数 (仮定)
PLA_DENSITY = 1.24       # g/cm3
MIN_FEATURE = 1.2

# ---- 導出値 ----
PLATTER_Z0 = BASE_TOP + LAND_HEIGHT           # 回転板の下面
DECK_Z = PLATTER_Z0 + PLATTER_THICKNESS       # 回転板の上面 (受け皿の底)
SEAT_TOP_Z = DECK_Z + SEAT_HEIGHT
SEAT_IN_Y = SEAT_FLOOR_DEPTH / 2 + SEAT_HEIGHT  # 壁の内面 (斜面の上端)
SEAT_OUT_Y = SEAT_IN_Y + SEAT_WALL
SEAT_OUT_X = SEAT_END_X + SEAT_WALL
BORE_RADIUS = SPIGOT_R_OUT + BORE_CLEARANCE
GROOVE_FLOOR = DECK_Z - DECK_GROOVE_DEPTH
BASE_GROOVE_PEAK = BASE_GROOVE_WALL + BASE_GROOVE_WIDTH / 2


def foot_cases():
    """見積もった底面の範囲の公称と四隅。(幅, 奥行き)。"""
    corners = [(w, d) for w in (FOOT_WIDTH[0], FOOT_WIDTH[2]) for d in (FOOT_DEPTH[0], FOOT_DEPTH[2])]
    return [(FOOT_WIDTH[1], FOOT_DEPTH[1])] + corners


def rest_height(depth):
    """前後の 45° 斜面に載る底面の、受け皿の底からの高さ。"""
    return (depth - SEAT_FLOOR_DEPTH) / 2


def side_play(width):
    """左右の壁までの片側の遊び。"""
    return SEAT_END_X - width / 2
