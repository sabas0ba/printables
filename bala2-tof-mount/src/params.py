"""M5Stack BALA2 Fire 用チルト付き Unit Mini ToF-90° マウントの寸法と配置。

座標系: 車軸中心の真下の床を原点とし、x は右、y は前、z は上。単位は mm。値は前側ユニットのもの。
後側の台座・金具・サーボは前側を y で反転した鏡像で、後側のセンサ腕とセンサは前側をチルト軸を通る
x 軸まわりに 180° 回した姿勢で付く。印刷部品は前後で同じ形を使う。

この module は形状ライブラリに依存しない。model.py (typedsolid の形状)、build.py (検査と出力)、
render.py (確認画像) が共通に読む。
"""

# ---- BALA2 Fire (公式製品写真からの推定値) ----
ARM_FACE_Y = 28.5          # 前後アーム外面の |y|
ARM_HOLE_X = 16.0          # Technic 穴の列 (±x)
ARM_HOLE_Z = (28.6, 36.6, 44.6)
WHEEL_R = 21.0             # 車輪半径 (推定値 20.5〜21 の上限)
WHEEL_X_IN = 25.5          # タイヤ内側面 (±x)
WHEEL_X_OUT = 44.5         # タイヤ外側面 (±x)
BODY_HALF = 27.0           # コアと台座の半幅
BASE_Z = 14.0              # 台座の底面
TOP_Z = 64.0               # コア上面
ARM_HALF_W = 31.0          # アーム (上隅の耳を含む) の半幅
ARM_Z = (24.0, 48.0)

# ---- Servo Kit 180° (A076-B): 公式寸法図と金具 A の公式 STL ----
CLAMP_LEN = 40.0           # 耳を含む長さ (穴の並ぶ方向)
CLAMP_DEPTH = 16.6         # 背面から前面まで
CLAMP_HOLE_P = 32.0        # 耳の LEGO 穴の間隔
CLAMP_HOLE_H = 11.67       # 金具底面から耳の穴まで
SERVO_TOP_H = 26.61        # 金具底面からホイール裏面まで
WHEEL_TOP_H = 35.86        # 金具底面からホイール外面まで
SHAFT_BACK = 8.48          # 金具背面からサーボ軸まで
SHAFT_END = 14.62          # 金具端 (長さ方向) からサーボ軸まで
SV_WHEEL_D = 24.0          # サーボホイール外径
SV_WHEEL_HOLE_R = 8.0      # ホイールの Ø5 穴 4 個の中心半径
SV_WHEEL_HOLE_D = 5.0      # ホイールの穴の径
SERVO_TRAVEL = 90.0        # deg, サーボの可動範囲 0〜180° の片側
# サーボケーブルの出口 (寸法図の縮尺読みに余裕を足した占有域)。軸側の金具端から長さ方向に出る。
SV_CABLE_H = 4.3           # 金具底面からケーブル中心まで
SV_CABLE_T = 4.0           # 金具の高さ方向の厚み
SV_CABLE_Y = (5.0, 11.5)   # 金具背面からの範囲
SV_CABLE_LEN = 10.0        # 金具端から先 (直線部と曲げの余裕)
# サーボ本体 (SG90): 外形は公式仕様 23.0 x 12.2 x 29.0。本体底面は金具底面と同じ高さとみなす。
# 金具背面から本体背面までと、本体中心が金具中心にあることは金具 A の公式 STL の内面から読んだ値。
SG90_LEN = 23.0            # 長さ (金具の長さ方向)
SG90_THK = 12.2            # 厚さ (金具の奥行き方向)
SG90_BACK = 2.1            # 金具背面から本体背面まで
SG90_TAB_MIN = 15.4        # 本体底面からこの高さまでに取付耳がないとみなす (金具 A の耳の上端 15.65 より下)

# ---- Unit Mini ToF-90° U196 (VL53L0X): 公式寸法図と公式 STL ----
# 寝かせた姿勢で、幅は x、奥行きは y (受光窓の端面が +y、Grove 端子の端面が -y)、厚さは z。
S_WID = 24.0               # 幅
S_LEN = 24.0               # 奥行き
S_THK = 8.0                # 厚さ
S_HOLE_DX = 8.0            # LEGO 穴 (厚さ方向に貫通、Ø4.85) の幅方向位置 (±)
S_HOLE_G = 12.0            # 受光窓の端面から LEGO 穴まで
S_HOLE_D = 4.85
WIN_SIZE = (8.0, 4.0)      # 受光窓の開口 (幅, 厚さ方向)
WIN_H = 4.8                # 底面から受光窓の中心まで
S_CORNER_R = 3.0           # 外形の角の丸み (表示用)
# Grove プラグの占有域 (幅 10 と高さ 5.2 は端子の切り欠きの公式寸法、端面から出る長さは推定値)
PLUG_W = 10.0
PLUG_H = 5.2               # 上面から下へ
PLUG_IN = 7.0              # 端面からケース内の端子までの切り欠きの奥行き
PLUG_OUT = 6.0             # 端面から後ろへ出る長さ (推定値)

# ---- 配置 (前側ユニット) ----
BR_T = 8.0                 # 台座の厚さ (両面からピンを 8 mm 差す)
CLAMP_BACK_Y = ARM_FACE_Y + BR_T
AXIS_Y = CLAMP_BACK_Y + SHAFT_BACK      # チルト軸
AXIS_Z = ARM_HOLE_Z[1]                  # チルト軸の高さ (アーム中段の穴と同じ)
CLAMP_X0 = 18.0            # 金具底面の x。軸は -x へ出る
WHEEL_IN_X = CLAMP_X0 - SERVO_TOP_H     # ホイール裏面
WHEEL_OUT_X = CLAMP_X0 - WHEEL_TOP_H    # ホイール外面 (センサ腕の当たり面)
CLAMP_HOLE_X = CLAMP_X0 - CLAMP_HOLE_H
SHAFT_OFF = CLAMP_LEN / 2 - SHAFT_END   # 金具中心から軸までの長さ方向のずれ
SERVO_POSITIONS = (1, -1)  # 金具の位置。軸のずれの向きは付属の金具 A と B で逆になる


def clamp_zc(pos):
    """金具中心の高さ。"""
    return AXIS_Z + pos * SHAFT_OFF


# センサは受光窓の中心がチルト軸の高さに来るように棚に載せ、幅の中央を x = 0 に置く。
# センサ・棚・壁はチルト軸から CLEAR_R より外に置き、首振りの全域で金具とサーボの外形
# (軸からの最遠点 26.8 mm) を避ける。
SENSOR_BACK = 40.0         # チルト軸からセンサ後端 (Grove 端子の端面) まで
SENSOR_Z0 = AXIS_Z - WIN_H  # センサ底面 (棚の上面)
SHELF_T = 3.0              # 棚の厚さ
BOSS_D = 8.0               # センサ固定ピンの穴の深さ (棚を含む)
SHELF_Y0 = 32.0            # チルト軸から棚の後縁まで
SHELF_X1 = S_WID / 2 + 2   # 棚の +x 端
S_HOLE_Y = AXIS_Y + SENSOR_BACK + S_LEN - S_HOLE_G  # センサの LEGO 穴の y
SENSOR_FRONT_Y = AXIS_Y + SENSOR_BACK + S_LEN

# ---- ケーブル押さえ ----
# Grove ケーブルはセンサの後端から出し、センサ腕の壁の後面 (チルト軸の高さ) に沿わせて +x へ回し、
# x = CABLE_X で後ろへ曲げてフィンの +x 面に沿わせる。
# 結束バンド (幅 2.5 mm 以下、厚さ 1.2 mm 以下) を、ケーブルを挟む 2 本の溝に通して締める。
CABLE_R = 1.6              # Grove ケーブル半径 (推定値)
CABLE_X = 36.0
FIN_T = 3.0                # フィンと壁の厚さ
FIN_X = (CABLE_X - CABLE_R - FIN_T, CABLE_X - CABLE_R)
FIN_H = 12.0               # フィンと壁の高さ (z、軸を中心に)
FIN_TIP = 4.0              # チルト軸からフィン先端まで (y)
TIE_SLOT = (3.2, 1.8)      # 溝の断面
TIE_DZ = 3.2               # 溝の中心の z (軸から ±)
FIN_TIE_Y = (0.0, ARM_FACE_Y + BR_T / 2 - AXIS_Y)  # フィンの溝の y (軸から。軸上と台座の厚さの中央)
WALL_Y0 = 32.0             # チルト軸から壁の後面まで (y。ケーブルは後面に沿う)
WALL_X0 = 8.0              # 壁の -x 端 (ケーブルはこれより -x でプラグから曲がる)
WALL_TIE_X = (22.0, 30.0)  # 壁の溝の x
# サーボケーブルの想定経路の太さ (半分)。出口の占有域の厚みと同じにする。
SV_ROUTE_HALF = SV_CABLE_T / 2
SV_ROUTE_X = 24.0          # 出口から +x へ出して後ろへ曲げる位置 (台座の +x 端の先)

# ---- 造形 ----
MIN_FEATURE = 0.59         # 最小の形状寸法。0.6 mm の爪 (1 本線) を、寸法の丸め誤差を含めて通す
PIN_D = 4.9                # Technic ピン穴 (印刷で縮む分を含む)
PIN_SHAFT_D = 4.8          # 印刷したピンの軸径 (pin.scad の写し)
CB_D = 6.4                 # ピンのつば用ざぐり
CB_H = 0.8
HUB_T = 8.0                # センサ腕のハブ厚 (ホイールへピンを 8 mm 差す)
HUB_R = 13.0
HUB_CENTER_D = 7.0         # ホイール中心のねじ頭の逃げ
WALL = 2.4
TEARDROP_CUT = 1.15        # 横穴の屋根の頂部を穴中心から半径のこの倍で平らに落とす
HUB_X1 = WHEEL_OUT_X
HUB_X0 = WHEEL_OUT_X - HUB_T
BEAM_Z = (-13.0, 0.0)      # ハブと棚をつなぐ梁の z (軸から)
BEAM_GUSSET = 4.0         # 梁と棚の内角を埋める三角の脚の長さ
BEAM_SLOPE_Y0 = 20.0       # 梁の下面を棚へ向けて上げ始める位置 (軸から前へ)
BOSS_X = (-S_HOLE_DX - PIN_D / 2 - WALL, S_HOLE_DX + PIN_D / 2 + WALL)
BOSS_Y = (S_HOLE_Y - PIN_D / 2 - WALL, S_HOLE_Y + PIN_D / 2 + WALL)
BR_X = (CLAMP_HOLE_X - PIN_D / 2 - WALL, ARM_HOLE_X + PIN_D / 2 + WALL)
BR_Z = (clamp_zc(-1) - CLAMP_HOLE_P / 2 - PIN_D / 2 - WALL,
        clamp_zc(1) + CLAMP_HOLE_P / 2 + PIN_D / 2 + WALL)
SV_CABLE_X = (CLAMP_X0 - SV_CABLE_H - SV_CABLE_T / 2, CLAMP_X0 - SV_CABLE_H + SV_CABLE_T / 2)

# 印刷金具: 背板・底・両端の壁でサーボを囲み、両端の壁の前縁の爪で前へ抜けないようにする。
# サーボは前から押し込み (ケーブルは壁の溝に入る)、軸と反対側の本体上面を結束バンドで底へ引きつけて留める。
# 長さ方向に対称なので、金具の位置 1 と -1 に同じ部品を使う。
HD_FIT = 0.15              # 本体との片側の隙間
HD_WALL = 2.0              # 両端の壁の厚さ
HD_FLOOR = 3.0             # 底の厚さ (本体底面より外へ出る。結束バンドの溝の下に 1.7 mm を残す)
HD_H = 12.0                # 本体底面から壁の上端まで
HD_LIP = 0.6               # 爪の張り出し
HD_LIP_H = 4.0             # 爪の長さ (壁の上端から)
HD_TIE_DZ = 7.5            # 結束バンドの溝の、本体中心から長さ方向の位置 (±、使うのは軸と反対側)
HD_TIE = (3.2, 1.3)        # 溝の幅と深さ
HD_EAR_Y = 8.0             # 耳の奥行き (ピンを差す深さ)
HD_EAR_LOW = 4.5           # 耳の下部 (ケーブルの下) の奥行き
HD_EAR_TOP = CLAMP_HOLE_H + PIN_D / 2 + 1.2  # 本体底面から耳の上端まで
HD_POCKET = (SG90_LEN + 2 * HD_FIT, SG90_THK + 2 * HD_FIT)
HD_HALF = HD_POCKET[0] / 2 + HD_WALL   # 壁の外面まで

assert HD_EAR_TOP <= SG90_TAB_MIN, "holder ear reaches the servo mounting tabs"
assert HD_EAR_LOW <= SV_CABLE_Y[0], "holder ear lower part reaches the servo cable"
assert CLAMP_HOLE_H - PIN_D / 2 - 1 >= SV_CABLE_H + SV_CABLE_T / 2, "holder ear upper part reaches the servo cable"

# ---- 首振りの検査 ----
# サーボの可動域 (公式仕様 0〜180°、中央から ±90°) に、20 歯のスプライン (公式ドキュメント) で中央に
# 合わせるときのずれ (1 歯 18° の半分の 9°) と余裕 1° を足した範囲を、可動部が干渉なく、隙間 TILT_CLEARANCE 以上で
# 回れることを確かめる。床は含めず、床に当たる角度は別に求める。
TILT_RANGE = (-100.0, 100.0)
TILT_CLEARANCE = 1.0       # mm
