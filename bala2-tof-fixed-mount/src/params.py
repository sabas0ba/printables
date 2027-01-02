"""M5Stack BALA2 Fire 用の水平固定 Unit Mini ToF-90° マウントの寸法と配置。

座標系: 車軸中心の真下の床を原点とし、x は右、y は前、z は上。単位は mm。値は前側ユニットのもの。
部品は x について対称で、後側は前側を z 軸まわりに 180° 回した位置に同じ部品を付ける。

BALA2・センサ・ピン穴の値は bala2-tof-mount/src/params.py と同じで、build.py が一致を確かめる。
"""
import math

# ---- BALA2 Fire (公式製品写真からの推定値) ----
ARM_FACE_Y = 28.5          # 前後アーム外面の |y|
ARM_HOLE_X = 16.0          # Technic 穴の列 (±x)
ARM_HOLE_Z = (28.6, 36.6, 44.6)
WHEEL_R = 21.0
WHEEL_X_IN = 25.5
WHEEL_X_OUT = 44.5
BODY_HALF = 27.0
BASE_Z = 14.0
TOP_Z = 64.0
ARM_HALF_W = 31.0
ARM_Z = (24.0, 48.0)

# ---- Unit Mini ToF-90° U196 (VL53L0X): 公式寸法図と公式 STL ----
# 寝かせた姿勢で、幅は x、奥行きは y (受光窓の端面が +y、Grove 端子の端面が -y)、厚さは z。
S_WID = 24.0
S_LEN = 24.0
S_THK = 8.0
S_HOLE_DX = 8.0            # LEGO 穴 (厚さ方向に貫通) の幅方向位置 (±)
S_HOLE_G = 12.0            # 受光窓の端面から LEGO 穴まで
WIN_H = 4.8                # 底面から受光窓の中心まで
PLUG_W = 10.0              # Grove 端子の切り欠きの幅 (公式寸法図)
PLUG_H = 5.2               # 同じく上面から下への高さ
PLUG_IN = 7.0              # 端面から端子までの切り欠きの奥行き
PLUG_OUT = 6.0             # プラグが端面から後ろへ出る長さ (推定値)
FINGER = 6.0               # プラグをつまむ指の厚さ (抜き差しの経路の余裕)

# ---- Grove ケーブル (断面は推定値) ----
CABLE_D = 3.2              # 外径 (推定値)
CABLE_R = CABLE_D / 2
CABLE_BEND_R = 5 * CABLE_D  # 固定配線の最小曲げ半径 (中心線)。igus の固定配線の値 5 x 外径を流用
CABLE_STRAIGHT = 2.0       # プラグを出てから曲げ始めるまでの直線
CABLE_CLEARANCE = 1.0      # ケーブルと部品・車体の隙間

# ---- 造形 ----
MIN_FEATURE = 0.59
PIN_D = 4.9                # Technic ピン穴 (印刷で縮む分を含む)
CB_D = 6.4                 # ピンのつば用ざぐり
CB_H = 0.8
WALL = 2.4
TEARDROP_CUT = 1.15        # 横穴の屋根の頂部を穴中心から半径のこの倍で平らに落とす

# ---- 台座 (アームの面に当てる板) ----
PLATE_T = 8.0              # 厚さ (ピンを 8 mm 差す)
PLATE_PIN_Z = ARM_HOLE_Z[:2]  # 使う穴の段 (下段と中段)。上段を使わず、ケーブルを板の上へ低く通す
PLATE_Y = (ARM_FACE_Y, ARM_FACE_Y + PLATE_T)
PLATE_X = ARM_HOLE_X + PIN_D / 2 + WALL            # 半幅
PLATE_Z = (PLATE_PIN_Z[0] - PIN_D / 2 - WALL, PLATE_PIN_Z[1] + PIN_D / 2 + WALL)

# ---- センサと棚 ----
WINDOW_Z = ARM_HOLE_Z[1]   # 受光窓の中心の高さ (サーボ版のチルト軸と同じ)
SENSOR_Z0 = WINDOW_Z - WIN_H
PLUG_Z = SENSOR_Z0 + S_THK - PLUG_H / 2            # プラグ (ケーブルの出口) の中心の高さ


def _cable_riser_y():
    """ケーブルを上へ立てる位置 (中心線の y)。プラグから後ろへ出したケーブルを半径 CABLE_BEND_R で上へ曲げ、
    板の上端の前の角を外側から CABLE_CLEARANCE で避ける最小の位置。"""
    corner_y, corner_z = PLATE_Y[1], PLATE_Z[1]
    need = CABLE_BEND_R + CABLE_R + CABLE_CLEARANCE
    dz = PLUG_Z + CABLE_BEND_R - corner_z
    return corner_y + math.sqrt(need ** 2 - dz ** 2) - CABLE_BEND_R


RISER_Y = math.ceil(_cable_riser_y() * 2) / 2      # 0.5 mm 単位に切り上げる
SENSOR_BACK_Y = RISER_Y + CABLE_BEND_R + CABLE_STRAIGHT + PLUG_OUT
SENSOR_FRONT_Y = SENSOR_BACK_Y + S_LEN
S_HOLE_Y = SENSOR_FRONT_Y - S_HOLE_G
CABLE_TOP_Z = TOP_Z        # ケーブルの通り道をここ (BALA2 の上面の高さ) まで空ける。先の経路は未決

SHELF_T = 3.0
SHELF_X = S_WID / 2 + 2    # 半幅
BOSS_D = 8.0               # センサ固定ピンの穴の深さ (棚を含む)
BOSS_X = S_HOLE_DX + PIN_D / 2 + WALL               # 半幅
BOSS_Y = (S_HOLE_Y - PIN_D / 2 - WALL, S_HOLE_Y + PIN_D / 2 + WALL)
GUSSET = 4.0               # 板の前面と棚の下面の内角を埋める三角の脚の長さ

# ---- 視野 ----
BEAM_HALF_ANGLE = 12.5     # deg, 公式仕様の視野角 25°
WINDOW_RADIUS = 4.5        # mm, 受光窓 (8 x 4) を包む円の半径

# bala2-tof-mount/src/params.py と一致を確かめる名前
SHARED = ("ARM_FACE_Y", "ARM_HOLE_X", "ARM_HOLE_Z", "WHEEL_R", "WHEEL_X_IN", "WHEEL_X_OUT", "BODY_HALF",
          "BASE_Z", "TOP_Z", "ARM_HALF_W", "ARM_Z", "S_WID", "S_LEN", "S_THK", "S_HOLE_DX", "S_HOLE_G",
          "WIN_H", "PLUG_W", "PLUG_H", "PLUG_IN", "PLUG_OUT", "MIN_FEATURE", "PIN_D", "CB_D", "CB_H", "WALL",
          "TEARDROP_CUT", "SHELF_T", "BOSS_D")
