// M5Stack BALA2 Fire 用 チルト付き Unit Mini ToF-90° (VL53L0X) マウント (前後 1 組ずつ)
//
// 座標系: 車軸中心の真下の床を原点とし、x は右、y は前、z は上。単位は mm。
// 前側ユニットを定義する。後側の台座・金具・サーボは y を反転した鏡像 (金具 B の位置) で、
// 台座は y 反転で同形になる。後側のセンサ腕とセンサは、前側をチルト軸を通る x 軸まわりに
// 180° 回した姿勢 (上下逆さ) で付く。tilt は前後とも、センサが上を向く向きを正とする。印刷部品は前後で同じ STL を使う。
// センサは寝かせて腕の棚に載せ、厚さ方向の LEGO 穴 2 個をピンで棚に留める。受光窓は Grove 端子と
// 反対の端面にあり、前を向く。Grove ケーブルはセンサの後端から出し、腕の壁の後面に沿わせて +x へ回し、
// 台座のフィンに結束バンドで留める。フィンの留め位置はチルト軸の上にあり、首振りでケーブルの長さが変わらない。
//
// part の値 (印刷部品は印刷姿勢で出力し、build.py が最下点を Z=0 に移す):
//   bracket       アームとサーボ金具をつなぐ台座 (前後で 2 個)
//   sensor_arm    サーボホイールとセンサをつなぐ腕 (前後で 2 個)
//   servo_holder  付属の金具の代わりにサーボを抱える金具 (前後で 2 個。付属の金具 A・B でもよい)
//   pin           部品どうしを留める割りピン (18 個。キット付属の黒ピンで置き換えてもよい)
//   coupon        ピン穴径の試験片 (任意)
// 表示・検査用 (車体座標。tilt はセンサの上向き角 deg、servo_pos は金具の位置 1 または -1):
//   printed       台座・金具・センサ腕 (前後とも)
//   sensors       センサ外形と Grove プラグの占有域 (前後とも)
//   servos        金具とサーボの占有域・ホイール (前後とも)
//   robot         BALA2 Fire の外形 (公式写真からの推定値)
//   moving        前側のセンサ腕とセンサ (首振り範囲の計算用)
//   moving_rear   後側のセンサ腕とセンサを前側の座標へ移したもの (前側を上下に反転した形)。
//                 前側の座標では、後側の上向きの tilt も前側と同じ向きの回転になる。
//   check_robot   台座・センサ腕・センサ・サーボと BALA2 外形の交差 (空なら合格)
//   check_bracket 台座と金具・サーボの交差 (空なら合格)
//   check_moving  センサ腕・センサと、台座・金具・サーボ本体の交差 (空なら合格)
//   check_moving_rear  後側について同じ検査 (前側の座標で上下を反転して確かめる)
//   check_sensor  センサ腕とセンサの交差 (空なら合格)
//   check_holder  印刷金具とサーボ本体・ケーブル出口・bracket の交差 (空なら合格)
//   servo_model   表示用のサーボ本体・ケーブル出口・ホイール (前後とも)

part = "bracket";
tilt = 0;
servo_pos = 1;

$fn = 64;
eps = 0.01;

// ---- BALA2 Fire (公式製品写真からの推定値) ----
arm_face_y  = 28.5;   // 前後アーム外面の |y|
arm_hole_x  = 16;     // Technic 穴の列 (±x)
arm_hole_z  = [28.6, 36.6, 44.6];
wheel_r     = 21;     // 車輪半径 (推定値 20.5〜21 の上限)
wheel_x_in  = 25.5;   // タイヤ内側面 (±x)
wheel_x_out = 44.5;   // タイヤ外側面 (±x)
body_half   = 27;     // コアと台座の半幅
base_z      = 14;     // 台座の底面
top_z       = 64;     // コア上面
arm_half_w  = 31;     // アーム (上隅の耳を含む) の半幅
arm_z       = [24, 48];

// ---- Servo Kit 180° (A076-B): 公式寸法図と金具 A の公式 STL ----
clamp_len     = 40;     // 耳を含む長さ (穴の並ぶ方向)
clamp_depth   = 16.6;   // 背面から前面まで
clamp_hole_p  = 32;     // 耳の LEGO 穴の間隔
clamp_hole_h  = 11.67;  // 金具底面から耳の穴まで
servo_top_h   = 26.61;  // 金具底面からホイール裏面まで
wheel_top_h   = 35.86;  // 金具底面からホイール外面まで
shaft_back    = 8.48;   // 金具背面からサーボ軸まで
shaft_end     = 14.62;  // 金具端 (長さ方向) からサーボ軸まで
sv_wheel_d    = 24;     // サーボホイール外径
sv_wheel_hole_r = 8;    // ホイールの Ø5 穴 4 個の中心半径
// サーボケーブルの出口 (寸法図の縮尺読みに余裕を足した占有域)。軸側の金具端から長さ方向に出る。
sv_cable_h    = 4.3;    // 金具底面からケーブル中心まで
sv_cable_t    = 4;      // 金具の高さ方向の厚み
sv_cable_y    = [5, 11.5];  // 金具背面からの範囲
sv_cable_len  = 10;     // 金具端から先 (直線部と曲げの余裕)
// サーボ本体 (SG90): 外形は公式仕様 23.0 x 12.2 x 29.0。本体底面は金具底面と同じ高さとみなす。
// 金具背面から本体背面までと、本体中心が金具中心にあることは金具 A の公式 STL の内面から読んだ値。
sg90_len      = 23.0;   // 長さ (金具の長さ方向)
sg90_thk      = 12.2;   // 厚さ (金具の奥行き方向)
sg90_back     = 2.1;    // 金具背面から本体背面まで
sg90_tab_min  = 15.4;   // 本体底面からこの高さまでに取付耳がないとみなす (金具 A の耳の上端 15.65 より下)

// ---- Unit Mini ToF-90° U196 (VL53L0X): 公式寸法図と公式 STL ----
// 寝かせた姿勢で、幅は x、奥行きは y (受光窓の端面が +y、Grove 端子の端面が -y)、厚さは z。
s_wid    = 24;        // 幅
s_len    = 24;        // 奥行き
s_thk    = 8;         // 厚さ (底面に M5 の刻印、上面にスリット)
s_hole_dx = 8;        // LEGO 穴 (厚さ方向に貫通、Ø4.85) の幅方向位置 (±)
s_hole_g = 12;        // 受光窓の端面から LEGO 穴まで
win_size = [8, 4];    // 受光窓の開口 (幅, 厚さ方向)
win_h    = 4.8;       // 底面から受光窓の中心まで (開口は底面から 2.8〜6.8)
// Grove プラグの占有域 (幅 10 と高さ 5.2 は端子の切り欠きの公式寸法、端面から出る長さは推定値)
plug_w   = 10;
plug_h   = 5.2;       // 上面から下へ
plug_in  = 7;         // 端面からケース内の端子までの切り欠きの奥行き
plug_out = 6;         // 端面から後ろへ出る長さ (推定値)

// ---- 配置 (前側ユニット) ----
br_t       = 8;               // 台座の厚さ (両面からピンを 8 mm 差す)
clamp_back_y = arm_face_y + br_t;
axis_y     = clamp_back_y + shaft_back;   // チルト軸
axis_z     = arm_hole_z[1];               // チルト軸の高さ (アーム中段の穴と同じ)
clamp_x0   = 18;              // 金具底面の x。軸は -x へ出る
wheel_in_x  = clamp_x0 - servo_top_h;     // ホイール裏面
wheel_out_x = clamp_x0 - wheel_top_h;     // ホイール外面 (センサ腕の当たり面)
clamp_hole_x = clamp_x0 - clamp_hole_h;
shaft_off  = clamp_len / 2 - shaft_end;   // 金具中心から軸までの長さ方向のずれ
// 金具中心の高さ。軸のずれの向きは金具 A と B で逆になるため、台座には両方の穴を開ける。
function clamp_zc(pos) = axis_z + pos * shaft_off;

// センサは受光窓の中心がチルト軸の高さに来るように棚に載せ、幅の中央を x = 0 に置く。
sensor_back = 24;             // チルト軸からセンサ後端 (Grove 端子の端面) まで
sensor_z0  = axis_z - win_h;  // センサ底面 (棚の上面)
shelf_t    = 3;               // 棚の厚さ
boss_d     = 8;               // センサ固定ピンの穴の深さ (棚を含む)
shelf_y0   = 17;              // チルト軸から棚の後縁まで (首振りで金具の前面を避ける)
shelf_x1   = s_wid / 2 + 2;   // 棚の +x 端
s_hole_y   = axis_y + sensor_back + s_len - s_hole_g;  // センサの LEGO 穴の y

// ---- ケーブル押さえ ----
// Grove ケーブルはセンサの後端から出し、センサ腕の壁の後面 (チルト軸の高さ) に沿わせて +x へ回し、
// x = cable_x で後ろへ曲げてフィンの +x 面に沿わせる。
// 結束バンド (幅 2.5 mm 以下、厚さ 1.2 mm 以下) を、ケーブルを挟む 2 本の溝に通して締める。
cable_r    = 1.6;             // ケーブル半径 (推定値)
cable_x    = 36;
fin_t      = 3;               // フィンと壁の厚さ
fin_x      = [cable_x - cable_r - fin_t, cable_x - cable_r];
fin_h      = 12;              // フィンと壁の高さ (z、軸を中心に)
fin_tip    = 4;               // チルト軸からフィン先端まで (y)
tie_slot   = [3.2, 1.8];      // 溝の断面 (y, z)
tie_dz     = 3.2;             // 溝の中心の z (軸から ±)
fin_tie_y  = [0, arm_face_y + br_t / 2 - axis_y];  // フィンの溝の y (軸から。軸上と台座の厚さの中央)
wall_y0    = 16;              // チルト軸から壁の後面まで (y。ケーブルは後面に沿う)
wall_x0    = 8;               // 壁の -x 端 (ケーブルはこれより -x でプラグから曲がる)
wall_tie_x = [22, 30];        // 壁の溝の x

// ---- 造形 ----
pin_d     = 4.9;      // Technic ピン穴 (印刷で縮む分を含む)
cb_d      = 6.4;      // ピンのつば用ざぐり
cb_h      = 0.8;
hub_t     = 8;        // センサ腕のハブ厚 (ホイールへピンを 8 mm 差す)
hub_r     = 13;
hub_center_d = 7;     // ホイール中心のねじ頭の逃げ
wall      = 2.4;
coupon_d  = [4.8, 4.9, 5.0, 5.1];
// 割りピン: 中央のつばの両側に軸。つばは相手側部品のざぐりに入る。
// 横倒しで印刷し、上下を平らに落とす。先端の割りが印刷面内でたわみ、山が穴の内面を押す。
pin_half    = 7.1;    // つばの面から先端まで (ざぐりの先の穴の長さ 7.2 以下)
pin_d_shaft = 4.8;    // 軸径
pin_ridge_d = 5.1;    // 先端寄りの山の径
pin_ridge_w = 1.2;    // 山の幅
pin_ridge_at = 1.6;   // 先端から山の中心まで
pin_tip_ch  = 0.5;    // 先端の面取り
pin_collar_d = 6.0;   // つばの径 (ざぐり 6.4)
pin_collar_t = 0.7;   // つばの厚さ (ざぐり 0.8)
pin_flat    = 3.4;    // 上下の平面の間隔 (印刷時の高さ)。軸の縁の張り出しを 45° 以内にする
pin_slot    = [1.0, 5.0];  // 割りの幅と先端からの深さ
check_inset = 0.05;   // 干渉検査で相手の外形を縮める量
// 印刷金具: 背板・底・両端の壁でサーボを囲み、両端の壁の前縁の爪で前へ抜けないようにする。
// サーボは前から押し込み (ケーブルは壁の溝に入る)、軸と反対側の本体上面を結束バンドで底へ引きつけて留める。
// 長さ方向に対称なので、金具の位置 1 と -1 (付属の金具 A と B に相当) に同じ部品を使う。
hd_fit     = 0.15;    // 本体との片側の隙間
hd_wall    = 2;       // 両端の壁の厚さ
hd_floor   = 2.4;     // 底の厚さ (本体底面より外へ出る)
hd_h       = 12;      // 本体底面から壁の上端まで
hd_lip     = 0.6;     // 爪の張り出し
hd_lip_h   = 4;       // 爪の長さ (壁の上端から)
hd_rib     = [0.5, 0.3];  // 両端の壁の内面の圧入リブ (半径, 張り出し)
hd_rib_h   = [1, 9];  // リブの本体底面からの高さ
hd_tie_dz  = 7.5;     // 結束バンドの溝の、本体中心から長さ方向の位置 (±、使うのは軸と反対側)
hd_tie     = [3.2, 1.3];  // 溝の幅と深さ
hd_ear_y   = 8;       // 耳の奥行き (ピンを差す深さ)
hd_ear_low = 4.5;     // 耳の下部 (ケーブルの下) の奥行き
hd_ear_top = clamp_hole_h + pin_d / 2 + 1.2;  // 本体底面から耳の上端まで
assert(hd_ear_top <= sg90_tab_min, "holder ear reaches the servo mounting tabs");
assert(hd_ear_low <= sv_cable_y[0], "holder ear lower part reaches the servo cable");
assert(clamp_hole_h - pin_d / 2 - 1 >= sv_cable_h + sv_cable_t / 2, "holder ear upper part reaches the servo cable");

hub_x1 = wheel_out_x;
hub_x0 = wheel_out_x - hub_t;
boss_x = [-s_hole_dx - pin_d / 2 - wall, s_hole_dx + pin_d / 2 + wall];
boss_y = [s_hole_y - pin_d / 2 - wall, s_hole_y + pin_d / 2 + wall];
br_x   = [clamp_hole_x - pin_d / 2 - wall, arm_hole_x + pin_d / 2 + wall];
sv_cable_x = [clamp_x0 - sv_cable_h - sv_cable_t / 2, clamp_x0 - sv_cable_h + sv_cable_t / 2];
// 軸側の金具端と、そこからケーブルが出る先の端 (z)。
function sv_cable_z(pos) = let(end = clamp_zc(pos) - pos * clamp_len / 2)
    pos > 0 ? [end - sv_cable_len, end] : [end, end + sv_cable_len];
br_z   = [clamp_zc(-1) - clamp_hole_p / 2 - pin_d / 2 - wall,
          clamp_zc(1) + clamp_hole_p / 2 + pin_d / 2 + wall];

echo(str("LAYOUT axis_y=", axis_y, " axis_z=", axis_z, " wheel_out_x=", wheel_out_x,
         " wheel_in_x=", wheel_in_x, " clamp_hole_x=", clamp_hole_x, " hub_x0=", hub_x0,
         " sensor_back_y=", axis_y + sensor_back, " sensor_front_y=", axis_y + sensor_back + s_len,
         " br_x=", br_x, " br_z=", br_z,
         " fin_x=", fin_x, " fin_y=", [arm_face_y, axis_y + fin_tip],
         " fin_z=", [axis_z - fin_h / 2, axis_z + fin_h / 2],
         " sv_cable_x=", sv_cable_x, " sv_cable_zp=", sv_cable_z(1), " sv_cable_zn=", sv_cable_z(-1)));

module teardrop2d(d, cut = 1.15) {
    r = d / 2;
    intersection() {
        union() { circle(r); rotate(45) square(r); }
        translate([-r, -r]) square([2 * r, r + cut * r]);
    }
}

// +x 方向に長さ h の横穴。センサ腕の印刷姿勢で上になる -y 側を 45° の屋根にする。
module teardrop_x(d, h) {
    rotate([0, 90, 0]) linear_extrude(h) mirror([0, 1, 0]) teardrop2d(d);
}

// +y 方向に長さ h の穴 (台座の印刷姿勢では縦穴)。
module hole_y(d, h) { rotate([-90, 0, 0]) cylinder(d = d, h = h); }

// +z 方向に長さ h の横穴。センサ腕の印刷姿勢で上になる +x 側を 45° の屋根にする。
module teardrop_z(d, h) { linear_extrude(h) rotate(-90) teardrop2d(d); }

// +x 方向に長さ h の穴 (センサ腕の印刷姿勢では縦穴)。
module hole_x(d, h) { rotate([0, 90, 0]) cylinder(d = d, h = h); }

// x 方向の結束バンド溝 2 本 (z = ±tie_dz)。中心 (x0, y)、長さ h。
module tie_slots(x0, y, h) {
    for (s = [-1, 1])
        translate([x0 - eps, y - tie_slot[0] / 2, axis_z + s * tie_dz - tie_slot[1] / 2])
            cube([h + 2 * eps, tie_slot[0], tie_slot[1]]);
}

// ---- 台座 ----
// アーム前面に 3 本、金具の耳に 2 本の Technic ピンで固定する。金具の穴は軸ずれの向き 2 通りの 4 個。
// +x 側のフィンでケーブルを留める (チルト軸上でセンサ側の Grove ケーブル、台座の中で両方のケーブル)。
module bracket() {
    difference() {
        union() {
            translate([br_x[0], arm_face_y, br_z[0]]) cube([br_x[1] - br_x[0], br_t, br_z[1] - br_z[0]]);
            translate([br_x[1] - eps, arm_face_y, axis_z - fin_h / 2])
                cube([fin_x[0] - br_x[1] + eps, br_t, fin_h]);
            translate([fin_x[0], arm_face_y, axis_z - fin_h / 2])
                cube([fin_t, axis_y + fin_tip - arm_face_y, fin_h]);
        }
        for (dy = fin_tie_y) tie_slots(fin_x[0], axis_y + dy, fin_t);
        for (zz = arm_hole_z) translate([arm_hole_x, arm_face_y - eps, zz]) {
            hole_y(pin_d, br_t + 2 * eps);
            hole_y(cb_d, cb_h + eps);
        }
        for (pos = [-1, 1], s = [-1, 1])
            translate([clamp_hole_x, arm_face_y - eps, clamp_zc(pos) + s * clamp_hole_p / 2]) {
                hole_y(pin_d, br_t + 2 * eps);
                translate([0, br_t - cb_h, 0]) hole_y(cb_d, cb_h + 2 * eps);
            }
    }
}

// ---- センサ腕 (前側、tilt = 0 の姿勢) ----
// ハブから前へ棚を出し、センサを棚に寝かせて載せる。棚の後縁の +x 側に、Grove ケーブルを
// 後面に沿わせる壁を立てる。
// チルト軸まわりの yz 断面: ハブ円と棚の後部をつなぐ外形。原点は軸。
shelf_top = sensor_z0 - axis_z;   // 軸から棚の上面まで (負)
module arm_profile() {
    hull() {
        circle(r = hub_r);
        translate([shelf_y0, shelf_top - shelf_t]) square([10, shelf_t]);
    }
}

// 軸中心の yz 断面を x0..x1 に押し出す。
module along_x(x0, x1) {
    translate([x0, axis_y, axis_z]) rotate([90, 0, 90]) linear_extrude(x1 - x0) children();
}

module sensor_arm_body() {
    along_x(hub_x0, hub_x1) arm_profile();
    // 棚 (ハブからセンサの前端まで)
    translate([hub_x0, axis_y + shelf_y0, sensor_z0 - shelf_t])
        cube([shelf_x1 - hub_x0, sensor_back + s_len - shelf_y0, shelf_t]);
    // センサ固定ピンのボス。印刷姿勢 (+x が上) で下になる -x 側を 45° に落とす。
    hull() {
        translate([boss_x[0], boss_y[0], sensor_z0 - boss_d])
            cube([boss_x[1] - boss_x[0], boss_y[1] - boss_y[0], boss_d]);
        translate([boss_x[0] - (boss_d - shelf_t), boss_y[0], sensor_z0 - shelf_t - eps])
            cube([boss_x[1] - boss_x[0] + boss_d - shelf_t, boss_y[1] - boss_y[0], eps]);
    }
    // ケーブルを留める壁と、壁を棚につなぐ帯。壁の -x 端は、印刷姿勢 (+x が上) で棚の上面から
    // 45° で立ち上げる。
    translate([0, axis_y + wall_y0 + fin_t, 0]) rotate([90, 0, 0]) linear_extrude(fin_t)
        polygon([[wall_x0, axis_z - fin_h / 2], [fin_x[1], axis_z - fin_h / 2],
                 [fin_x[1], axis_z + fin_h / 2],
                 [wall_x0 + axis_z + fin_h / 2 - sensor_z0, axis_z + fin_h / 2],
                 [wall_x0, sensor_z0]]);
    translate([shelf_x1 - eps, axis_y + shelf_y0, sensor_z0 - shelf_t])
        cube([fin_x[1] - shelf_x1 + eps, wall_y0 + fin_t - shelf_y0, shelf_t]);
}

// 壁の結束バンド溝: y 方向に貫通し、z = 軸 ± tie_dz。
module wall_tie_slots() {
    for (x = wall_tie_x, s = [-1, 1])
        translate([x - tie_slot[0] / 2, axis_y + wall_y0 - eps, axis_z + s * tie_dz - tie_slot[1] / 2])
            cube([tie_slot[0], fin_t + 2 * eps, tie_slot[1]]);
}

module sensor_arm() {
    difference() {
        sensor_arm_body();
        // ホイールへのピン穴 4 個 (使うのは向かい合う 2 個) とつばのざぐり
        for (a = [0, 90, 180, 270])
            translate([hub_x0 - eps, axis_y + sv_wheel_hole_r * cos(a), axis_z + sv_wheel_hole_r * sin(a)]) {
                hole_x(pin_d, hub_t + 2 * eps);
                translate([hub_t - cb_h, 0, 0]) hole_x(cb_d, cb_h + 2 * eps);
            }
        translate([hub_x0 - eps, axis_y, axis_z]) hole_x(hub_center_d, hub_t + 2 * eps);
        wall_tie_slots();
        // センサの LEGO 穴へのピン穴とつばのざぐり (棚の上面側)
        for (s = [-1, 1])
            translate([s * s_hole_dx, s_hole_y, sensor_z0 - boss_d - eps]) {
                teardrop_z(pin_d, boss_d + 2 * eps);
                translate([0, 0, boss_d - cb_h]) teardrop_z(cb_d, cb_h + 2 * eps);
            }
    }
}

// ---- 割りピン ----
// x 方向が軸、原点がつばの中央。印刷姿勢 (平面を下) で出力する。
assert(pin_collar_t <= cb_h && pin_collar_d < cb_d, "pin collar larger than the counterbore");
assert(pin_collar_t + pin_half <= min(br_t, hub_t, boss_d), "pin longer than the printed hole");
assert(pin_flat / 2 <= pin_d_shaft / 2 * sin(45) + 0.01, "pin edge overhang above 45 deg");
module pin_half_shaft() {
    // つばの面 (x = 0) から +x へ。
    rotate([0, 90, 0]) {
        cylinder(d = pin_d_shaft, h = pin_half - pin_tip_ch);
        translate([0, 0, pin_half - pin_tip_ch])
            cylinder(d1 = pin_d_shaft, d2 = pin_d_shaft - 2 * pin_tip_ch, h = pin_tip_ch);
        translate([0, 0, pin_half - pin_ridge_at - pin_ridge_w / 2]) {
            cylinder(d1 = pin_d_shaft, d2 = pin_ridge_d, h = pin_ridge_w / 2);
            translate([0, 0, pin_ridge_w / 2]) cylinder(d1 = pin_ridge_d, d2 = pin_d_shaft, h = pin_ridge_w / 2);
        }
    }
}

module pin() {
    translate([0, 0, pin_flat / 2]) difference() {
        intersection() {
            union() {
                rotate([0, 90, 0]) cylinder(d = pin_collar_d, h = pin_collar_t, center = true);
                for (m = [0, 1]) mirror([m, 0, 0]) translate([pin_collar_t / 2 - eps, 0, 0]) pin_half_shaft();
            }
            cube([2 * (pin_half + pin_collar_t), 2 * pin_collar_d, pin_flat], center = true);
        }
        for (m = [0, 1]) mirror([m, 0, 0])
            translate([pin_collar_t / 2 + pin_half - pin_slot[1], -pin_slot[0] / 2, -pin_flat])
                cube([pin_slot[1] + eps, pin_slot[0], 2 * pin_flat]);
    }
}

// ---- 印刷金具 ----
// 金具の座標: 原点は金具の背面・本体底面・長さ方向の中心。u は本体の高さ方向 (軸側が正)、v は奥行き、w は長さ。
hd_pocket = [sg90_len + 2 * hd_fit, sg90_thk + 2 * hd_fit];
hd_half   = hd_pocket[0] / 2 + hd_wall;   // 壁の外面まで
module holder_local() {
    pv = [sg90_back, sg90_back + hd_pocket[1]];
    difference() {
        union() {
            // 背板・底・両端の壁
            translate([-hd_floor, 0, -hd_half]) cube([hd_floor + hd_h, sg90_back, 2 * hd_half]);
            translate([-hd_floor, 0, -hd_half]) cube([hd_floor, clamp_depth, 2 * hd_half]);
            for (s = [-1, 1]) translate([-hd_floor, 0, s > 0 ? hd_half - hd_wall : -hd_half])
                cube([hd_floor + hd_h, clamp_depth, hd_wall]);
            // 耳: 穴の周りは奥行き 8、その下はケーブルを避けて奥行き 4.5
            for (s = [-1, 1]) mirror([0, 0, s > 0 ? 0 : 1]) {
                translate([-hd_floor, 0, hd_half - eps]) cube([hd_floor + hd_ear_top, hd_ear_low, clamp_len / 2 - hd_half + eps]);
                translate([clamp_hole_h - pin_d / 2 - 1, 0, hd_half - eps])
                    cube([hd_ear_top - (clamp_hole_h - pin_d / 2 - 1), hd_ear_y, clamp_len / 2 - hd_half + eps]);
            }
            // 爪と圧入リブ。爪は押し込み側を面取りし、奥側の面は 45° (印刷時の下面)
            for (s = [-1, 1]) mirror([0, 0, s > 0 ? 0 : 1]) {
                translate([hd_h - hd_lip_h, 0, hd_pocket[0] / 2 + eps]) rotate([0, 90, 0]) linear_extrude(hd_lip_h)
                    polygon([[0, pv[1]], [hd_lip, pv[1] + hd_lip], [hd_lip, clamp_depth - 0.5],
                             [0.15, clamp_depth], [0, clamp_depth]]);
                for (u = hd_rib_h) translate([u, pv[0] - eps, hd_pocket[0] / 2 + hd_rib[0] - hd_rib[1]])
                    rotate([-90, 0, 0]) cylinder(r = hd_rib[0], h = pv[1] - pv[0] + eps, $fn = 24);
            }
        }
        // サーボ本体の空間
        translate([0, pv[0], -hd_pocket[0] / 2]) cube([hd_h + eps, hd_pocket[1], hd_pocket[0]]);
        // ケーブル出口の溝 (両端の壁。前縁まで開け、サーボと一緒に前から入れる)
        for (s = [-1, 1]) translate([sv_cable_h - sv_cable_t / 2 - 0.5, sv_cable_y[0], s > 0 ? hd_half - hd_wall - eps : -hd_half - eps])
            cube([sv_cable_t + 1, clamp_depth - sv_cable_y[0] + eps, hd_wall + 2 * eps]);
        // ピン穴
        for (s = [-1, 1]) translate([clamp_hole_h, -eps, s * clamp_hole_p / 2]) hole_y(pin_d, hd_ear_y + 2 * eps);
        // 結束バンドの溝: 背板の背面と底の外面に沿う。バンドは前を回ってサーボ本体の上面へ掛ける
        for (s = [-1, 1]) translate([0, 0, s * hd_tie_dz - hd_tie[0] / 2]) {
            translate([-hd_floor - eps, -eps, 0]) cube([hd_floor + hd_h + 2 * eps, hd_tie[1] + eps, hd_tie[0]]);
            translate([-hd_floor - eps, -eps, 0]) cube([hd_tie[1] + eps, clamp_depth + 2 * eps, hd_tie[0]]);
        }
    }
}

// 車体座標へ: u = clamp_x0 - x、v = y - clamp_back_y、w = z - clamp_zc(pos)。
module at_clamp(pos) {
    translate([clamp_x0, clamp_back_y, clamp_zc(pos)]) mirror([1, 0, 0]) children();
}
module servo_holder(pos) { at_clamp(pos) holder_local(); }

// サーボ本体 (軸の台座までを直方体とみなす) とケーブル出口。
module sg90(pos, inset = 0) {
    at_clamp(pos) translate([inset, sg90_back + inset, -sg90_len / 2 + inset])
        cube([servo_top_h - 2 * inset, sg90_thk - 2 * inset, sg90_len - 2 * inset]);
    translate([sv_cable_x[0] + inset, clamp_back_y + sv_cable_y[0] + inset, sv_cable_z(pos)[0] + inset])
        cube([sv_cable_t - 2 * inset, sv_cable_y[1] - sv_cable_y[0] - 2 * inset, sv_cable_len - 2 * inset]);
    // 本体端からケーブル出口の始まりまで
    translate([sv_cable_x[0] + inset, clamp_back_y + sv_cable_y[0] + inset,
               pos > 0 ? sv_cable_z(pos)[1] - eps : clamp_zc(pos) + sg90_len / 2])
        cube([sv_cable_t - 2 * inset, sv_cable_y[1] - sv_cable_y[0] - 2 * inset, clamp_len / 2 - sg90_len / 2 + eps]);
}

// ---- 試験片 ----
module coupon() {
    pitch = 9;
    w = pitch * len(coupon_d) + 3;
    difference() {
        cube([w, 12, br_t]);
        for (i = [0 : len(coupon_d) - 1])
            translate([3 + pitch / 2 + i * pitch - 1.5, 6, -eps]) {
                cylinder(d = coupon_d[i], h = br_t + 2 * eps);
                translate([0, 0, br_t - cb_h]) cylinder(d = cb_d, h = cb_h + 2 * eps);
            }
        // 穴径の順を示す切り欠き: 細い側から 1, 2, 3, 4 本
        for (i = [0 : len(coupon_d) - 1], k = [0 : i])
            translate([3 + pitch / 2 + i * pitch - 1.5 - 1.6 + k * 1.1, -eps, br_t - 1]) cube([0.6, 1.2, 1 + eps]);
    }
}

// ---- 表示・検査用の外形 ----
// チルト軸まわりに上向き tilt 度回す。
module tilted(a) {
    translate([0, axis_y, axis_z]) rotate([a, 0, 0]) translate([0, -axis_y, -axis_z]) children();
}

// 前側: 受光窓は +y、Grove 端子は -y を向く。検査用の外形 (ケースを包む直方体と Grove プラグ)。
module sensor(inset = 0) {
    translate([-s_wid / 2 + inset, axis_y + sensor_back + inset, sensor_z0 + inset])
        cube([s_wid - 2 * inset, s_len - 2 * inset, s_thk - 2 * inset]);
    translate([-plug_w / 2 + inset, axis_y + sensor_back - plug_out + inset, sensor_z0 + s_thk - plug_h + inset])
        cube([plug_w - 2 * inset, plug_out + plug_in - 2 * inset, plug_h - 2 * inset]);
}

// 表示用の外形: 角の丸み、LEGO 穴、受光窓と Grove 端子の切り欠きを付ける。
module sensor_model() {
    difference() {
        translate([0, axis_y + sensor_back, sensor_z0]) linear_extrude(s_thk)
            offset(r = 3) translate([-s_wid / 2 + 3, 3]) square([s_wid - 6, s_len - 6]);
        for (s = [-1, 1]) translate([s * s_hole_dx, s_hole_y, sensor_z0 - eps])
            cylinder(d = 4.85, h = s_thk + 2 * eps);
        translate([-win_size[0] / 2, axis_y + sensor_back + s_len - 1, axis_z - win_size[1] / 2])
            cube([win_size[0], 1 + eps, win_size[1]]);
        translate([-plug_w / 2, axis_y + sensor_back - eps, sensor_z0 + s_thk - plug_h])
            cube([plug_w, plug_in + eps, plug_h + eps]);
    }
}

// 金具とサーボ本体の占有域 (公式寸法図の外形を包む直方体。ホイール裏面まで含む) と、
// サーボケーブルの出口。
module servo_body(pos, inset = 0) {
    translate([wheel_in_x + inset, clamp_back_y + inset, clamp_zc(pos) - clamp_len / 2 + inset])
        cube([clamp_x0 - wheel_in_x - 2 * inset, clamp_depth - 2 * inset, clamp_len - 2 * inset]);
    translate([sv_cable_x[0] + inset, clamp_back_y + sv_cable_y[0] + inset, sv_cable_z(pos)[0] + inset])
        cube([sv_cable_t - 2 * inset, sv_cable_y[1] - sv_cable_y[0] - 2 * inset, sv_cable_len - 2 * inset]);
}

module servo_wheel(inset = 0) {
    along_x(wheel_out_x + inset, wheel_in_x - inset) circle(d = sv_wheel_d - 2 * inset);
}

module front_and_rear() { children(); mirror([0, 1, 0]) children(); }
// チルト軸の高さの水平面で上下に反転する。後側のセンサ腕とセンサは、前側をこれと y の反転で移した姿勢
// (チルト軸を通る x 軸まわりの 180° 回転) になる。
module flip_z() { translate([0, 0, axis_z]) mirror([0, 0, 1]) translate([0, 0, -axis_z]) children(); }
// 可動部 (センサ腕・センサ) を前後に置く。後側は上下に反転するため、同じ上向きの tilt で逆に回す。
module front_and_rear_tilted(t) { tilted(t) children(); mirror([0, 1, 0]) flip_z() tilted(-t) children(); }

module robot(inset = 0) {
    translate([-body_half + inset, -body_half + inset, base_z + inset])
        cube([2 * (body_half - inset), 2 * (body_half - inset), top_z - base_z - 2 * inset]);
    for (sy = [-1, 1])
        translate([-arm_half_w + inset, sy > 0 ? body_half : -arm_face_y + inset, arm_z[0] + inset])
            cube([2 * (arm_half_w - inset), arm_face_y - body_half - inset, arm_z[1] - arm_z[0] - 2 * inset]);
    for (sx = [-1, 1])
        translate([sx * (wheel_x_in + wheel_x_out) / 2, 0, wheel_r]) rotate([0, 90, 0])
            cylinder(r = wheel_r - inset, h = wheel_x_out - wheel_x_in - 2 * inset, center = true, $fn = 128);
}

// ---- 印刷姿勢 ----
// 台座: アーム側の面を下 (y → z)。センサ腕: ハブの外面 (-x) を下 (x → z)。
module print_bracket() { rotate([90, 0, 0]) bracket(); }
module print_sensor_arm() { rotate([0, -90, 0]) sensor_arm(); }
// 印刷金具: 背面を下 (v → z)。
module print_servo_holder() { rotate([90, 0, 0]) holder_local(); }

if (part == "bracket") print_bracket();
else if (part == "sensor_arm") print_sensor_arm();
else if (part == "servo_holder") print_servo_holder();
else if (part == "pin") pin();
else if (part == "coupon") coupon();
else if (part == "printed") {
    front_and_rear() { bracket(); servo_holder(servo_pos); }
    front_and_rear_tilted(tilt) sensor_arm();
}
else if (part == "sensors") front_and_rear_tilted(tilt) sensor();
else if (part == "servos") front_and_rear() { servo_body(servo_pos); tilted(tilt) servo_wheel(); }
else if (part == "servo_model") front_and_rear() { sg90(servo_pos); tilted(tilt) servo_wheel(); }
else if (part == "robot") robot();
else if (part == "moving") tilted(tilt) { sensor_arm(); sensor(); }
else if (part == "moving_rear") flip_z() tilted(-tilt) { sensor_arm(); sensor(); }
// 組み立て手順ページ用: 前側ユニットの部品を組立位置 (車体座標、チルト 0、金具位置 1) で出す。
// ピンは軸を x に向け、中心を原点に置く。
else if (part == "asm_bracket") bracket();
else if (part == "asm_servo_holder") servo_holder(1);
else if (part == "asm_servo") sg90(1);
else if (part == "asm_servo_wheel") servo_wheel();
else if (part == "asm_sensor_arm") sensor_arm();
else if (part == "asm_sensor") sensor_model();
else if (part == "asm_robot") robot();
else if (part == "asm_pin") translate([0, 0, -pin_flat / 2]) pin();
else if (part == "check_robot")
    intersection() {
        union() {
            front_and_rear() { bracket(); servo_body(servo_pos); servo_holder(servo_pos); tilted(tilt) servo_wheel(); }
            front_and_rear_tilted(tilt) { sensor_arm(); sensor(); }
        }
        robot(check_inset);
    }
else if (part == "check_bracket")
    intersection() { bracket(); union() { servo_body(1, check_inset); servo_body(-1, check_inset); servo_wheel(check_inset); } }
else if (part == "check_moving")
    intersection() {
        tilted(tilt) union() { sensor_arm(); sensor(); }
        union() { bracket(); servo_body(servo_pos, check_inset); servo_holder(servo_pos); }
    }
else if (part == "check_moving_rear")
    intersection() {
        flip_z() tilted(-tilt) union() { sensor_arm(); sensor(); }
        union() { bracket(); servo_body(servo_pos, check_inset); servo_holder(servo_pos); }
    }
else if (part == "check_sensor") intersection() { sensor_arm(); sensor(check_inset); }
// bracket は背面で接するので、背面方向へ check_inset ずらして重なりだけを見る。
else if (part == "check_holder") intersection() {
    servo_holder(servo_pos);
    union() { sg90(servo_pos, 0.25); translate([0, -check_inset, 0]) bracket(); }
}
else assert(false, str("unknown part: ", part));
