// M5Stack BALA2 Fire 用 チルト付き Unit Ultrasonic マウント (前後 1 組ずつ)
//
// 座標系: 車軸中心の真下の床を原点とし、x は右、y は前、z は上。単位は mm。
// 前側ユニットを定義し、後側ユニットは y を反転した鏡像 (金具 B を使う) とする。
// 印刷部品は前後で同じ STL を使う。台座は y 反転で同形、センサ腕は z 対称なので
// 鏡像が回転コピーになる。後側のセンサ腕とセンサは上下を反転して付ける。
//
// part の値 (印刷部品は印刷姿勢で出力し、build.py が最下点を Z=0 に移す):
//   bracket       アームとサーボ金具をつなぐ台座 (前後で 2 個)
//   sensor_arm    サーボホイールとセンサをつなぐ腕 (前後で 2 個)
//   coupon        ピン穴径の試験片 (任意)
// 表示・検査用 (車体座標。tilt はセンサの上向き角 deg、servo_pos は金具の位置 1 または -1):
//   printed       台座とセンサ腕 (前後とも)
//   sensors       センサ外形 (前後とも)
//   servos        金具とサーボの占有域・ホイール (前後とも)
//   robot         BALA2 Fire の外形 (公式写真からの推定値)
//   moving        前側のセンサ腕とセンサ (首振り範囲の計算用)
//   check_robot   台座・センサ腕・センサ・サーボと BALA2 外形の交差 (空なら合格)
//   check_bracket 台座と金具・サーボの交差 (空なら合格)
//   check_moving  センサ腕・センサと、台座・金具・サーボ本体の交差 (空なら合格)
//   check_sensor  センサ腕とセンサの交差 (空なら合格)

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

// ---- Unit Ultrasonic U098-B1/B2 (公式 STL) ----
s_len    = 56;        // 長辺
s_wid    = 24;        // 短辺
s_thk    = 9;         // ケース厚
s_total  = 15.2;      // 送受波器を含む厚さ
s_hole_lx = 44;       // Grove の反対側の端から LEGO 穴まで (Grove 端から 12)
s_hole_dz = 8;        // LEGO 穴の短辺方向位置 (±)
xdcr_lx  = [9.85, 31.85];  // Grove の反対側の端から送受波器中心まで
xdcr_d   = 16;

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

plate_d    = 19;              // チルト軸からセンサ背板の後面まで
plate_t    = 3;               // センサ背板の厚さ
boss_d     = 8;               // センサ固定ピンの穴の深さ (背板を含む)
sensor_back = plate_d + plate_t;          // チルト軸からセンサ背面まで
s_x0       = -s_len / 2;      // センサの Grove 端の x (前側)
s_hole_x   = s_x0 + (s_len - s_hole_lx);  // センサの LEGO 穴の x

// ---- 造形 ----
pin_d     = 4.9;      // Technic ピン穴 (印刷で縮む分を含む)
cb_d      = 6.4;      // ピンのつば用ざぐり
cb_h      = 0.8;
hub_t     = 8;        // センサ腕のハブ厚 (ホイールへピンを 8 mm 差す)
hub_r     = 13;
hub_center_d = 7;     // ホイール中心のねじ頭の逃げ
wall      = 2.4;
coupon_d  = [4.8, 4.9, 5.0, 5.1];
check_inset = 0.05;   // 干渉検査で相手の外形を縮める量

hub_x1 = wheel_out_x;
hub_x0 = wheel_out_x - hub_t;
boss_x = [s_hole_x - pin_d / 2 - wall, s_hole_x + pin_d / 2 + wall];
br_x   = [clamp_hole_x - pin_d / 2 - wall, arm_hole_x + pin_d / 2 + wall];
br_z   = [clamp_zc(-1) - clamp_hole_p / 2 - pin_d / 2 - wall,
          clamp_zc(1) + clamp_hole_p / 2 + pin_d / 2 + wall];

echo(str("LAYOUT axis_y=", axis_y, " axis_z=", axis_z, " wheel_out_x=", wheel_out_x,
         " wheel_in_x=", wheel_in_x, " clamp_hole_x=", clamp_hole_x, " hub_x0=", hub_x0,
         " sensor_back_y=", axis_y + sensor_back, " br_x=", br_x, " br_z=", br_z));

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

// +y 方向に長さ h の穴 (印刷姿勢では縦穴)。
module hole_y(d, h) { rotate([-90, 0, 0]) cylinder(d = d, h = h); }

// ---- 台座 ----
// アーム前面に 3 本、金具の耳に 2 本の Technic ピンで固定する。金具の穴は軸ずれの向き 2 通りの 4 個。
module bracket() {
    difference() {
        translate([br_x[0], arm_face_y, br_z[0]]) cube([br_x[1] - br_x[0], br_t, br_z[1] - br_z[0]]);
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
// チルト軸まわりの yz 断面: ハブ円と背板をつなぐ外形。原点は軸。
module arm_profile() {
    hull() {
        circle(r = hub_r);
        translate([sensor_back - plate_t, -s_wid / 2]) square([plate_t, s_wid]);
    }
}

// 軸中心の yz 断面を x0..x1 に押し出す。
module along_x(x0, x1) {
    translate([x0, axis_y, axis_z]) rotate([90, 0, 90]) linear_extrude(x1 - x0) children();
}

module sensor_arm_body() {
    along_x(hub_x0, hub_x1) arm_profile();
    // 背板とセンサ固定ピンのボス
    translate([s_x0, axis_y + plate_d, axis_z - s_wid / 2]) cube([s_len, plate_t, s_wid]);
    translate([boss_x[0], axis_y + sensor_back - boss_d, axis_z - s_wid / 2])
        cube([boss_x[1] - boss_x[0], boss_d, s_wid]);
}

module sensor_arm() {
    difference() {
        sensor_arm_body();
        // ホイールへのピン穴 4 個 (使うのは向かい合う 2 個) とつばのざぐり
        for (a = [0, 90, 180, 270])
            translate([hub_x0 - eps, axis_y + sv_wheel_hole_r * cos(a), axis_z + sv_wheel_hole_r * sin(a)]) {
                teardrop_x(pin_d, hub_t + 2 * eps);
                translate([hub_t - cb_h, 0, 0]) teardrop_x(cb_d, cb_h + 2 * eps);
            }
        translate([hub_x0 - eps, axis_y, axis_z]) teardrop_x(hub_center_d, hub_t + 2 * eps);
        // センサの LEGO 穴へのピン穴とつばのざぐり
        for (s = [-1, 1])
            translate([s_hole_x, axis_y + sensor_back - boss_d - eps, axis_z + s * s_hole_dz]) {
                hole_y(pin_d, boss_d + 2 * eps);
                translate([0, boss_d - cb_h, 0]) hole_y(cb_d, cb_h + 2 * eps);
            }
    }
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

module sensor(inset = 0) {
    // 前側: Grove 端は -x、送受波器は +y を向く。
    translate([s_x0 + inset, axis_y + sensor_back + inset, axis_z - s_wid / 2 + inset])
        cube([s_len - 2 * inset, s_thk - 2 * inset, s_wid - 2 * inset]);
    for (lx = xdcr_lx)
        translate([s_x0 + s_len - lx, axis_y + sensor_back + s_thk - eps, axis_z])
            hole_y(xdcr_d - 2 * inset, s_total - s_thk + eps - inset);
}

// 金具とサーボ本体の占有域 (公式寸法図の外形を包む直方体。ホイール裏面まで含む)。
module servo_body(pos, inset = 0) {
    translate([wheel_in_x + inset, clamp_back_y + inset, clamp_zc(pos) - clamp_len / 2 + inset])
        cube([clamp_x0 - wheel_in_x - 2 * inset, clamp_depth - 2 * inset, clamp_len - 2 * inset]);
}

module servo_wheel(inset = 0) {
    along_x(wheel_out_x + inset, wheel_in_x - inset) circle(d = sv_wheel_d - 2 * inset);
}

module front_and_rear() { children(); mirror([0, 1, 0]) children(); }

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
// 台座: アーム側の面を下 (y → z)。センサ腕: センサ側の面を下 (-y → z)。
module print_bracket() { rotate([90, 0, 0]) bracket(); }
module print_sensor_arm() { rotate([-90, 0, 0]) sensor_arm(); }

if (part == "bracket") print_bracket();
else if (part == "sensor_arm") print_sensor_arm();
else if (part == "coupon") coupon();
else if (part == "printed") front_and_rear() { bracket(); tilted(tilt) sensor_arm(); }
else if (part == "sensors") front_and_rear() tilted(tilt) sensor();
else if (part == "servos") front_and_rear() { servo_body(servo_pos); tilted(tilt) servo_wheel(); }
else if (part == "robot") robot();
else if (part == "moving") tilted(tilt) { sensor_arm(); sensor(); }
else if (part == "check_robot")
    intersection() {
        front_and_rear() { bracket(); servo_body(servo_pos); tilted(tilt) { sensor_arm(); sensor(); servo_wheel(); } }
        robot(check_inset);
    }
else if (part == "check_bracket")
    intersection() { bracket(); union() { servo_body(1, check_inset); servo_body(-1, check_inset); servo_wheel(check_inset); } }
else if (part == "check_moving")
    intersection() {
        tilted(tilt) union() { sensor_arm(); sensor(); }
        union() { bracket(); servo_body(servo_pos, check_inset); }
    }
else if (part == "check_sensor") intersection() { sensor_arm(); sensor(check_inset); }
else assert(false, str("unknown part: ", part));
