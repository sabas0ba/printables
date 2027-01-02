// BALA2 Fire 用チルト付き ToF マウントの割りピンとピン穴の試験片。
//
// typedsolid は円錐を扱わないため、ピン (先端の面取りと山) と試験片だけを OpenSCAD で作る。
// 他の部品は model.py にある。下の「相手の寸法」は params.py の値の写しで、build.py が一致を確かめる。
//
// part の値 (単位 mm):
//   pin      部品どうしを留める割りピン。印刷姿勢 (平面を下) で出力する
//   asm_pin  組み立て手順ページ用。軸を x、つばの中央を原点に置く
//   coupon   ピン穴径の試験片
part = "pin";
$fn = 64;
eps = 0.01;

// ---- 相手の寸法 (params.py の写し) ----
cb_d   = 6.4;     // CB_D: ピンのつば用ざぐり
cb_h   = 0.8;     // CB_H
br_t   = 8;       // BR_T: 台座の厚さ
hub_t  = 8;       // HUB_T: センサ腕のハブ厚
boss_d = 8;       // BOSS_D: センサ固定ピンの穴の深さ
hd_ear_y = 8;     // HD_EAR_Y: 金具の耳の奥行き

// ---- 割りピン ----
// 中央のつばの両側に軸。つばは相手側部品のざぐりに入る。
// 横倒しで印刷し、上下を平らに落とす。先端の割りが印刷面内でたわみ、山が穴の内面を押す。
pin_half    = 7.1;    // つばの面から先端まで
pin_d_shaft = 4.8;    // 軸径
pin_ridge_d = 5.1;    // 先端寄りの山の径
pin_ridge_w = 1.2;    // 山の幅
pin_ridge_at = 1.6;   // 先端から山の中心まで
pin_tip_ch  = 0.5;    // 先端の面取り
pin_collar_d = 6.0;   // つばの径
pin_collar_t = 0.7;   // つばの厚さ
pin_flat    = 3.4;    // 上下の平面の間隔 (印刷時の高さ)。軸の縁の張り出しを 45° 以内にする
pin_slot    = [1.0, 5.0];  // 割りの幅と先端からの深さ
coupon_d    = [4.8, 4.9, 5.0, 5.1];

assert(pin_collar_t <= cb_h && pin_collar_d < cb_d, "pin collar larger than the counterbore");
assert(pin_collar_t + pin_half <= min(br_t, hub_t, boss_d, hd_ear_y), "pin longer than the printed hole");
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

// x 方向が軸、原点がつばの中央。印刷姿勢 (平面を下) で出力する。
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

if (part == "pin") pin();
else if (part == "asm_pin") translate([0, 0, -pin_flat / 2]) pin();
else if (part == "coupon") coupon();
else assert(false, str("unknown part: ", part));
