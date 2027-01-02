# BALA2 Fire ToF センサ 2 個用チルトマウント

M5Stack BALA2 Fire の前後の LEGO アームに、M5Stack Unit Mini ToF-90° (VL53L0X) を 1 個ずつ付け、Servo Kit 180° のサーボで上下に ±90° 首を振らせる部品です。固定は LEGO Technic 互換のピンだけで、ねじと接着剤は使いません。前後のユニットは同じ部品です。

Grove ケーブルの経路はまだ設計していません。この版ではケーブルを首振りに追従させられません。BALA2 のアーム穴の位置と車輪径は公式写真から読んだ推定値です。

![組立プレビュー](output/preview.png)

## 構成

どの部品も図の向きのまま、サポートなし、充填 100% で印刷します。

| ファイル | 個数 | 内容 |
| --- | ---: | --- |
| [bracket.stl](output/bracket.stl) | 2 | アームとサーボ金具をつなぐ台座 (厚さ 8 mm)。ケーブルを留めるフィン付き |
| [servo_holder.stl](output/servo_holder.stl) | 2 | サーボ本体を抱える金具。キット付属の金具 A・B と同じ外形と耳の穴で、代わりに付属の金具も使える |
| [sensor_arm.stl](output/sensor_arm.stl) | 2 | サーボホイールとセンサをつなぐ腕 |
| [pin.stl](output/pin.stl) | 18 | 割りピン (1 ユニット 9 本)。LEGO Technic の摩擦ピンでも代わりになる |
| [coupon.stl](output/coupon.stl) | 任意 | ピン穴径の試験片 (4.8 / 4.9 / 5.0 / 5.1 mm) |

ほかに使うもの: Servo Kit 180° 1 セット (サーボ、Servo Axle、Servo Wheel 24mm を 2 個ずつ)、Unit Mini ToF-90° 2 個、結束バンド 4 本 (幅 2.5 mm、厚さ 1.2 mm 以下)。

![印刷部品](output/parts.png)

## 仕様

- **配置:** チルト軸は車軸から前後に 45 mm、床から 36.6 mm。受光窓の中心はチルト軸の高さで、機体の左右中央を向きます。ユニットの幅は 60.3 mm です。
- **首振り:** サーボの ±90° にスプラインの合わせずれを足した ±100° で、部品・サーボ・BALA2 と干渉しません (最小隙間 前側 1.04 mm、後側 1.25 mm)。チルト -20°・0°・+30° で、センサの視野 25° を何も遮りません。
- **下向きの限界:** 車体を立てたまま下へ向けると、前側は -26° で腕が床に当たるので、下向きの指令はこれより浅くします。車体が前後に傾くと、床に触れる傾きは次のように変わります。

| チルト角 | 前側 (前へ傾けたとき) | 後側 (後ろへ傾けたとき) |
| --- | --- | --- |
| 0° | 13.5° | 17.6° |
| -8° | 9.3° | 13.1° |
| -16° | 5.2° | 8.7° |
| -24° | 1.2° | 4.4° |

- **荷重:** 下向き 3 g で、腕の応力 0.66 MPa (許容 17.5 MPa)、サーボのトルクは停動トルクの 9 %、アームのピン 1 本の引き抜き 0.98 N 以下です。
- **質量:** 1 ユニットの印刷部品 28.8 g、センサとサーボを足して 39.5 g (ピン、ホイール、ケーブルを除く)。前後で同じなので、重心は前後に偏りません。
- **配線:** サーボケーブルは台座のフィンに沿わせて根元で留めます。2 個のセンサは同じ I2C アドレス (0x29) なので、I2C ハブか別のバスが要ります。

## 組み立て

1 ユニットの手順です。手順ごとの部品の位置は [組み立て手順](assembly.toml) のページで 3D で見られます。

1. bracket をアームの外面に当て、アームの右 (+x) 側の列の 3 段の穴にピン 3 本で留めます。
2. サーボを軸側を上にして servo_holder に前から押し込み、結束バンド 1 本で締めます。servo_holder を bracket にピン 2 本で留めます。サーボ軸はロボットの左へ向け、軸がアーム中段の穴と同じ高さになる 2 穴を使います。
3. サーボを中立 (90°) にし、Servo Axle と Servo Wheel 24mm を付けて、sensor_arm のハブをホイールにピン 2 本で留めます。棚が水平前方を向く穴を選びます。
4. 棚にピン 2 本を差し、センサを受光窓を前、M5 の刻印を下にして押し込みます。
5. サーボケーブルを +x へ曲げ、フィンの +x 面に沿わせて根元の溝で留めます。
6. 後側は前側を前後に反転して付けます。センサは上下逆さになり、同じ角度の指令で前側と逆に上下します。

最初に coupon と pin を印刷してピンの入り具合を確かめ、合う穴径を `src/params.py` の `PIN_D` (初期値 4.9 mm) に設定して再生成します。

## 検証

[scripts/build.py](scripts/build.py) が前後のユニットと金具の位置 2 通りの 4 組を検査し、結果を [output/validation.json](output/validation.json) と [output/loads.json](output/loads.json) に書きます。

- typedsolid の検査 (格子 0.2 mm): 最小肉厚、サポートなしの造形、部品どうしと相手部品 (サーボ、ケーブルの通り道、BALA2) の干渉、首振り
- ±100° を 1° 刻みで回して、可動部と固定側の距離が 1 mm 以上あること
- チルト 3 通りで視野を遮らないこと、床に当たる角度と傾き
- ピンのがた (チルトで片側 1.07°) を足しても首振りが検査範囲に収まること
- 3 g の荷重での腕の線形弾性解析 (応力は収束、たわみ 0.035 mm は格子で収束を確かめられず)、サーボのトルク、ピンの引き抜き

印刷と組み立て、ピンの保持力、BALA2 の推定寸法、走行中の揺れの大きさ、Grove ケーブルの経路は確かめていません。

部品は [typedsolid](https://github.com/sabas0ba/typedsolid) の rev `b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8`、ピンと試験片は OpenSCAD 2021.01 で作ります。

```sh
nix build --no-link --print-out-paths \
  'git+https://github.com/NixOS/nixpkgs?rev=597283ad8aa0b331c788e97c4c262d58877074ef&shallow=1#openscad'
# 出力されたストアパスの bin を PATH に加えてから
nix develop path:<typedsolid の checkout> --command <typedsolid の checkout>/.venv/bin/python bala2-tof-mount/scripts/build.py
```

[scripts/render.py](scripts/render.py) が画像を、[scripts/check.py](scripts/check.py) が保存済みの STL と validation.json の照合を行います (typedsolid と OpenSCAD は不要)。

## 出典

- [Unit Mini ToF-90°](https://docs.m5stack.com/en/unit/Unit_Mini_ToF-90): 外形 24 × 24 × 8 mm、1.7 g、視野 25°、I2C 0x29、寸法図
- [M5Stack/M5_Hardware](https://github.com/m5stack/M5_Hardware): センサ (U196) と Servo Kit の金具 A の公式 STL
- M5Stack 公式ドキュメントの Servo Kit 180° 寸法図: 金具、サーボ軸、ホイールの寸法
- [SG90 Servo](https://docs.m5stack.com/en/accessory/SG90_Servo): 本体 23.0 × 12.2 × 29.0 mm、9 g、1.6 kg·cm (4.8 V)
- M5Stack 公式ドキュメントと製品写真: BALA2 Fire の外形と質量、アーム穴の位置
- Bambu Lab PLA Basic の技術データシート: ヤング率、引張強さ

[CC BY-SA 4.0](../LICENSE.md) / Copyright © 2026 sabas0ba.
