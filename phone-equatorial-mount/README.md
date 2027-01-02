# M5Stack スマホ赤道儀

スマホの背面カメラを空へ向け、天体の動きに合わせて回す 2 軸の赤道儀です。極軸を M5Stack Unit RollerCAN Lite、赤緯軸を Unit Roller485 が、印刷したウォームギヤ (60:1) で回します。制御は CoreS3 と Module13.2 PwrCAN、Base DIN で行います。機械部品は印刷品とモータの付属のねじだけです。

モータと CoreS3 の形は M5Stack の公式 STL と寸法図から取っています (RollerCAN Lite の回転部は STL にないため寸法図から)。PwrCAN、スマホ、XT30 と HT3.96 のプラグ、電線の太さは外形の推定です。

![組立](preview.png)

![可動域](motion.png)

## 構成

| ファイル | 個数 | 内容 |
| --- | ---: | --- |
| [base.stl](base.stl) | 1 | 台座。緯度を合わせる支柱と CoreS3 の受け |
| [azimuth-plate.stl](azimuth-plate.stl) | 1 | 台座の下の回転板。方位の微動ねじの受け |
| [adjuster.stl](adjuster.stl) | 3 | 手回しの微動ねじ (緯度 1、方位 2) |
| [polar-head.stl](polar-head.stl) | 1 | 極軸の軸受と RollerCAN Lite の受け |
| [dec-head.stl](dec-head.stl) | 1 | 赤緯軸の軸受と Roller485 の受け |
| [arm.stl](arm.stl) | 1 | 極軸と赤緯軸をつなぐ腕。時角の目盛りと電線の溝付き |
| [hour-pointer.stl](hour-pointer.stl) | 1 | 時角の目盛りの指針 |
| [spindle.stl](spindle.stl) | 2 | 歯数 60 の歯車と軸 (両軸共通) |
| [worm-rollercan-lite.stl](worm-rollercan-lite.stl)、[worm-roller485.stl](worm-roller485.stl) | 各 1 | ウォーム |
| [motor-clamp.stl](motor-clamp.stl) | 2 | モータの押さえ板 |
| [cradle.stl](cradle.stl) | 1 | スマホの受け |
| [ledge.stl](ledge.stl) | 2 | スマホの両端の受け |
| [jaw-right.stl](jaw-right.stl)、[jaw-left.stl](jaw-left.stl) | 各 1 | スマホを左右から挟む爪 |
| [screw.stl](screw.stl)、[knob.stl](knob.stl) | 各 1 | 爪の締付ねじとつまみ |
| [bolt.stl](bolt.stl) | 10 | 印刷ボルト |

ほかに使うもの:

- M5Stack Unit RollerCAN Lite、Unit Roller485、CoreS3、Module13.2 PwrCAN、Base DIN
- モータ 2 台に付属の M3 皿ねじ・六角穴付きボルト・ナット
- AC アダプタ (DC 12 V、2 A、5.5 / 2.1 mm、センタープラス)、PwrCAN と Roller485 をつなぐ電線 4 本 (50 cm 程度)

## 仕様

| 項目 | 範囲 |
| --- | --- |
| 設置場所の緯度 | 北緯 24〜46° (微動ねじ 1 回転で 3.8°) |
| 方位の調整 | 左右 4° ずつ (微動ねじ 1 回転で 1.5°) |
| スマホ (ケース込み) | 幅 58〜86 mm、長さ 120〜170 mm、厚さ 6.5〜14 mm、300 g 以下 |
| 時角・赤緯 | 部品どうしは全周で当たらない。時角は電線のねじれの範囲 ±6 時で使う |
| 出力トルク | 両軸 0.64 N·m (必要トルクの 2.2 倍以上。12 V で公称の 75 % と仮定) |

- **駆動:** 両軸ともモジュール 1.25 のウォームギヤで、がたは 0.47° です。重さは直径 30 mm の印刷した軸が受け、モータはウォームを回すだけです。追尾中の極軸は 1 時間に約 15° 回ります。
- **スマホの固定:** 両端の受けと左右の爪の V 溝で囲み、つまみで締めます。
- **配線:** PwrCAN の DC ジャックから給電し、RollerCAN Lite へは付属の 10 cm の XT30 ケーブル、Roller485 へは HT3.96 端子どうしを電線でつなぎます。Roller485 の電線は極軸の軸の中心 (直径 10 mm の穴) を通るので、極軸を回しても巻き付かずにねじれるだけです (±6 時で 1 mm あたり 0.7°)。入力はモータの上限に合わせて 9〜16 V にします。
- **目盛り:** 緯度 (支柱)、方位 (回転板)、南北の矢印 (台座)、時角 (腕、1 時間ごと)、赤緯 (スマホの受け、10° ごと)、スマホの長さ (120〜170 mm) があります。時角 0 時・赤緯 0° の線は電源投入時の軸の基準にも使えます。
- **印刷:** STL の向きのまま、サポートなしで印刷します。造形面は最大 140 × 208 mm、高さ 161 mm です。材料は PLA か PETG です。

![配線と目盛り](guides.png)

![ウォームギヤ](drive.png)

![印刷部品](parts.png)

## 組み立て

1. ウォームを各モータの出力面に付属の皿ねじで留めます。Roller485 はカバーのねじを外してから留めます。
2. モータを受けに横から差し込み、押さえ板を皿ねじ 2 本で留めます。
3. 軸を歯車の側から差し込み、モータの回転部を手で回しながら歯車をかみ合わせます。
4. 時角の指針を極軸の受けに押し込み、極軸の軸に腕を、腕に赤緯軸の受けをボルトで留めます。
5. Roller485 の電線を、端子を付ける前に極軸の軸の下から通し、腕の溝の渡しの下をくぐらせて、赤緯軸の受けの留め具に通します。
6. 赤緯軸の軸にスマホの受けをボルトで留めます。
7. 爪と締付ねじをスマホの受けに組み、両端の受けをボルトで留めます。
8. 極軸の受けを台座の支柱の間に入れて印刷ボルトで軽く留め、台座を回転板に載せて微動ねじを当てます。
9. CoreS3 を台座に差し込み、配線します。外へ出るケーブルは台座の西側の留め具に通します。

使うときは、台座の矢印を北へ向けて目盛りで緯度を合わせ、極軸を回しながら撮った写真の回転の中心が天の北極に来るまで微動ねじで追い込み、印刷ボルトを締めます。太陽を撮るときは減光フィルタを付けます。

## 検証

[generate.py](generate.py) が部品を作るたびに [check.py](check.py) の検査を実行し、条件を満たさないと失敗します。結果は [validation.json](validation.json) にあります。

- 組み立てた状態の部品どうしの干渉 (緯度 24、35、46°)
- 時角と赤緯の全周で、回る部品が台座・CoreS3・床に当たらないこと
- ウォームギヤのかみ合いの隙間と、必要トルクに対する余裕 (2 倍未満で失敗)
- 重さによる向きの変化 (最大 0.20°) と、倒れ始める傾き (19.2°)
- 微動ねじの可動範囲の両端での干渉
- 極軸の軸を通る直径 4.5 mm の電線が部品に当たらないこと、XT30 の端子間の直線距離 (最大 79 mm)
- 目盛りの線と軸の角度が合うこと (tests)

[check_reference.py](check_reference.py) は、版を固定した公式 STL (RollerCAN Lite、Roller485、CoreS3 + Base DIN) を組立位置に置き、印刷部品に 0.1 mm を超えて入る点がないことを確かめます (結果は [reference.json](reference.json)、すべて 0 点)。取得に network が要るため、受けの形を変えたときに手元で実行します。

[tests](tests) は、検査が干渉やトルク不足を検出できることを確かめます。印刷と実機での動作、追尾の精度、XT30 ケーブルと電線の曲がり方は確かめていません。制御ソフトウェアは含みません。

```sh
nix develop --command .venv/bin/python phone-equatorial-mount/generate.py
nix develop --command .venv/bin/python phone-equatorial-mount/render.py
nix develop --command .venv/bin/python -m unittest discover -s phone-equatorial-mount/tests
nix develop --command .venv/bin/python phone-equatorial-mount/check_reference.py
```

## 出典

機器の寸法は M5Stack の公式資料によります。上流のファイルは含めず、計測値だけを [generate.py](generate.py) と [check.py](check.py) に記録しています。

- [m5stack/M5_Hardware](https://github.com/m5stack/M5_Hardware/tree/474c5e498428eec6858982a409cc14f008bc7fd8) (commit `474c5e4`、MIT License): RollerCAN Lite、Roller485、CoreS3 の STL
- 製品資料: [Unit RollerCAN Lite](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/unit/Unit_RollerCAN-Lite.pdf)、[Unit Roller485](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/unit/Unit_Roller485.pdf)、[Module13.2 PwrCAN](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/module/Module13.2-PwrCAN.pdf)、[CoreS3 の寸法図](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1322/CoreS3-model-size.pdf)
- スマホの寸法: [iPhone 17 Pro Max](https://support.apple.com/en-us/125091)、[iPhone SE](https://support.apple.com/en-us/112005)、[Galaxy S25 Ultra](https://www.samsung.com/my/smartphones/galaxy-s25-ultra/specs/)
