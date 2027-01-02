# M5Stack スマホ赤道儀

スマホの背面カメラを空へ向け、天体の動きに合わせて回す 2 軸の赤道儀です。極軸を M5Stack Unit RollerCAN Lite、赤緯軸を Unit Roller485 が、印刷したウォームギヤ (60:1) で回します。制御は CoreS3 と Module13.2 PwrCAN、Base DIN で行います。機械部品は印刷品とモータの付属のねじだけです。

モータと CoreS3 の形は M5Stack の公式 STL と寸法図から取っています (RollerCAN Lite の回転部は STL にないため寸法図から)。PwrCAN、スマホ、XT30 と HT3.96 のプラグ、電線の太さは外形の推定です。

![組立](preview.png)

![可動域](motion.png)

## 構成

| ファイル | 個数 | 内容 |
| --- | ---: | --- |
| [base.stl](base.stl) | 1 | 台座。緯度を合わせる支柱と方位の突起 |
| [azimuth-plate.stl](azimuth-plate.stl) | 1 | 台座の下の回転板。方位の微動ねじの受け |
| [adjuster.stl](adjuster.stl) | 3 | 手回しの微動ねじ (緯度 1、方位 2) |
| [core-stand.stl](core-stand.stl)、[core-holder.stl](core-holder.stl) | 各 1 | CoreS3 の受けの脚と受け |
| [polar-head.stl](polar-head.stl)、[dec-head.stl](dec-head.stl) | 各 1 | 極軸・赤緯軸の V 溝の軸受 |
| [bearing-cap.stl](bearing-cap.stl) | 2 | 軸の押さえ。時角の指針と赤緯の指標付き |
| [spindle.stl](spindle.stl) | 2 | 歯数 60 の歯車と軸 |
| [carrier-rollercan-lite.stl](carrier-rollercan-lite.stl)、[carrier-roller485.stl](carrier-roller485.stl) | 各 1 | ウォームとモータを載せる台 |
| [coupler-rollercan-lite.stl](coupler-rollercan-lite.stl)、[coupler-roller485.stl](coupler-roller485.stl) | 各 1 | モータの出力面とウォームをつなぐ継手 |
| [worm.stl](worm.stl) | 2 | ウォーム (両軸共通) |
| [bushing.stl](bushing.stl) | 2 | 台の位置を決める偏心ブッシュ |
| [motor-clamp.stl](motor-clamp.stl) | 2 | モータの押さえ板 |
| [arm.stl](arm.stl) | 1 | 極軸と赤緯軸をつなぐ腕。時角の目盛りと電線の溝 |
| [cradle.stl](cradle.stl) | 1 | スマホの受け |
| [ledge.stl](ledge.stl) | 2 | スマホの両端の受け |
| [jaw-right.stl](jaw-right.stl)、[jaw-left.stl](jaw-left.stl) | 各 1 | スマホを左右から挟む爪 |
| [screw.stl](screw.stl)、[knob.stl](knob.stl) | 各 1 | 爪を動かすねじとつまみ |
| [bolt.stl](bolt.stl) | 28 | 印刷ボルト |

ほかに使うもの:

- M5Stack Unit RollerCAN Lite、Unit Roller485、CoreS3、Module13.2 PwrCAN、Base DIN
- モータ 2 台に付属の M3 皿ねじ 12 本、M3 六角穴付きボルト 8 本、M3 ナット 12 個
- AC アダプタ (DC 12 V、2 A、5.5 / 2.1 mm、センタープラス)、PwrCAN と Roller485 をつなぐ電線 4 本 (60 cm 程度、束ねて太さ 8 mm 以下)
- 工具: 2 mm と 2.5 mm (軸長 60 mm 以上) の六角ドライバー、13 mm のレンチか硬貨、樹脂用グリス、厚さ 0.1 mm 程度の紙、結束バンド 2 本

## 仕様

| 項目 | 範囲 |
| --- | --- |
| 設置場所の緯度 | 北緯 24〜46° (微動ねじ 1 回転で 3.8°) |
| 方位の調整 | 左右 4° ずつ (微動ねじ 1 回転で 1.5°) |
| スマホ (ケース込み) | 幅 58〜86 mm、長さ 120〜170 mm、厚さ 6.5〜14 mm、300 g 以下 |
| 時角・赤緯 | 部品どうしは全周で当たらない。時角は電線のねじれの範囲 ±6 時で使う |
| 出力トルク | 両軸 0.64 N·m (必要トルクの 2.1 倍以上。12 V で公称の 75 % と仮定) |

- **駆動:** 両軸ともモジュール 1.25 のウォームギヤで、がたは 0.47° です。ウォームとモータは 1 つの台に載り、偏心ブッシュを回して台ごと歯車へ ±0.8 mm 寄せ、かみ合いを合わせます。ウォームは両端の軸受とつばで支え、モータには継手を通して回す力だけが掛かります。
- **軸受:** 直径 30 mm の印刷した軸を V 溝に載せ、押さえの印刷ボルトで印刷の寸法差によるがたを詰めます。
- **スマホの固定:** 両端の受けと左右の爪の V 溝で囲み、つまみで締めます。
- **配線:** PwrCAN の DC ジャックから給電し、RollerCAN Lite へは付属の 10 cm の XT30 ケーブル、Roller485 へは HT3.96 端子どうしを電線でつなぎます。Roller485 の電線は極軸の軸の中心 (直径 11 mm の穴) を通るので、極軸を回しても巻き付かずにねじれるだけです (±6 時で 1 mm あたり 0.7°)。CoreS3 の受けは南北 ±10 mm、上下 ±9 mm 動くので、XT30 ケーブルの長さに合わせられます。入力はモータの上限に合わせて 9〜16 V にします。
- **目盛り:** 緯度 (支柱)、方位 (回転板)、南北の矢印 (台座)、時角 (腕、1 時間ごと)、赤緯 (スマホの受け、10° ごと)、スマホの長さ (120〜170 mm) があります。時角 0 時・赤緯 0° の線は電源投入時の軸の基準にも使えます。
- **印刷:** STL の向きのまま、サポートなしで印刷します。造形面は最大 144 × 208 mm、高さ 161 mm です。材料は PLA か PETG です。

![駆動部](drive.png)

![配線と目盛り](guides.png)

![印刷部品](parts.png)

## 組み立て

![組み立て手順](steps.png)

図は手順 1〜5 を極軸側で示しています。赤緯側も同じ順です。

1. 継手を各モータの出力面に付属の皿ねじで留めます。Roller485 はカバーのねじを外し、カバーの上から留めます。
2. ウォームを台の軸受に置き、モータを後ろから差し込んで押さえ板で留めます。
3. 台を軸受 (極軸は `polar-head`、赤緯は `dec-head`) に印刷ボルトで仮留めし、台の後ろに偏心ブッシュを置きます。
4. 軸を歯車をかみ合わせながら V 溝に載せ、押さえを載せて印刷ボルト 4 本を対角に締め、軸が軽く回る位置で止めます。
5. 歯車とウォームの間に紙を挟み、偏心ブッシュを回して台を寄せてから、台とブッシュのボルトを締めます。
6. 腕を赤緯の軸受の底に、次に極軸の軸の先端に留めます。Roller485 の電線は、端子を付ける前に極軸の軸の下から通し、腕の溝を通して赤緯の台に結束バンドで留めます。
7. 爪、ねじ、つまみをスマホの受けに組み、両端の受けを留めて、受けを赤緯の軸に留めます。
8. CoreS3 の受けを台座に組み、台座を回転板に載せて方位の微動ねじを当てます。
9. 極軸の軸受を支柱の間に入れて印刷ボルトで軽く留め、緯度の微動ねじを当てます。
10. Base DIN、PwrCAN、CoreS3 を重ねて受けに入れ、配線し、XT30 ケーブルに合わせて受けの位置を決めます。

使うときは、台座の矢印を北へ向けて目盛りで緯度を合わせ、極軸を回しながら撮った写真の回転の中心が天の北極に来るまで微動ねじで追い込み、印刷ボルトを締めます。太陽を撮るときは減光フィルタを付けます。

## 検証

[generate.py](generate.py) が部品を作るたびに [check.py](check.py) の検査を実行し、条件を満たさないと失敗します。結果は [validation.json](validation.json) にあります。

- [typedsolid](https://github.com/sabas0ba/typedsolid) の組立モデル (両軸の駆動部、腕、CoreS3 の受け) で、締結、工具の通り道、分解の順序、受けの可動域
- 組み立てた状態の部品どうしの干渉 (緯度 24、35、46° と、CoreS3 の受けの可動範囲の四隅)
- 時角と赤緯の全周で、回る部品がほかの部品に当たらないこと (最小の隙間: 回る部品と台座の支柱・CoreS3 の間 2.0 mm、極軸の駆動部と腕の間 0.2 mm、スマホの受けと赤緯軸の軸受の間 0.2 mm)
- ウォームギヤのかみ合いの隙間と、必要トルクに対する余裕 (2 倍未満で失敗)
- 重さによる向きの変化 (最大 0.19°) と、倒れ始める傾き (16.3°)
- 極軸の軸を通る直径 8 mm の電線が部品に当たらないこと、CoreS3 の出し入れとプラグの空間
- 完成した STL の支えのない部分 (最大 27 mm³)

[tests](tests) は、検査が不具合を検出できることと、目盛りの線が軸の角度と合うことを確かめます。[check_reference.py](check_reference.py) は、版を固定した公式 STL (RollerCAN Lite、Roller485、CoreS3 + Base DIN) を組立位置に置き、印刷部品に 0.1 mm を超えて入る点がないことを確かめます (結果は [reference.json](reference.json)、すべて 0 点)。

制御ソフトウェアは含みません。

部品の生成には [typedsolid](https://github.com/sabas0ba/typedsolid) の commit `b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8` とその開発環境を使います。リポジトリのルートで次を実行します。

```sh
nix develop path:<typedsolid の checkout> --command sh -c '
  python=<typedsolid の checkout>/.venv/bin/python
  $python phone-equatorial-mount/generate.py
  $python phone-equatorial-mount/render.py
  $python phone-equatorial-mount/guide.py
  $python -m unittest discover -s phone-equatorial-mount/tests'
```

公式 STL との照合は同じ環境で `check_reference.py` を実行します。保存済みの STL と `validation.json` の照合だけなら、このリポジトリの環境で次を実行します。

```sh
nix develop --command .venv/bin/python phone-equatorial-mount/verify.py
```

## 出典

機器の寸法は M5Stack の公式資料によります。上流のファイルは含めず、計測値だけを [generate.py](generate.py) と [check.py](check.py) に記録しています。

- [m5stack/M5_Hardware](https://github.com/m5stack/M5_Hardware/tree/474c5e498428eec6858982a409cc14f008bc7fd8) (commit `474c5e4`、MIT License): RollerCAN Lite、Roller485、CoreS3 の STL
- 製品資料: [Unit RollerCAN Lite](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/unit/Unit_RollerCAN-Lite.pdf)、[Unit Roller485](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/unit/Unit_Roller485.pdf)、[Module13.2 PwrCAN](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/module/Module13.2-PwrCAN.pdf)、[CoreS3 の寸法図](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1322/CoreS3-model-size.pdf)
- スマホの寸法: [iPhone 17 Pro Max](https://support.apple.com/en-us/125091)、[iPhone SE](https://support.apple.com/en-us/112005)、[Galaxy S25 Ultra](https://www.samsung.com/my/smartphones/galaxy-s25-ultra/specs/)
