# SO-101 手先用 Logitech C615 ホルダ

SO-101 フォロワーアームのグリッパに Logitech C615 を付け、指先を見下ろす映像を撮るためのホルダです。印刷部品はマウント 1 点とピン 2 本で、ねじは使いません。

C615 の形は Logitech の意匠・特許の図面 (USD665439、USD674427、US8475059) を公表の寸法に合わせて読んだ値です。奥行きは図面どうしで 2.5 % 食い違うため、その分をホルダの板ばねで吸収します。

![斜視図](output/preview.png)

![使用状態](output/usage.png)

## 構成

| ファイル | 個数 | 内容 |
| --- | ---: | --- |
| [output/mount.stl](output/mount.stl) | 1 | 帯・支柱・ホルダの一体部品。56.8 × 128.9 × 78.2 mm、約 48 g |
| [output/pin_a.stl](output/pin_a.stl) | 1 | カメラの頭を止めるピン (長さ 25.4 mm) |
| [output/pin_b.stl](output/pin_b.stl) | 1 | 畳んだクリップを止めるピン (長さ 62.4 mm) |

カメラはクリップを机置きの形に畳んだ C615 を使います。

## 仕様

- **グリッパへの固定:** 厚さ 3 mm の帯がグリッパ本体の固定爪側の端を囲みます。内面のひし形ピン 2 本が本体の M3 穴に、背面の板ばねの先の柱が本体の Ø10 穴に入り、帯がずれて外れるのを止めます。
- **カメラの保持:** カメラはホルダの可動爪側の端から幅方向に差し込み、ピン A・B を前から差して止めます。壁の板ばね 5 枚がカメラを壁とピンへ押し付け、クリップの 3 つの蝶番も開かないように受けます。
- **向き:** 光軸はグリッパの軸から 35° 傾き、レンズから 70 mm 先の指先を画面の中央付近に捉えます。映像は上下逆になるので、ソフトウェアで 180° 回します。
- **印刷:** どの部品も STL の向きのまま、サポートなしで印刷します。材料は PLA (Bambu Lab PLA Basic) です。

![各部の図](output/views.png)

![ピン](output/pins.png)

## 組み立て

1. C615 のクリップを机置きの形に畳み、頭の上面をグリッパ側、レンズを窓の側に向けて、ホルダの可動爪側の端から奥まで差し込みます。ケーブルは背面の切り欠きから出します。
2. ピン A と B を前の壁の穴から、先の返しが後ろの壁の外に掛かるまで差し込みます。
3. 帯を本来の位置より 2.5 mm 外側 (M3 穴の側) へずらしたまま、グリッパの固定爪側から可動爪の方向へ差し込みます。手首を -157° 付近まで回しておくと、途中で手首の部品に当たりません。
4. 奥まで入ったら帯を 2.5 mm 戻します。ひし形ピンが M3 穴に、背面の柱が Ø10 穴に入ります。

外すときは、背面の板ばねを外へ引いて柱を抜き、帯を 2.5 mm ずらしてから引き抜きます。

## 検証

[scripts/build.py](scripts/build.py) が形を作ったあとに次を確かめ、どれかが通らなければ止まります。結果は [output/validation.json](output/validation.json) にあります。

- **typedsolid の検査:** 帯の付け外しの経路、ピンとカメラの出し入れの経路、板ばねのひずみ、サポートなしで印刷できること
- **SO-101 との干渉:** SO-ARM100 の STEP と MuJoCo の mesh に対し、可動爪の全域 (-10°〜100°)、手首の回転・曲げの全域、帯の差し込み経路で当たらないこと (最小の隙間 2.9 mm)
- **カメラの保持:** どの向きにもカメラのがたは 0.61 mm 以内で、クリップの蝶番も開かないこと。奥行き +2.5 % の誤差があるカメラも入り、板ばねの押し付け力がカメラの重さ (138 g) を上回ること
- **荷重:** アームの加減速でカメラに掛かる加速度を最大 188 m/s² と見積もり、支柱・ホルダの根元・ピン・帯の断面の安全率が 2.0 以上であること
- **視野:** 指先と両方の爪の先端が対角画角 74° の画面に入り、ホルダに遮られないこと

実機への取り付け、ピンと板ばねの効き、ケーブルの取り回しは確かめていません。カメラのケーブルを手首へ導く部分はありません。

`build.py` と `render.py` は typedsolid (rev `df20763`) の開発環境で実行し、上流データの取得にネットワークを使います。保存した STL の照合は printables の環境で行います。

```sh
cd <typedsolid の checkout>
nix develop --command .venv/bin/python <printables>/so101-c615-wrist-mount/scripts/build.py
nix develop --command .venv/bin/python <printables>/so101-c615-wrist-mount/scripts/render.py
cd <printables>
nix develop --command .venv/bin/python so101-c615-wrist-mount/scripts/check.py
```

寸法は [src/params.py](src/params.py)、形は [src/model.py](src/model.py) にあります。

## 出典

- [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96) (commit `141aea7`、Apache License 2.0): `Wrist_Roll_Follower_SO101.step` と `so101_new_calib.xml` の mesh。上流のファイルは含めず、計測値だけを `src/params.py` に記録しています。取得するファイルと SHA-256 は [reference.toml](reference.toml) にあります。
- Logitech の意匠・特許 USD665439、USD674427、US8475059。読み取った数値だけを記録しています。
- [Logitech サポート: C615 の技術仕様](https://support.logi.com/hc/en-us/articles/360023305914) (対角画角 74°、138 g)、[C615 fact sheet](https://images10.newegg.com/Manufacturer-Brochure/Manufacturer_Brochure_26-104-469.pdf) (40.4 × 68.5 × 34.4 mm)。
- Feetech STS3215 の仕様書 ([ST-3215-C047](https://files.seeedstudio.com/products/Feetech/108090003_FEETECH_ST-3215-C047-Datasheet.pdf)、[STS3215-C001](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf)): トルクと速さ。
- Bambu Lab PLA Basic Technical Data Sheet V2.0: 引張強さと弾性率。
