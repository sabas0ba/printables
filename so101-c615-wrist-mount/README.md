# SO-101 手先用 Logitech C615 ホルダ

SO-101 フォロワーアームのグリッパに Logitech C615 を付け、指先を見下ろす映像を撮るためのホルダです。印刷部品 1 点で、ねじは使いません。

C615 の形は製品写真の輪郭を公表の幅 68.5 mm に合わせて取り、畳んだクリップの形と位置は写真と外形寸法から推定しています。

![斜視図](preview.png)

![使用状態](usage.png)

## 構成

| ファイル | 個数 | 内容 |
| --- | ---: | --- |
| [mount.stl](mount.stl) | 1 | バンドとスリーブの一体部品。131.6 × 59.3 × 73.0 mm、約 34 g |

カメラはクリップを畳んだ C615 を使います。

## 仕様

- **グリッパへの固定:** 厚さ 3 mm のバンドがグリッパ本体の固定爪側の端を囲み、内面の直径 3.0 mm のピン 2 本が本体の M3 穴に入って止まります。
- **カメラの保持:** カメラはスリーブに後ろから差し込み、前枠とツメの間で止まります。ツメは床の板ばねの先にあり、畳んだクリップの後端に掛かってクリップが開くのも防ぎます。
- **向き:** 光軸はグリッパの軸から 35° 傾き、レンズから 70 mm 先の指先を画面の中央付近に捉えます。映像は上下逆になるので、ソフトウェアで 180° 回します。
- **印刷:** STL の向きのまま、固定爪側の端を造形面に置いてサポートなしで印刷します。材料は PLA か PETG です。

![各部の図](views.png)

## 組み立て

1. C615 のクリップを畳み、頭の上端をグリッパ側に向けて、スリーブの後ろから奥まで差し込みます。ケーブルは上側の開口から出します。
2. バンドをグリッパの固定爪側から可動爪の方向へ差し込みます。ピンが M3 穴に入ると止まります。手首を -157° 付近まで回しておくと、差し込む途中で手首の部品に当たりません。

外すときは、ピンのある腕を外へ引いてピンを抜き、逆向きに引き抜きます。

## 検証

[check.py](check.py) が SO-ARM100 の上流データ (STEP と MuJoCo の mesh) とカメラのモデルに対して次を確かめ、結果を [validation.json](validation.json) に書きます。

- 取付穴と外面の位置が STEP と一致する
- 可動爪の全域 (-10°〜100°) と手首の回転・曲げの全域で、ホルダとカメラがアームに当たらない (最小の隙間 3.7 mm)
- バンドをグリッパへ、カメラをスリーブへ差し込む経路で当たらず、差し込んだカメラはツメで後ろに抜けない
- 指先と両方の爪の先端が対角画角 74° の画面に入り、ホルダに遮られない

実機への取り付け、ピンとツメの保持力、ケーブルの取り回しは確かめていません。

再生成と検査は、リポジトリの [README](../README.md) の手順のほか、この設計だけなら次で行います。`check.py` は上流データの取得にネットワークを使います。

```sh
nix develop --command .venv/bin/python so101-c615-wrist-mount/generate.py
nix develop --command .venv/bin/python so101-c615-wrist-mount/render.py
nix develop --command .venv/bin/python so101-c615-wrist-mount/check.py
```

## 出典

- [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96) (commit `141aea7`、Apache License 2.0): `Wrist_Roll_Follower_SO101.step` と `so101_new_calib.xml` の mesh。上流のファイルは含めず、計測値だけを [generate.py](generate.py) に記録しています。取得するファイルと SHA-256 は [reference.toml](reference.toml) にあります。
- Logitech C615 の製品写真 (正面と側面、[B&H Photo Video の製品ページ](https://www.bhphotovideo.com/c/product/1021620-REG/logitech_c615_webcam.html))。輪郭の数値だけを記録しています。
- [Logitech サポート: C615 の技術仕様](https://support.logi.com/hc/en-us/articles/360023305914) (対角画角 74°)、[C615 fact sheet](https://images10.newegg.com/Manufacturer-Brochure/Manufacturer_Brochure_26-104-469.pdf) (40.4 × 68.5 × 34.4 mm)。
