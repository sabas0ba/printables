# スマホ用ギターアンプ型ホーンスピーカー

スマホを画面を前に向けて天板のクレードルに立てると、下端のスピーカーの音が筐体内で 2 回折り返した指数ホーンを通って正面の格子から出る、電子部品のないスピーカーです。外形はギターアンプの形で 260 × 190 × 196 mm (背もたれを含む高さ 276 mm) です。

スマホの形は Apple の寸法図 5 機種 (iPhone 17、17 Pro Max、16 Pro、16、16e) から作り、ほかの機種とケース付きは直方体 5 通り (重さ 0.30 kg と仮定) で確かめています。

![斜視図](output/preview.png)

![使用状態](output/usage.png)

## 構成

| ファイル | 個数 | 寸法 (mm) | 内容 |
| --- | ---: | --- | --- |
| [tub.stl](output/tub.stl) | 1 | 260 × 190 × 192.5 | 外箱。正面の格子、下層のホーン、後方と下方の折り返し |
| [core.stl](output/core.stl) | 1 | 243.4 × 163.5 × 76.7 | 上下層の間を埋める中空の箱 |
| [deck.stl](output/deck.stl) | 1 | 243.4 × 163.7 × 12.5 | 上層のホーンの床と側壁、仕切り |
| [lid.stl](output/lid.stl) | 1 | 260 × 190 × 86 | 天板。クレードル (背もたれ、V 字の受け、喉の溝) とつまみ 6 個 |
| [spacer.stl](output/spacer.stl) | 4 | 14.3 × 15 × 2.9 | スマホの横に入れて幅を詰める板 |

ほかに M3 の六角穴付きボルト (ISO 4762) を M3 × 16 mm 4 本、M3 × 12 mm 12 本使います。印刷した下穴に直接ねじ込みます。

## 仕様

- **対象のスマホ:** 幅 70〜80 mm・長さ 146〜170 mm の縦長スマホ、厚さ 7〜12 mm (ケース込み)。幅が 80 mm 未満なら spacer を入れます (77 mm 超 1 枚、74 mm 超 2 枚、71 mm 超 3 枚、71 mm 以下 4 枚。iPhone 17 Pro Max は 1 枚、ほかの 4 機種は 3 枚)。
- **スマホの受け:** スマホは水平から 65° で背もたれに寄りかかり、下端が V 字の受けの前の面に当たって止まります。画面の下端 2.3〜9.6 mm はクレードルの縁に隠れます。立てたまま充電はできず (USB-C のプラグが V 字の受けに当たる)、画面の下端 7〜12 mm の帯は指で触れません。
- **ホーン:** 断面積が経路長に対して指数関数で広がります (広がり係数 9.0 /m)。喉 84 × 7 mm から、天板の下を後方へ進む上層、後壁沿いに下る縦の流路、core の下を前方へ進む下層を経て、正面の 238 × 97.7 mm の開口に至ります。経路長は 408.7 mm、格子は 24 列 × 6 段 (開口率 65 %) です。
- **音 (1 次元モデルの計算値):** 再生帯域の下限は約 290 Hz です。ホーンのない同面積の開口より、放射抵抗が 700 Hz〜5 kHz の平均で 10 dB (1 kHz で 14.8 dB) 大きくなります。
- **安定:** 画面の上端を指で押す力 (2.59 N) のどの向きでも倒れず (倒れ始めるのは 6.7 N 以上)。背もたれの応力が許容値 (引張強さの 1/2) に達する力は 81.9 N 以上です。
- **印刷:** STL の向きのまま (spacer は寝かせて)、サポートなしで印刷します。最大の部品は tub で、Bambu Lab A2L に載ります。材料は PLA、外周 2 周以上、充填 15 % 以上です。

![断面](output/sections.png)

![音響モデル](output/acoustics.png)

## 組み立て

![組み立て](output/views.png)

ねじはすべて上から、2.5 mm の六角レンチで締めます。

1. core を tub に上から入れます。
2. deck を core に載せ、M3 × 16 mm 4 本で留めます。
3. lid を tub のピン 2 本に合わせて載せ、M3 × 12 mm を 4 本で deck に、8 本で tub の縁に留めます。

使うときは、スマホの幅に合う枚数の spacer をクレードルの左右に入れ、スマホを画面を前にして背もたれに当てて下ろします。

![部品](output/parts.png)

## 検証

[scripts/build.py](scripts/build.py) が部品を作るたびに次を検査し、結果を [output/validation.json](output/validation.json) に書きます。

- typedsolid の検査 354 項目: 肉厚と張り出し、部品の干渉、分解の順序、16 本のねじの工具の通り道・下穴・掛かり (6 mm 以上)
- 流路に垂直な 16 断面の面積と指数則の差 (2.1 % 以内)
- 10 形状のスマホで、立てた位置の干渉、背もたれに沿った抜き差しと前へ 30° 傾けたときの重なり (すべて 0)、下端の開口がクレードルの中にあること
- 画面の上端を押したときの転倒と背もたれの曲げ応力 (2.59 N 未満で失敗)

音の値は [src/acoustics.py](src/acoustics.py) の 1 次元モデルによります。押す力 2.59 N は画面をなぞる指の力の測定値 (Asakawa ら 2017、[PubMed 28314216](https://pubmed.ncbi.nlm.nih.gov/28314216/)) の平均に標準偏差の 3 倍を足した値です。実際の音量と周波数特性、音漏れ、ねじとピンのはまり具合、spacer が立ったままでいること、画面を上へなぞったときにスマホが浮かないことは確かめていません。

部品の生成には [typedsolid](https://github.com/sabas0ba/typedsolid) の rev `b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8` とその開発環境を使います。

```sh
nix develop path:<typedsolid の checkout> --command <typedsolid の checkout>/.venv/bin/python phone-amp-speaker/scripts/build.py
```

[scripts/render.py](scripts/render.py) が画像を、[scripts/check.py](scripts/check.py) が保存済みの STL と validation.json の照合を行います (typedsolid は不要)。寸法は [src/params.py](src/params.py)、形状は [src/model.py](src/model.py) にあります。

License: [CC BY-SA 4.0](../LICENSE.md)。
