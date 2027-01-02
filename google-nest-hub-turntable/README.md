# Google Nest Hub ターンテーブル

Google Nest Hub (7 インチ、第 2 世代) を載せて左右に向きを変えるターンテーブルです。印刷部品は台座と回転板の 2 点で、本体を手で回すと回転板が一緒に回り、中央から左右それぞれ 176° まで回ります。電源ケーブルは回転の中心を通るので、回しても巻き付きません。

本体の底面の形と寸法 (長円、幅 115〜127 mm、奥行き 64〜70 mm)、電源ジャックとプラグの位置は公式資料になく、第 2 世代を載せた写真から見積もっています。画面の端を軽く叩くと回転板が回ることがあります (組 B は叩く程度では回らない境目)。

![35° 回した状態](output/preview.png)

## 構成

台座を新しく印刷する組 A と、[PR #21](https://github.com/sabas0ba/printables/pull/21) の印刷済みの台座に回転板だけを足す組 B があります。

| ファイル | 組 | 寸法 (mm) | 内容 |
| --- | --- | --- | --- |
| [base.stl](output/base.stl) | A | 200 × 200 × 18 | 台座 |
| [platter.stl](output/platter.stl) | A | 176 × 184 × 35 | 回転板 |
| [old-base.stl](output/old-base.stl) | B | 160 × 160 × 17.5 | PR #21 の台座 (同じファイル) |
| [platter-old-base.stl](output/platter-old-base.stl) | B | 137 × 147 × 50.5 | 組 B の回転板 |

購入部品と締結はありません。

![上面と下面](output/views.png)

## 仕様

- **回転:** 回転板は台座の平らなすべり面に載り、中空の軸 (外径 30 mm、内径 22 mm) で芯を出します。すべり面の外は 1 mm 空いていて、傾くと外周が台座に当たって止まります。組 A は回転板のタブが台座の柱に、組 B は回転板の歯が台座の突起に当たり、左右 176° で止まります。
- **本体の受け:** 受け皿の前後の壁は斜面 (組 A 50°、組 B 60°)、左右の壁は垂直です。本体の底面は前後の斜面に載って中心に寄り、受け皿の中で本体だけを回そうとすると斜面を登るので、回転板が一緒に回ります。登るのに要するトルクは、すべり面の摩擦トルクの 2.37 倍以上 (組 B 2.28 倍以上) です。
- **ケーブル:** プラグは受け皿の後側の壁の開口から後ろの床へ出し、ケーブルを溝 (幅 6 mm) から中心の穴、軸の中、台座の下面の溝 (幅 7 mm) へ通して後方へ出します。穴と台座の中の曲げは半径 16 mm (外径 4 mm のケーブルの 4 倍) 以上で、回しても経路の長さは変わりません。ケーブル外径 4 mm、プラグ外径 14 mm・長さ 15〜25 mm までを想定しています。
- **印刷:** どの部品も平らな下面を下にして、サポートなしで印刷します。材料は PLA です。

![断面](output/sections.png)

## 組み立て

1. 電源ケーブルの本体側のプラグを、台座の下から中心の軸の穴に通し、回転板の中心の穴にも下から通します。
2. 回転板を台座の軸にかぶせて載せます。組 A はタブを台座の柱の反対側に、組 B は歯を台座の突起の反対側 (後側) に向けます。
3. ケーブルを回転板の上面の溝と台座の下面の溝に押し込みます。
4. 本体の画面を組 A はタブの側、組 B は前側の壁の切り欠きの側に向けて受け皿に置き、プラグを後側の開口からジャックに挿します。プラグの先のケーブルは床の上で自然な弧で回り込ませます。

回転板は持ち上げれば外れます。

組 B:

![組 B、35° 回した状態](output/preview-old-base.png)

## 検証

[scripts/build.py](scripts/build.py) が組 A と組 B のそれぞれで次を検査し、満たさないと停止します。結果は [output/validation.json](output/validation.json) にあります。

- typedsolid の検査: 13 通りの底面の位置で、最小肉厚、サポートなしの造形、部品どうしと相手部品 (底面、本体の外形、ジャックが中心から右へ 20〜40 mm のプラグの通り道、ケーブル) の干渉、組み立ての経路、-176〜176° の回転で干渉がないこと
- 底面が前後の斜面の両方に載ること、回すと 1° あたり組 A 0.47 mm 以上、組 B 0.67 mm 以上持ち上がり、回転に要するトルクが摩擦トルクの 2 倍以上あること
- 回転中の台座との隙間 (0.5 mm 以上) と、ストッパの角度 (左右 176° 以上)
- ケーブルが曲げ半径 16 mm 以上で通り、回転中に部品から 0.5 mm 以上離れること、プラグの先から溝までの回り込みに曲げ半径 16 mm 以上の経路があること (156 通り)
- 本体の重さによる回転板の曲げ応力とたわみ
- 組 B の台座の STL が PR #21 のものと同じで、検査用のモデルが STL と 0.001 mm 以内で一致すること

台座が机の上で滑るか (摩擦係数 0.3 の仮定で組 A 2.68 倍、組 B 1.38 倍の余裕)、押したときの転倒、176° 回したときのケーブルのねじれ (軸の中だけにねじれが集まると 1 m あたり組 A 3501°) は計算して記録だけしています。印刷と組み立て、底面の寸法、回り込んだケーブルの実際の形とねじれへの耐久は確かめていません。

部品の生成には [typedsolid](https://github.com/sabas0ba/typedsolid) の rev `b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8` とその開発環境を使います。

```sh
nix develop path:<typedsolid の checkout> --command <typedsolid の checkout>/.venv/bin/python google-nest-hub-turntable/scripts/build.py
```

[scripts/render.py](scripts/render.py) が画像を、[scripts/check.py](scripts/check.py) が保存済みの STL と validation.json の照合を行います (typedsolid は不要)。

## 出典

- [Google Nest Hub (第 2 世代) の仕様](https://store.google.com/product/nest_hub_2nd_gen_specs): 本体の外形、558 g、電源ケーブル 1.5 m
- [A closer look at the new Nest Hub's design details](https://blog.google/products-and-platforms/devices/google-nest/a-closer-look-at-the-new-nest-hubs-design-details/): 第 2 世代の写真
- [HD 516 S2 / DIN VDE 0298-300 の最小曲げ半径の表 (Nexans)](https://nexans.fr/.rest/eservice/dam/v1/file/223982/RADIUS%20CURVES%20%20FOR%20%20FLEXIBLE%20%20RUBBER%20CABLES%20%20table%20HD516.pdf): ケーブルの曲げ半径
- [指先の力の計測 (PubMed 28314216)](https://www.pubmed.gov/28314216/): 画面を触る力
- [Bambu Lab A2L の造形範囲](https://blog.bambulab.com/bambu-lab-a2l-creative-playground-extra-large)

License: [CC BY-SA 4.0](../LICENSE.md)。本 design は独立した accessory であり、Google の公式製品ではありません。Google と Google Nest は Google LLC の商標であり、対応機種を示す目的でのみ使用しています。
