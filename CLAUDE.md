# CLAUDE.md

- 設計の追加や作り直しは [DESIGN_FLOW.md](DESIGN_FLOW.md) の手順に従う。相手部品の形状の根拠を集め、外形寸法を形として扱わず、印刷前に嵌合・取付・干渉を検査し、推定や簡略化は報告と README の冒頭に書く。
- 環境は Nix flake と `uv.lock` で固定している。手順は [README.md](README.md) の "Reproducing the outputs" を参照。
- 一時ファイルは `.work/` に置く。
