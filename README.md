# ToraNeko.Mk4

マイクロマウス（ハーフサイズ）ToraNeko の 4 代目（Mk4）の設計をまとめるリポジトリ。
ソフトウェア・回路・機構を、ここでまとめて管理する。

3 代目（Mk3）は [ToraNeko.Mk3](https://github.com/Tokoro0917/ToraNeko.Mk3) にある。Mk4 の検討は Mk3 のリポジトリで始め、2026-12-24 にここへ移した。

## 今どこまで決まっているか

- 全体を 1 枚で：[docs/overall-design.md](docs/overall-design.md)（形・回路・進める順。まずこれを読む）
- 何をやりたいか・何を決めたか：[docs/next-machine.md](docs/next-machine.md)（いちばん大きな設計メモ）
- 回路のまとめ・ピンの割り当て：[docs/mk4-circuit.md](docs/mk4-circuit.md)
  - マイコンは **STM32H562RGV6**（2026-12-23 に決めた）。モーターの電流は INA241A3 で測る
- 壁センサの試し基板 V1（作らないことにした。2026-12-24。回路の説明として残す）：[docs/mk4-test-board-v1.md](docs/mk4-test-board-v1.md)（基板のスケッチは [hardware/mk4/board_sketch/](hardware/mk4/board_sketch/)）
- 機体の形（3D）：[mechanical/mk4_full/](mechanical/mk4_full/README.md)（部品 1 つずつまで入った、いちばん新しいもの）、前の見本は [docs/mk4/mk4_concept.html](docs/mk4/mk4_concept.html)、CAD のスクリプトは `mechanical/mk4_*`

## ディレクトリ

```
.
├── docs/                    # 設計メモ（next-machine.md）・回路のまとめ・試し基板・3D の見本
├── hardware/
│   ├── kicad/               # KiCad のデータ（メイン基板の回路図と基板の図）
│   ├── mk4/                 # ピンの確かめ（check_pins.py）・基板のスケッチ（board_sketch/）
│   └── datasheets/          # 部品のデータシート
├── mechanical/
│   ├── mk4_board/           # メイン基板の外形・センサの置き方
│   ├── mk4_frame/           # 下フレーム
│   ├── mk4_drive/           # モーターマウント・ホイール・ギア
│   ├── mk4_fan/             # 吸引ファン
│   ├── mk4_solder_jig/      # エンコーダの基板を直角にはんだ付けする治具
│   ├── mk4_full/            # 機体まるごとの 3D（ブラウザで見るページと STEP）
│   ├── mk4_assembly/        # 全部を組んだ確かめ（重さ・重心・ぶつかり）
│   └── jigs/opv_solder_jig/ # レーザー（OPV322）をはんだ付けする治具
└── software/
    ├── main-controller/     # ファームウェア（STM32H562。Mk3 のものを 2026-12-26 に移した。実機ではまだ動かしていない）
    └── reference/           # 参考にするコード（KOGUMA）。編集しない
```

## Mk3 のリポジトリにあるもの

文書の中に、`hardware/kicad/TORANEKO.Mk3/`・`mechanical/exported/`・`mechanical/skirt_slider/` などの、このリポジトリにないパスが出てくる。
それらは **Mk3 のリポジトリ**のファイル（Mk3 の回路図・STEP など）。Mk3 のリポジトリで同じパスを見る。

## ライセンス

[MIT License](./LICENSE)
