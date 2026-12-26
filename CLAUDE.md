# ToraNeko.Mk4 — Claude 向けの作業ルール

マイクロマウス（ハーフサイズ）ToraNeko.Mk4 のリポジトリ。概要は [README.md](README.md)、設計の決めごとは [docs/next-machine.md](docs/next-machine.md)、回路は [docs/mk4-circuit.md](docs/mk4-circuit.md) を参照。
3 代目（Mk3）は別のリポジトリ（Tokoro0917/ToraNeko.Mk3）。文書に出てくる `hardware/kicad/TORANEKO.Mk3/` などは、そちらのファイル。

## コードの書き方（最優先のルール）

コードを読むのは作者本人で、プログラミングは得意ではない。**作者が自分で読んで理解し、直せること**を何より優先する。短さ・賢さ・汎用性よりも、素直で読みやすい書き方を選ぶ。ファームウェアだけでなく、CAD や計算の Python も同じ。

- **素直に書く**。同じ処理が数行並ぶくらいなら、ループや表にまとめるより並べて書いたほうがよい（KOGUMA のコードくらいの書き方が基準）
- **避ける書き方**。使わずに書けるなら使わない。どうしても必要なら、何をしているかをコメントで説明する
  - ビット演算（`<<`、`>>`、`&`、`|` によるフラグ操作）
  - 三項演算子（`a ? b : c`）→ `if` で書く
  - `%` による巻き戻し（リングバッファの添字など）→ `if (i >= N) { i = 0; }` で書く
  - ポインタ演算、関数ポインタ、関数のようなマクロ、共用体
  - 1行に複数の処理を詰め込む書き方
  - `printf` のための型キャスト（`(unsigned long)x` など）。arm-none-eabi-gcc では `uint32_t` はそのまま `%lu` で出せる
- **名前で意味がわかるようにする**。物理量には単位を付ける（`speed_mm_s`、`wait_ms`、`angle_deg`）。1文字の変数は、ループの `i` と、区画の座標の `x`・`y` だけ
- **関数は短く、1つの仕事だけ**にする。関数の前に「何をする関数か」を1〜2行で書く
- **コメントは日本語**で、「何をしているか」と「なぜそうするか」を書く。ファイルの先頭には、そのファイルの役割を書く
- **難しい仕組み**（割り込み、DMA、`volatile`、割り込み禁止など）を使う箇所は、処理の流れをコメントで順に説明する
- 新しい書き方や HAL の機能を初めて使ったときは、返答の中でもその説明を添える

## 作業の進め方

- 返答・ドキュメント・コメントは日本語
- 作者に作業をお願いするときは、上から順にやればよい手順（どの画面で何を押すか、何が表示されれば成功か）を示す
- 作者が決めたことは、日付と作者のことば（「」）を添えて docs/next-machine.md などに書き残す
- 基板は、KiCad で描く前に `hardware/mk4/board_sketch/` の道具で部品の置き方と線を試し、図で作者と相談する
- マイコンのピンを変えたら、`hardware/mk4/check_pins.py` で確かめる（ST のピンのデータを使う。使い方はファイルの先頭）
- `software/reference/` のコード（KOGUMA）は参照用。編集しない

## ファームウェア（software/main-controller/）

- Mk3（STM32F411）の最新のファームウェアを、2026-12-26 に STM32H562RGV6 へ移したもの（KOGUMA Mk4 の H562 の作りを参考にした）。**実機ではまだ動かしていない**。立ち上げの手順は `software/main-controller/BRINGUP.md`
- ビルドは `software/main-controller/TORANEKO.Mk4/` で `cmake --preset Debug && cmake --build --preset Debug`。push 前に必ずビルドを通す（`App/` は `-Wall -Wextra` で警告なし）。PC のテストは `software/main-controller/test/` で `make`（`test_maze` は 2 分以上かかる）
- 実機の出力（Mk3 のもの）は `software/main-controller/logs/` に残してある（形は `logs/README.md`）。値を決めるときは、まずここのデータを見る
- **モードを足したり、中身・番号・置き方を変えたりしたら、必ず同じコミットで次の 3 つを直す**
  - `software/main-controller/README.md` の「モード一覧」
  - `software/main-controller/MODES.md` の、そのモードの節
  - `TORANEKO.Mk4/App/sys/mode.c` の先頭のコメント（今あるモードの一覧）
- CubeMX（.ioc）は使わない。マイコンの設定は `Core/Src/` を直接直し、`software/main-controller/CUBEMX_SETUP.md` の表も直す。`Drivers/`（ST のライブラリ）は編集しない
