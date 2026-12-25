# マイコンの設定（ピン・時計・割り込み）と、ビルド・書き込み

ToraNeko.Mk4（STM32H562RGV6）の `TORANEKO.Mk4/Core/` に入っている設定の一覧。2026-12-26 に Mk4 用に書き直した（Mk3 の設定は ToraNeko.Mk3 のリポジトリの同じ名前の文書）。

## 1. CubeMX（.ioc）は使わない

Mk3 は、CubeMX の画面で設定を選び、`Core/` を作らせていた。Mk4 の `Core/`・`Drivers/`・`cmake/` は、**同じマイコンの KOGUMA Mk4 のものを写し、ピンと ADC などを Mk4 に合わせて手で直した**。KOGUMA Mk4 でも CubeMX の画面は使っていないので、`.ioc` はない。

- 設定を変えるときは、`Core/Src/` のファイルを直接直す。どのファイルに何があるかは、下の表の「ファイル」
- 直したら、この文書も直す
- ピンを変えたときは、`hardware/mk4/check_pins.py` で確かめる（その役目がそのピンで使えるかを、ST のデータで調べる）
- CLAUDE.md の「`Core/` は USER CODE 欄以外を編集しない」は、CubeMX で作り直すと消えてしまうからだった。Mk4 は作り直さないので、`Core/` は直してよい。`Drivers/`（ST のライブラリ）は編集しない

## 2. ピン

一覧は [docs/mk4-circuit.md](../../docs/mk4-circuit.md) の「ピンの割り当て（STM32H562RGV6）」。プログラムの中の名前は `Core/Inc/main.h`（例：`FAN_EN_Pin`）。

- スイッチ SW1 は、押すと High（基板に 10kΩ のプルダウンがあるので、中のプルアップ・プルダウンは使わない）
- LED1〜7・BLE の LED・壁センサの LED は、High で点く
- どこにもつながっていない 13 本は、電気が少なくて済む「アナログ」にしてある

## 3. 時計（クロック）と周辺機能

10MHz の発振子から、PLL で **240MHz** を作る（÷2 ×96 ÷2）。

| 周辺機能 | 使い道 | 設定 | ファイル |
|---|---|---|---|
| TIM1 | 走行モーターの PWM（4 本）と、ADC への合図 | 0 → 1200 → 0 と数える（センターアライン）。100kHz。PWM 5 回ごと（20kHz）に ADC1・ADC2 へ合図 | `tim.c` |
| TIM5 | µs を数える | 240 で割って 1MHz。32 ビットなので約 71 分で 0 に戻る | `tim.c` |
| ADC1 | 壁センサの受光 4 つ | TIM1 の合図で、左前 IN8 → 左 IN11 → 右 IN4 → 右前 IN10 の順に続けて変換。1 つ 47.5 サイクル待つ | `adc.c` |
| ADC2 | モーターの電流 2 つと、電池の電圧 | TIM1 の合図で、左の電流 IN5 → 右の電流 IN9 → 電池 IN13 の順に続けて変換（約 5.2µs）。ADC1 よりあとに終わるので、ADC2 の割り込みで両方を読む | `adc.c` |
| SPI1 | エンコーダ AS5047P × 2 | モード 1、7.5MHz、8 ビット。CS はプログラムで動かす | `spi.c` |
| SPI2 | IMU LSM6DSR | モード 3、7.5MHz、8 ビット。CS はプログラムで動かす | `spi.c` |
| I2C1 | ファンの電源 MP8859（0x60）と ToF VL53L4CD（0x29） | 400kHz | `i2c.c` |
| USART1 | PC（STLINK の仮想 COM ポート）と BLE の基板 | **1Mbaud**（Mk3 は 921600）。割り込みで送る・受ける | `usart.c` |
| ICACHE | Flash から読んだ命令を覚えておいて速くする | 入れる | `icache.c` |
| Flash | プログラムはバンク 1（512KB）。迷路・ゴールの保存はバンク 2 | 書く単位は 16 バイト、消す単位は 8KB | `App/drv/flash_memory.c` |

ウォッチドッグ（プログラムが止まったらリセットする仕組み）は入れていない（Mk3 と同じ）。

## 4. 割り込み（数が小さいほど強い）

| 割り込み | 優先度 | 用途 |
|---|---|---|
| ADC2 | 0 | 20kHz。電流・電池・壁センサを読み、壁センサの LED を切り替える |
| USART1 | 1 | シリアルを送る・受ける |
| TIM6 | 2 | 2kHz の制御。TIM6 というタイマーは動かしていない。ADC2 の割り込みが、壁センサを一通り測り終えるたびに起こす |
| SysTick | 15 | 1ms を数える |

流れのくわしい説明は `App/sys/scheduler.c` の先頭。

## 5. VS Code の設定

| 項目 | 内容 |
|---|---|
| 拡張機能 | **STM32Cube for Visual Studio Code**（ST 公式。CMake Tools・Cortex-Debug 相当の機能を含む） |
| 必要なツール | arm-none-eabi-gcc、CMake、Ninja、STM32CubeProgrammer（拡張機能の案内に従ってインストール） |
| arm-none-eabi-gcc の版 | **gcc 11 以降**（2026-10-22 は Arm GNU Toolchain 13.3.Rel1 で確認）。リンカスクリプトの `READONLY` は gcc 10 以前では読めず、リンクで `non constant or forward reference address expression for section .ARM.extab` と出る。古い版が入っていると先に見つかって使われるので、アンインストールする。版を変えたら `build` フォルダを消してから構成し直す（古い道具の場所が残っているため） |
| シリアルを見る | VS Code の拡張機能 **Serial Monitor**（Microsoft）。ポートは「STLink Virtual COM Port」、1000000bps（Serial Monitor の速さの欄で選ぶ）。1 つの COM ポートは 1 つのソフトしか開けない |
| プロジェクトを開く | `software/main-controller/TORANEKO.Mk4/` を VS Code で開き、CMake のプリセット `Debug` を選ぶ |
| 書き込み・デバッグ | 拡張機能が `.vscode/launch.json` を作る（ST-LINK GDB server 経由）。F5 で書き込んで `main()` で止まり、もう一度 F5 で動く。`.vscode/` は個人設定なのでコミットしない。ST-LINK は機体に電気を送らないので、書き込むときも機体の電源を入れる。`could not connect` と出たら、STM32CubeProgrammer の「Target voltage」が約 3.3V かを見る（0.5V 前後なら、機体の 3.3V が ST-LINK に届いていない） |

### ビルドの決まり

- `App/` にファイルを足したら、`TORANEKO.Mk4/CMakeLists.txt` の `APP_SOURCES` に 1 行足す
- インクルードは `App/` を起点に書く（例：`#include "drv/encoder.h"`）
- 警告（`-Wall -Wextra`）は `App/` のファイルだけに付ける。CI（`.github/workflows/firmware-build.yml`）でも同じビルドとテストが走る
- コマンドでビルドするとき：`TORANEKO.Mk4/` で `cmake --preset Debug && cmake --build --preset Debug`
