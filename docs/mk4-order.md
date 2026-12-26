# Mk4 の基板を JLCPCB に頼む手順

機械の部品（フレーム・ホイールなど）は [mk4-mechanical-order.md](./mk4-mechanical-order.md)。

2026-12-26 に作った。**まだ何も注文していない**。頼むのは作者で、下の「頼む前に」が済んでから。

- ファイルは `hardware/kicad/order/` にある。基板を直したら、`make_panel.py` → `make_order_files.py` の順に走らせて作り直す
- ここに書いた画面の名前は、Mk3 と KOGUMA Mk4 で頼んだときの記録をもとにした。画面が変わっていたら、同じ意味のものを選ぶ

## 1. 頼むもの（3 つ）

| 注文 | ファイル | 中身 | 層・厚さ | 実装 |
|---|---|---|---|---|
| メイン基板 | `main_gerber.zip`・`main_bom.csv`・`main_cpl.csv` | メイン基板 1 枚 | 4 層・0.8mm | 表の 37 種類 91 個（NCR321PASX は入っていない） |
| 小さい基板 A | `panel_08mm_gerber.zip`・`panel_08mm_bom.csv`・`panel_08mm_cpl.csv` | ファンの電源 1 枚 ＋ BLE 1 枚 | 2 層・0.8mm | ファンの電源の表だけ。6 種類 15 個 |
| 小さい基板 B | `panel_06mm_gerber.zip`・`panel_06mm_bom.csv`・`panel_06mm_cpl.csv` | ToF 1 枚 ＋ エンコーダ 2 枚 | 2 層・0.6mm | ToF とエンコーダの IC。2 種類 3 個 |

小さい基板は 1 枚ずつでは小さすぎるので、70 × 70mm の板に並べて、細い橋でつないだまま作ってもらう。**1 シートが機体 1 台ぶん**。

![小さい基板 A](../hardware/kicad/order/panel_08mm_board.png)
![小さい基板 B](../hardware/kicad/order/panel_06mm_board.png)

## 2. 頼む前に

上から順に。**1〜3 が済むまで、メイン基板は頼まない**（部品がそろわないため）。

1. **NCR321PASX（LED の定電流の IC）を買う**。1 台で 4 個。付け直しの分も入れて 10 個ほど［案］
   - JLCPCB の在庫が 0 になったので、作者が自分で買って、自分ではんだ付けする（2026-12-26 に作者が決めた：「自分で買う」）。JLCPCB に渡す部品の表からは外してある
   - Digi-Key には約 3,100 個あると検索に出たが、「販売を終える」の印もあった。[Digi-Key の画面](https://www.digikey.com.au/en/products/detail/nexperia-usa-inc/NCR321PASX/12808791)で在庫を確かめる。OPV322 と一緒に買うと、送料が 1 回で済む
   - 名前の近い NCR321ZX・BCR421UW6 は、形がちがってパッドに合わない
2. **STM32H562RGV6（7 個）・MP6551（75 個）を先に買っておく**。JLCPCB の部品の画面（Parts Manager → Order Parts）で、`C24262461` と `C3681210` を買うと、自分の部品として取り置いてもらえる
3. **裏と、JLCPCB にない部品をそろえる**。一覧は `order/hand_solder.csv`。`C3211050`（36 個）・`C97433`（14 個）は残りが少ない
4. **部品の足の左右を現物で見る**：SFH 4045N と HST9-B400。基板の印と逆なら、頼む前に基板を直せる
5. **KiCad で 5 枚を開いて、ひととおり見る**。DRC（検査 → デザインルールチェッカー）で、エラーと未配線が 0 なら成功

## 3. メイン基板を頼む

1. JLCPCB の「Add gerber file」に `main_gerber.zip` を上げる。大きさが約 38 × 49mm、4 層と出れば成功
2. 選ぶもの

   | 項目 | 選ぶもの | わけ |
   |---|---|---|
   | Layers | 4 | |
   | PCB Thickness | **0.8mm** | 設計の厚さ |
   | Surface Finish | **ENIG** | マイコンなど、足の細かい部品を平らにはんだ付けするため |
   | Outer Copper Weight | 1oz | |
   | Mark on PCB（注文番号） | 消す（Remove） | 番号を印刷する場所が決まっていない |

3. 「PCB Assembly」を入れて、Top Side を選ぶ。縁の細い板（Edge Rails）は **Added by JLCPCB**
4. 次の画面で `main_bom.csv` と `main_cpl.csv` を上げる
5. 部品の一覧で、在庫が足りない部品がないかを見る。**足りない部品を、別の部品に自動で替えない**
6. 最後の図で、**部品の向きを 1 つずつ見る**。KiCad と JLCPCB で、同じ部品でも向きの決まりがちがうことがある。必ず見るもの：
   - IC：U1〜U12（1 番の足の丸印）
   - MOSFET Q1、ダイオード D100、LED D1〜D9、前の LED D11・D12（光の出る面が前の縁を向く）、発振子 Y1

## 4. 小さい基板を頼む

メイン基板と同じ流れで、2 回くり返す。ちがう所だけ書く。

| 項目 | A（`panel_08mm`） | B（`panel_06mm`） |
|---|---|---|
| Layers・Thickness | 2 層・**0.8mm** | 2 層・**0.6mm** |
| Delivery Format | **Panel by Customer**（1 × 1） | **Panel by Customer**（1 × 1） |
| Edge Rails | **Added by Customer**（印と穴は、もう入れてある） | 同じ |
| 実装の種類 | Economic で通るか、画面で見る | **Standard**（Mk3 のとき、0.6mm は Economic で頼めなかった） |

- 「上の縁までパッドがある」「1 枚に、ちがう基板が入っている」と聞かれたら、わざとそうしていると答える
- B は IC が 3 個だけなのに、Standard の段取りの代金がかかる。**高ければ、B は基板だけを頼み、VL53L4CD と AS5047P を自分ではんだ付けする**。AS5047P は足が外に出ているので、こてで付けられる。VL53L4CD は足が裏なので、ホットエアが要る

## 5. 届いたら

1. 小さい基板の橋を折って外す。左右の辺（ToF は下の辺）に残ったでっぱりを、やすりで軽く落とす。**エンコーダの基板は、横の幅が 6.0mm のままになるまで落とす**（マウントのすき間が 6.4mm）
2. 裏の部品と、JLCPCB にない部品を付ける。`order/hand_solder.csv` を上から順に
   - HY0020（BLE のモジュール）は足が裏にある。ホットエアかホットプレートで、**裏のダイオードより先に**付ける
   - ファンの電源の基板の L1（コイル）も、裏に付ける。ホットエアが楽
3. 小さい基板をメイン基板に付ける前に、BLE のモジュールに書き込む（CK・IO・G のパッド）
   - 付ける順：エンコーダの基板 2 枚（[はんだ付けの治具](../mechanical/mk4_solder_jig/README.md)を使う）→ ToF → ファンの電源 → BLE。BLE を先に付けると、エンコーダのパッドにこてが届かない
4. 電池をつなぐ前に、テスターで「電池の ＋ と GND」「3.3V と GND」がつながっていないことを見る
