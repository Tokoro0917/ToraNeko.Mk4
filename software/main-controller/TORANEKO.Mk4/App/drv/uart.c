/*
 * uart.c
 * PC・BLE との通信（USART1。PB6 = 送る、PB7 = 受ける。1Mbaud）
 *
 * 送った文字は、STLINK-V3MODS の仮想 COM ポート（有線）と、BLE のモジュール HY0020（無線）の両方に届く。
 * Mk3 は DMA で送っていた。Mk4 は KOGUMA Mk4 と同じく、割り込みで送る（H562 の DMA は設定が難しいため）。
 *
 * ■ 送るしくみ
 * UART は 1 文字送るのに 10µs（1Mbaud）かかる。送り終わるまで待っていると、制御の処理が遅れてしまう。
 * そこで次のようにして、呼び出した側を待たせないようにしている。
 *   1. uart_write() は、送りたい文字を「送信待ちバッファ」に入れるだけで、すぐに戻る
 *   2. HAL_UART_Transmit_IT() に、バッファの文字を最大 64 文字ずつ渡す。HAL が割り込みで 1 文字ずつ UART に送る
 *   3. 渡した分を送り終わると HAL_UART_TxCpltCallback() が呼ばれるので、残りがあれば続きを渡す
 *
 * ■ 送信待ちバッファ（リングバッファ）
 * 配列 s_buf を輪のように使う。書き込み位置 s_write_pos と送信位置 s_send_pos があり、
 * どちらも配列の最後まで進んだら 0 に戻る。
 *   - s_write_pos：次に文字を入れる場所
 *   - s_send_pos ：次に送る文字の場所（送信中の文字の先頭）
 *   - 2 つが同じ位置なら、送る文字はない
 * バッファが一杯のときに来た文字は捨てて、捨てた数を s_dropped_count に数える。
 *
 * ■ 受けるもの（BLE のモジュールから来るものだけ使う）
 *   XOFF（0x13）      ：無線で送りきれずにたまってきたので、送るのを止めて、の合図
 *   XON（0x11）       ：また送ってよい、の合図
 *   「@link up」の行  ：PC と無線でつながった（BLE の状態の LED に出す。sys/ui.c）
 *   「@link down」の行：切れた
 * ほかの文字は、今は何にも使わない。有線だけのときは何も来ない。
 * XON が来ないまま（モジュールがリセットしたなど）止まり続けないように、XOFF から XOFF_TIMEOUT_MS たったら、続きを送る。
 * モジュールのプログラムと、この決まりは KOGUMA Mk4 と同じ（KOGUMA Mk4 の docs/ble.md）。
 *
 * ■ 割り込み禁止
 * バッファの位置（s_write_pos など）は、通常の処理と割り込みの両方から書き換える。途中で割り込みが入って
 * 同時に書き換えると壊れるので、書き換えている間だけ割り込みを禁止する。
 *   - 禁止する前の状態を覚えておき、終わったら元に戻す（すでに禁止されている場所から呼ばれても、
 *     勝手に許可しないため。例：割り込みを禁止した中で printf を呼んだとき）
 *   - 長い文字列でも、禁止するのは 16 文字ずつにする（制御周期や壁センサの割り込みを長く待たせないため）
 *
 * ■ printf は割り込みの中で使わない
 * printf（newlib）は割り込みの中から呼ぶことを考えて作られていない。割り込みの中でログを出すときは
 * uart_write() を直接使う。
 */
#include "drv/uart.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "usart.h"

#define UART_BUF_SIZE 4096    /* 送信待ちバッファの大きさ [文字]。1Mbaud で約 0.04 秒分 */
#define UART_CHUNK_SIZE 16    /* 割り込みを禁止して一度に入れる文字数 */
#define UART_SEND_MAX 64      /* HAL に一度に渡す文字数の上限（XOFF が来たときに、すぐ止まれるように） */
#define CHAR_XON  0x11        /* 送ってよい */
#define CHAR_XOFF 0x13        /* 送るのを止めて */
#define XOFF_TIMEOUT_MS 2000  /* XOFF のまま、これだけ待っても XON が来なければ、送るのを続ける [ms] */
#define RX_LINE_SIZE 16       /* 受けた行をためる大きさ [文字]（「@link down」が入ればよい） */

static uint8_t s_buf[UART_BUF_SIZE];
static uint8_t s_rx_char;              /* HAL が受けた 1 文字を入れる場所 */
static char s_rx_line[RX_LINE_SIZE];   /* 受けている途中の行（受信の割り込みだけが使う） */
static int s_rx_length = 0;            /* 受けている途中の行の文字数 */

/* 下の変数は、通常の処理と割り込みの両方から読み書きするので volatile を付ける
 * （volatile：コンパイラに「いつ書き換わるかわからないので、毎回メモリから読むこと」と伝える） */
static volatile uint32_t s_write_pos = 0;     /* 次に文字を入れる位置 */
static volatile uint32_t s_send_pos = 0;      /* 次に送る文字の位置 */
static volatile uint32_t s_sending_len = 0;   /* 送信中の文字数。0 なら送信は止まっている */
static volatile uint32_t s_dropped_count = 0; /* バッファが一杯で捨てた文字数（累計） */
static volatile bool s_paused = false;        /* XOFF が来て、送るのを止めているか */
static volatile bool s_ble_linked = false;    /* PC と BLE でつながっているか */
static volatile uint32_t s_xoff_ms = 0;       /* 最後に XOFF が来た時刻 [ms] */

/* 送信が止まっていて、送る文字が残っていれば、送信を始める。
 * 割り込みを禁止した状態で呼ぶこと */
static void start_sending(void)
{
  if (s_sending_len != 0) {
    return;  /* 送信中。終わったら HAL_UART_TxCpltCallback からまた呼ばれる */
  }
  if (s_paused && HAL_GetTick() - s_xoff_ms < XOFF_TIMEOUT_MS) {
    return;  /* XOFF が来ている。XON が来たら、また呼ばれる */
  }
  s_paused = false;  /* XON が来ないまま時間がたったときも、ここで続きを送る（先頭のコメント） */
  if (s_send_pos == s_write_pos) {
    return;  /* 送る文字がない */
  }

  /* HAL は配列の連続した範囲しか送れないので、送る範囲が配列の最後をまたぐときは、
   * まず配列の最後までを送る。残り（配列の先頭側）は、送り終わったあとに送る */
  uint32_t len;
  if (s_write_pos > s_send_pos) {
    len = s_write_pos - s_send_pos;
  } else {
    len = UART_BUF_SIZE - s_send_pos;
  }
  if (len > UART_SEND_MAX) {
    len = UART_SEND_MAX;
  }

  s_sending_len = len;
  if (HAL_UART_Transmit_IT(&huart1, &s_buf[s_send_pos], len) != HAL_OK) {
    s_sending_len = 0;  /* 送信を始められなかった。次の uart_write でやり直す */
  }
}

/* 送信中だった分を終わりにして、送信位置を進め、続きを送る。割り込みを禁止した状態で呼ぶこと */
static void finish_sending(void)
{
  s_send_pos = s_send_pos + s_sending_len;
  if (s_send_pos >= UART_BUF_SIZE) {
    s_send_pos = 0;
  }
  s_sending_len = 0;
  start_sending();
}

/* 起動時に呼ぶ */
void uart_init(void)
{
  /* printf は通常、文字を溜めてからまとめて出す。ここではすぐ uart_write に渡すように設定する
   * （溜める処理はこのファイルのバッファで行う）。
   * こうすると printf は 1 文字ずつ _write を呼ぶ（1 回の printf で 20〜30 回）が、1 回あたりは
   * バッファに 1 文字入れるだけなので軽い。行ごとに溜める設定（_IOLBF）にすると、改行が来るまで
   * 送られない文字が残ったり、printf 用の共通のバッファを割り込みと取り合ったりするので使わない */
  setvbuf(stdout, NULL, _IONBF, 0);
  HAL_UART_Receive_IT(&huart1, &s_rx_char, 1);  /* 1 文字受けたら HAL_UART_RxCpltCallback を呼んでもらう */
  /* 「無線でつながっているか」を BLE のモジュールに聞く（@link up か @link down の行が返ってくる）。
   * マイコンだけがリセットしたときも、今の様子がわかるように */
  printf("@link?\r\n");
}

/* 文字を最大 count 文字、送信待ちバッファに入れる。割り込みを禁止した状態で呼ぶこと。
 * バッファが一杯で入らなかった文字は捨てて数える */
static void put_chars(const uint8_t *data, uint32_t count)
{
  for (uint32_t i = 0; i < count; i++) {
    uint32_t next_pos = s_write_pos + 1;
    if (next_pos >= UART_BUF_SIZE) {
      next_pos = 0;
    }
    if (next_pos == s_send_pos) {
      /* バッファが一杯。残りの文字は捨てる */
      s_dropped_count = s_dropped_count + (count - i);
      return;
    }
    s_buf[s_write_pos] = data[i];
    s_write_pos = next_pos;
  }
}

/* 文字を送信待ちバッファに入れる。すぐに戻る（送信の完了は待たない）。割り込みの中から呼んでもよい */
void uart_write(const uint8_t *data, uint32_t len)
{
  uint32_t done = 0;  /* 入れ終わった文字数 */
  while (done < len) {
    uint32_t count = len - done;
    if (count > UART_CHUNK_SIZE) {
      count = UART_CHUNK_SIZE;
    }

    /* 割り込みを禁止する前の状態（PRIMASK）を覚えておき、終わったら元に戻す */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    put_chars(&data[done], count);
    start_sending();
    __set_PRIMASK(primask);

    done = done + count;
  }
}

/* 送信待ちバッファの空き [文字]。
 * s_send_pos は送信完了の割り込みで進む（空きが増える）。読んでいるあいだに進んでも、
 * 空きを少なめに数えるだけなので困らない（割り込みは禁止しない）。
 * ただし、割り込みの中から uart_write() で書くと、そのぶん空きが減るので、uart_wait_free() で待った空きより
 * 少なくなることがある（今は割り込みの中から書いていない。書くようにしたら、捨てた文字の数で確かめる） */
static uint32_t get_free_count(void)
{
  uint32_t write_pos = s_write_pos;
  uint32_t send_pos = s_send_pos;
  uint32_t used;
  if (write_pos >= send_pos) {
    used = write_pos - send_pos;
  } else {
    used = UART_BUF_SIZE - send_pos + write_pos;
  }
  /* バッファは「書き込み位置の次が送信位置」になったら一杯（1 文字ぶんは使わない） */
  return UART_BUF_SIZE - 1 - used;
}

/* 送信待ちバッファに count 文字ぶんの空きができるまで待つ。
 * 出力（迷路・走行ログ。全部で 100KB ほど）のように、たくさんの文字を続けて送るときに、
 * バッファが一杯になって文字を捨てないように、1 行ずつ書く前に呼ぶ。
 * 割り込みの中から呼んではいけない（送信完了の割り込みが来ないと、空きが増えないため） */
void uart_wait_free(uint32_t count)
{
  while (get_free_count() < count) {
    /* 送り終わって、空きが増えるのを待つ */
    if (s_paused && HAL_GetTick() - s_xoff_ms >= XOFF_TIMEOUT_MS) {
      /* XON が来ない（先頭のコメント）。止めたのをやめて、続きを送る */
      __disable_irq();
      start_sending();
      __enable_irq();
    }
  }
}

/* バッファが一杯で捨てた文字数（累計）。0 でなければ、ログの量が多すぎる */
uint32_t uart_get_dropped_count(void)
{
  return s_dropped_count;
}

/* PC と BLE でつながっていれば true */
bool uart_is_ble_linked(void)
{
  return s_ble_linked;
}

/* 送信が終わったときに HAL から呼ばれる（割り込みの中） */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) {
    return;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  finish_sending();
  __set_PRIMASK(primask);
}

/* 受けた 1 行が「@link up」「@link down」なら、つながったか・切れたかを覚える（strcmp は、同じ文字列なら 0 を返す） */
static void handle_line(void)
{
  s_rx_line[s_rx_length] = '\0';  /* 文字列の終わりの印 */
  if (strcmp(s_rx_line, "@link up") == 0) {
    s_ble_linked = true;
  } else if (strcmp(s_rx_line, "@link down") == 0) {
    s_ble_linked = false;
  }
  s_rx_length = 0;
}

/* 受けた 1 文字を処理する（割り込みの中） */
static void handle_char(uint8_t ch)
{
  if (ch == CHAR_XOFF) {
    s_paused = true;
    s_xoff_ms = HAL_GetTick();
  } else if (ch == CHAR_XON) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_paused = false;
    start_sending();
    __set_PRIMASK(primask);
  } else if (ch == '\n' || ch == '\r') {
    handle_line();
  } else if (s_rx_length < RX_LINE_SIZE - 1) {
    s_rx_line[s_rx_length] = ch;
    s_rx_length = s_rx_length + 1;
  }
  /* 行が長すぎるときは、あふれた分を捨てる（@link の行ではないので困らない） */
}

/* 1 文字受けたときに HAL から呼ばれる（割り込みの中） */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) {
    return;
  }
  handle_char(s_rx_char);
  HAL_UART_Receive_IT(&huart1, &s_rx_char, 1);  /* 次の 1 文字を受ける準備 */
}

/* UART でエラー（ノイズ・取りこぼしなど）が起きたときに HAL から呼ばれる（割り込みの中）。
 * HAL は受けるのを止めることがあるので、止まっていたら、また受ける準備をする。送信も止まっていたら、送信中だった分は
 * 捨てて（捨てた数に数える）、続きを送る。同じ分を送り直さないのは、エラーが続いたときに割り込みが止まらなくなるのを防ぐため */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) {
    return;
  }

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (huart->gState == HAL_UART_STATE_READY && s_sending_len != 0) {
    s_dropped_count = s_dropped_count + s_sending_len;
    finish_sending();
  }
  if (huart->RxState == HAL_UART_STATE_READY) {
    HAL_UART_Receive_IT(&huart1, &s_rx_char, 1);
  }
  __set_PRIMASK(primask);
}

/* printf が文字を出すときに呼ぶ関数。
 * Core/Src/syscalls.c にも同じ名前の関数があるが、そちらは「ほかに定義があればそちらを使う」
 * 指定（weak）になっているので、こちらが使われる */
int _write(int file, char *ptr, int len)
{
  (void)file;  /* 使わない引数（警告を消すため） */
  /* printf からは char の並びで来るが、uart_write は uint8_t（0〜255 の数）の並びで受け取るので、型を読み替えて渡す。
   * どちらも 1 文字 1 バイトなので、中身は変わらない */
  uart_write((const uint8_t *)ptr, len);
  return len;
}
