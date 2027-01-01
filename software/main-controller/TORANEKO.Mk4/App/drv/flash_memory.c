/*
 * flash_memory.c
 * Flash の保存場所を消す・書く・読む（保存場所と、H562 の Flash の性質は flash_memory.h）。KOGUMA Mk4 の同じファイルが元
 *
 * ■ 消す・書くときの流れ
 *   1. HAL_ICACHE_Disable()：命令のキャッシュを切る（下）
 *   2. HAL_FLASH_Unlock()：Flash への書き込みを許す（ふだんは、間違えて書かないように鍵がかかっている）
 *   3. 前の操作で残ったエラーの印を消す（残っていると、次の操作が失敗したことになるため）
 *   4. HAL_FLASHEx_Erase()（セクタを消す）または HAL_FLASH_Program()（16 バイトを書く）
 *   5. HAL_FLASH_Lock()：鍵をかけ直し、キャッシュを入れ直して、覚えていた古い中身を捨てる
 *
 * ■ 命令のキャッシュ（ICACHE）
 * H562 は、Flash から読んだものを小さな速いメモリ（キャッシュ）に覚えておいて、次から速く読む。覚えたまま Flash を
 * 書きかえると、古い中身を読んでしまうので、書きかえるあいだは切る（ST の H5 の例と同じ）。切っているあいだは
 * プログラムが少し遅くなるが、保存するのは止まっているときだけなので困らない。
 *
 * ■ 読めない所（ECC の誤り）
 * 書いている途中で電源が切れると、16 バイトが中途半端になり、読むと「直せない誤り」（ECC の 2 ビットの誤り）に
 * なることがある。H562 はそのとき NMI という割り込みを起こす。そのままだと、起動するたびに止まってしまうので、
 * 誤りが保存場所（バンク 2）で起きたなら、flash_memory_take_ecc_error() で印を消して続ける。読んだ値はでたらめだが、
 * sys/flash.c の「確かめの数」が合わないので、「保存していない」とみなされる。
 */
#include "drv/flash_memory.h"

#include "main.h"

#define BANK2_START_ADDRESS 0x08080000  /* バンク 2 の先頭の番地 */
#define SECTOR_BYTES        0x2000      /* 1 セクタの大きさ（8KB） */
#define GOAL_FIRST_SECTOR   0           /* ゴール：バンク 2 のセクタ 0〜15（128KB） */
#define MAZE_FIRST_SECTOR   16          /* 迷路：バンク 2 のセクタ 16〜31（128KB） */
#define AREA_SECTOR_COUNT   16          /* 1 つの保存場所のセクタの数 */
#define SLOT_BYTES          16          /* 1 語に使う大きさ（H562 が 1 回で書く大きさ） */

/* 保存場所 area の、バンク 2 の中の最初のセクタの番号 */
static uint32_t area_first_sector(flash_area_t area)
{
  if (area == FLASH_AREA_GOAL) {
    return GOAL_FIRST_SECTOR;
  }
  return MAZE_FIRST_SECTOR;
}

/* index 番目の語が、保存場所の中なら true */
static bool is_inside(int index)
{
  return index >= 0 && index < FLASH_AREA_WORD_COUNT;
}

/* 保存場所 area の index 番目の語の番地 */
static uint32_t word_address(flash_area_t area, int index)
{
  return BANK2_START_ADDRESS + area_first_sector(area) * SECTOR_BYTES + index * SLOT_BYTES;
}

/* 消す・書く前に呼ぶ（先頭のコメントの 1〜3） */
static void begin_change(void)
{
  HAL_ICACHE_Disable();
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
}

/* 消した・書いたあとに呼ぶ（先頭のコメントの 5） */
static void end_change(void)
{
  HAL_FLASH_Lock();
  HAL_ICACHE_Enable();
  HAL_ICACHE_Invalidate();
}

/* 保存場所 area を消す。どの語も 0xFFFFFFFF になる。うまくいったら true。
 * モーターを止めているときだけ呼ぶ（約 40ms かかる） */
bool flash_memory_erase(flash_area_t area)
{
  FLASH_EraseInitTypeDef erase;
  erase.TypeErase = FLASH_TYPEERASE_SECTORS;  /* セクタを消す */
  erase.Banks = FLASH_BANK_2;
  erase.Sector = area_first_sector(area);
  erase.NbSectors = AREA_SECTOR_COUNT;
  uint32_t error_sector = 0;                  /* 失敗したときに、そのセクタの番号が入る（使わない） */

  begin_change();
  HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &error_sector);
  end_change();

  return status == HAL_OK;
}

/* 保存場所 area の index 番目の語（0 から数える）に value を書く。うまくいったら true。
 * 書けるのは、消したあとの語だけ */
bool flash_memory_write_word(flash_area_t area, int index, uint32_t value)
{
  if (!is_inside(index)) {
    return false;  /* 保存場所の外 */
  }
  /* 16 バイト = 4 語。先頭に書きたい語、残りは消したままの値 */
  uint32_t slot[4] = {value, FLASH_ERASED_WORD, FLASH_ERASED_WORD, FLASH_ERASED_WORD};

  begin_change();
  /* HAL_FLASH_Program の 3 つ目は「書く中身がある RAM の番地」を、数として渡す決まり。(uint32_t) で番地を数にして渡す。
   * QUADWORD は 4 語（16 バイト）をまとめて書く、の意味 */
  HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, word_address(area, index), (uint32_t)slot);
  end_change();

  return status == HAL_OK;
}

/* 保存場所 area の index 番目の語を読む。保存場所の外なら、消したあとの値を返す */
uint32_t flash_memory_read_word(flash_area_t area, int index)
{
  if (!is_inside(index)) {
    return FLASH_ERASED_WORD;
  }
  /* Flash は、RAM と同じように番地を指定して読める。番地を「uint32_t が置いてある場所」とみなして、そこを読む */
  const volatile uint32_t *word = (const volatile uint32_t *)word_address(area, index);
  return *word;
}

/* NMI の割り込みから呼ぶ。Flash の ECC の直せない誤りが、バンク 2（保存場所）で起きていたら、印を消して true を返す
 * （先頭のコメントの「読めない所」）。プログラムの場所の誤りや、ほかのわけの NMI なら false（そのときは止めるしかない） */
bool flash_memory_take_ecc_error(void)
{
  if (!__HAL_FLASH_GET_FLAG(FLASH_FLAG_ECCD)) {
    return false;  /* ECC の誤りではない */
  }
  /* READ_BIT は、レジスタの中の決まった印だけを取り出す HAL の命令。FLASH_ECCR_BK_ECC は「誤りが起きたのはバンク 2」の印 */
  if (READ_BIT(FLASH->ECCDETR, FLASH_ECCR_BK_ECC) == 0) {
    return false;  /* バンク 1（プログラム）。読み続けると、また同じ誤りになる */
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ECCD);
  return true;
}
