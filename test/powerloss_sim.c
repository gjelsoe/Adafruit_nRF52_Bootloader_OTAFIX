// Power-loss sweep for the bootloader's in-place `.mota` apply (runs the REAL ota_delta.c on a RAM flash).
//
// For every flash operation K of a full apply: cut power right before op K, then model the following
// boots exactly as main.c does — power-on reset clears GPREGRET and RAM; ota_delta_resume() runs before
// the DFU decision; then bootloader_app_is_valid() either jumps into the app or parks in DFU.
// With `double` set, a SECOND power cut is also swept through every op of the resumed apply.
//
//   powerloss_sim <base.img> <delta.mota> <new.img> [uf2_crc0=1] [double=0] [high=0]
// Exit code 0 only if every cut point ends in the new app (or, before the commit point, the intact old app)
// and none ever boots a corrupt image or lands in DFU.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "ota_layout.h"
#define FLASH_LEN MOTA_NRF52_FS_START_HIGH
static uint8_t FLASH[FLASH_LEN];
static uint32_t g_gpregret; static uint16_t g_bank0, g_crc; static uint32_t g_size; static int g_committed;
static long g_ops, g_cut; static jmp_buf g_pl;
static uint8_t WC[FLASH_LEN / 4]; static int g_wcmax;   // writes per word since its page was erased (nWRITE = 2)
static void op(void) { ++g_ops; if (g_cut && g_ops >= g_cut) longjmp(g_pl, 1); }
void otah_read(uint32_t a, void* d, uint32_t n) { memcpy(d, FLASH + a, n); }
const uint8_t* otah_ptr(uint32_t a) { return FLASH + a; }
uint32_t otah_mbr_copy_bl(uint32_t src, uint32_t words) { (void)src; (void)words; return 1; }   // codec 5 not used here
void otah_erase(uint32_t page) { op(); memset(FLASH + page, 0xFF, MOTA_NRF52_FLASH_PAGE); memset(WC + page / 4, 0, MOTA_NRF52_FLASH_PAGE / 4); }
void otah_write_words(uint32_t a, const uint32_t* s, uint32_t nw) {
  // the NVMC writes word by word: a short write (journal header, approval) can be cut before every word, a
  // page write also half way
  uint32_t* d = (uint32_t*)(FLASH + a);
  for (uint32_t i = 0; i < nw; i++) {
    if (i == 0 || nw <= 16 || i == nw / 2) op();
    d[i] &= s[i];
    if (++WC[a / 4 + i] > g_wcmax) g_wcmax = WC[a / 4 + i];
  }
}
uint32_t otah_gpregret_get(void) { return g_gpregret; }
void otah_gpregret_set(uint32_t v) { g_gpregret = v; }
static uint16_t crc_calc(uint32_t a, uint32_t len) { uint16_t c = 0xFFFF; for (uint32_t i = 0; i < len; i++) { c = (uint8_t)(c >> 8) | (c << 8); c ^= FLASH[a+i]; c ^= (uint8_t)(c & 0xFF) >> 4; c ^= (c << 8) << 4; c ^= ((c & 0xFF) << 4) << 1; } return c; }
uint16_t otah_crc16(uint32_t a, uint32_t len) { return crc_calc(a, len); }
// settings live in their own page on the device (erase + write): a cut is modelled as an op before it
void otah_settings_commit(uint16_t b, uint16_t c, uint32_t s) { op(); g_bank0 = b; g_crc = c; g_size = s; g_committed = 1; }
#include "ota_delta.c"
static long load(const char* p, uint8_t** o) { FILE* f = fopen(p, "rb"); if (!f) exit(2); fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET); *o = malloc(n); if (fread(*o, 1, n, f) != (size_t)n) exit(2); fclose(f); return n; }
static int app_is_valid(void) {   // Adafruit bootloader_app_is_valid()
  uint32_t w0, w1; memcpy(&w0, FLASH + MOTA_NRF52_APP_BASE, 4); memcpy(&w1, FLASH + MOTA_NRF52_APP_BASE + 4, 4);
  if (w0 == 0xFFFFFFFFu && w1 == 0xFFFFFFFFu) return 0;
  if (g_bank0 != 0x01) return 0;
  return g_crc == 0 || crc_calc(MOTA_NRF52_APP_BASE, g_size) == g_crc;
}
static uint8_t *base, *mota, *expect; static long bn, mn, en; static int crc0, high;
static void setup(void) {
  memset(WC, 0, sizeof WC);
  memset(FLASH, 0xFF, FLASH_LEN); memcpy(FLASH + MOTA_NRF52_APP_BASE, base, bn);
  uint32_t ws = (uint32_t)(((high ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP) - mn) & ~(MOTA_NRF52_FLASH_PAGE - 1));
  memcpy(FLASH + ws, mota, mn); memcpy(FLASH + ws + 8 + 229, "APRV", 4);   /* approval @ manifest offset 229 (v3) */
  g_bank0 = 0x01; g_committed = 0; g_size = (uint32_t)bn; g_crc = crc0 ? 0 : crc_calc(MOTA_NRF52_APP_BASE, bn);
  g_gpregret = high ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY;
}
// one boot as main.c: resume (before DFU decision) -> app valid? -> fresh-apply gate -> jump
// returns: 0 old app, 1 new app, 2 CORRUPT app booted, 3 DFU (parked)
static int boot(void) {
  for (int guard = 0; guard < 4; guard++) {
    g_cache_page = 0; g_cache_dirty = 0;
    if (ota_delta_resume()) continue;                              // NVIC_SystemReset()
    if (ota_delta_check_and_apply()) continue;                     // NVIC_SystemReset()
    if (!app_is_valid()) return 3;
    if (memcmp(FLASH + MOTA_NRF52_APP_BASE, expect, en) == 0) return 1;
    if (memcmp(FLASH + MOTA_NRF52_APP_BASE, base, bn) == 0) return 0;
    return 2;
  }
  return 2;
}
// The old app came back: the next update request must work (a torn journal must not block it for good).
static long g_stuck;
static int boot_again(void) {
  int o = boot();
  if (o != 0) return o;
  uint32_t ws = (uint32_t)(((high ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP) - mn) & ~(MOTA_NRF52_FLASH_PAGE - 1));
  memset(FLASH + ws, 0xFF, FLASH_LEN - ws < (uint32_t)mn ? FLASH_LEN - ws : (uint32_t)mn);
  memcpy(FLASH + ws, mota, mn); memcpy(FLASH + ws + 8 + 229, "APRV", 4);
  g_gpregret = high ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY;
  if (boot() != 1) g_stuck++;
  return 0;
}
int main(int argc, char** argv) {
  bn = load(argv[1], &base); mn = load(argv[2], &mota); en = load(argv[3], &expect);
  crc0 = argc > 4 ? atoi(argv[4]) : 1; int dbl = argc > 5 ? atoi(argv[5]) : 0; high = argc > 6 ? atoi(argv[6]) : 0;
  printf("layout: %s\n", high ? "high (journal 0xEC000)" : "low (journal 0xD3000)");
  const char* name[4] = {"old app (before commit)", "NEW app", "CORRUPT app booted", "DFU mode"};
  // reference run: count ops of an uninterrupted apply
  setup(); g_cut = 0; g_ops = 0; int ref = boot(); long total = g_ops; const int wc = g_wcmax;
  printf("uninterrupted apply: %s, %ld flash operations (settings: %s)\n", name[ref], total, crc0 ? "as left by UF2, crc=0" : "CRC set");
  long out[4] = {0}, out2[4] = {0}, n2 = 0;
  for (volatile long k = 1; k <= total; k++) {
    setup(); g_ops = 0; g_cut = k;
    if (!setjmp(g_pl)) { boot(); }                                 // cut during the first apply
    g_gpregret = 0; g_cut = 0; g_ops = 0;                          // power-on reset
    if (!dbl) { int o = boot_again(); out[o]++; if (o >= 2) printf("  [cut before op %ld -> %s]\n", k, name[o]); continue; }
    // second cut: sweep every op of the recovery boot
    long rec_ops; { /* measure recovery length on a copy */ static uint8_t SAVE[FLASH_LEN]; uint16_t sb=g_bank0, sc=g_crc; uint32_t ss=g_size;
      memcpy(SAVE, FLASH, FLASH_LEN); g_ops = 0; out[boot()]++; rec_ops = g_ops;
      for (volatile long k2 = 1; k2 <= rec_ops; k2++) {
        memcpy(FLASH, SAVE, FLASH_LEN); g_bank0 = sb; g_crc = sc; g_size = ss; g_gpregret = 0; g_ops = 0; g_cut = k2;
        if (!setjmp(g_pl)) { boot(); }
        g_gpregret = 0; g_cut = 0; out2[boot_again()]++; n2++;
      }
    }
  }
  int bad = 0;
  printf("one power cut, all %ld cut points:\n", total);
  for (int i = 0; i < 4; i++) printf("  -> %-24s %5ld\n", name[i], out[i]);
  bad += out[2] + out[3];
  if (dbl) {
    printf("two power cuts (second during the resume), %ld combinations:\n", n2);
    for (int i = 0; i < 4; i++) printf("  -> %-24s %5ld\n", name[i], out2[i]);
    bad += out2[2] + out2[3];
  }
  if (g_stuck) { printf("FAIL: %ld times the old app came back and a new update request was not installed\n", g_stuck); bad += (int)g_stuck; }
  printf("writes to one flash word between erases: %d (limit 2)\n", wc);
  if (wc > 2) bad++;
  printf("%s\n", bad ? "FAIL" : "PASS: every cut point ends in the new app (or the untouched old app)");
  return bad ? 1 : 0;
}
