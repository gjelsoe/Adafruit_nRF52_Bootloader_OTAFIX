// Low vs high staging layout (MOTA_BL_FEAT_HIGH_STAGE): runs the REAL ota_delta.c entry points on a RAM flash
// that spans up to InternalFS (0xED000) and checks that each request only ever touches its own layout.
//
// The region 0xD4000..0xED000 is filled with a pattern standing for a companion's ExtraFS (user data). Cases:
//   1. low request, container in the low place      -> applies; ExtraFS untouched (journal stays at 0xD3000)
//   2. low request, container only in the high place -> nothing found (0xB2); flash byte-identical
//   3. high request, container in the high place     -> applies; journal at 0xEC000; flash below 0xD3000's
//                                                       container page and the low journal page untouched
//   4. high request, container staged too low        -> refused before any write (0xBC); app and journal
//                                                       untouched, approval consumed
//   5. "journal-looking" ExtraFS data at 0xEC000      -> resume refuses (0xBA) and writes nothing there
//
//   layout_test <base.img> <delta.mota> <new.img>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ota_layout.h"

#define FLASH_LEN MOTA_NRF52_FS_START_HIGH
static uint8_t  FLASH[FLASH_LEN], SNAP[FLASH_LEN];
static uint32_t g_gpregret; static uint16_t g_bank0, g_crc; static uint32_t g_size; static int g_committed;

void     otah_read(uint32_t a, void* d, uint32_t n)        { memcpy(d, FLASH + a, n); }
const uint8_t* otah_ptr(uint32_t a) { return FLASH + a; }
uint32_t otah_mbr_copy_bl(uint32_t src, uint32_t words) { (void)src; (void)words; return 1; }   // codec 5 not used here
void     otah_erase(uint32_t page)                         { memset(FLASH + page, 0xFF, MOTA_NRF52_FLASH_PAGE); }
void     otah_write_words(uint32_t a, const uint32_t* s, uint32_t nw) {
  uint32_t* d = (uint32_t*)(FLASH + a); for (uint32_t i = 0; i < nw; i++) d[i] &= s[i];
}
uint32_t otah_gpregret_get(void)                           { return g_gpregret; }
void     otah_gpregret_set(uint32_t v)                     { g_gpregret = v; }
uint16_t otah_crc16(uint32_t a, uint32_t len)              { (void)a; (void)len; return 0x1234; }
void otah_settings_commit(uint16_t b, uint16_t c, uint32_t s) { g_bank0 = b; g_crc = c; g_size = s; g_committed = 1; }

#include "ota_delta.c"

static long load(const char* p, uint8_t** o) {
  FILE* f = fopen(p, "rb"); if (!f) { fprintf(stderr, "cannot open %s\n", p); exit(2); }
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
  *o = malloc(n); if (fread(*o, 1, n, f) != (size_t)n) exit(2); fclose(f); return n;
}
static uint8_t *base, *mota, *expect; static long bn, mn, en;
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static void extrafs_pattern(void) {               // companion user data: never to be written by the bootloader
  for (uint32_t a = MOTA_NRF52_FS_START; a < MOTA_NRF52_FS_START_HIGH; a++) FLASH[a] = (uint8_t)(a * 7 + 3);
}
static int extrafs_intact(void) {
  for (uint32_t a = MOTA_NRF52_FS_START; a < MOTA_NRF52_FS_START_HIGH; a++) if (FLASH[a] != (uint8_t)(a * 7 + 3)) return 0;
  return 1;
}
static uint32_t stage(uint32_t top) {             // as OtaStoreFlashNrf52: bottom-aligned below `top`, approved
  uint32_t ws = (uint32_t)((top - mn) & ~(MOTA_NRF52_FLASH_PAGE - 1));
  memcpy(FLASH + ws, mota, mn); memcpy(FLASH + ws + 8 + 229, "APRV", 4);
  return ws;
}
static void fresh(void) {
  memset(FLASH, 0xFF, FLASH_LEN); memcpy(FLASH + MOTA_NRF52_APP_BASE, base, bn);
  g_bank0 = 1; g_committed = 0; g_gpregret = 0; g_gpregret2_host = 0; g_cache_page = 0; g_cache_dirty = 0;
}
static int app_is_new(void) { return memcmp(FLASH + MOTA_NRF52_APP_BASE, expect, en) == 0; }
static int app_is_old(void) { return memcmp(FLASH + MOTA_NRF52_APP_BASE, base, bn) == 0; }
static int page_erased(uint32_t a) {
  for (uint32_t i = 0; i < MOTA_NRF52_FLASH_PAGE; i++) if (FLASH[a + i] != 0xFF) return 0;
  return 1;
}

int main(int argc, char** argv) {
  if (argc != 4) { fprintf(stderr, "usage: layout_test <base.img> <delta.mota> <new.img>\n"); return 2; }
  bn = load(argv[1], &base); mn = load(argv[2], &mota); en = load(argv[3], &expect);

  printf("1. low request, container in the low place (companion)\n");
  if (((MOTA_NRF52_STAGE_TOP - mn) & ~(MOTA_NRF52_FLASH_PAGE - 1)) < MOTA_NRF52_APP_BASE + (uint32_t)bn)
    printf("  (skipped: too large for the low layout; the app would not stage it there)\n");
  else {
    fresh(); extrafs_pattern(); uint32_t lo = stage(MOTA_NRF52_STAGE_TOP); g_gpregret = GPREGRET_OTA_APPLY;
    struct mota_min m; use_layout(0); parse_mota_at(lo, &m);
    const int fits = lo - MOTA_NRF52_APP_BASE >= patch_memory_size(&m);   // above the apply workspace?
    if (fits) {
      CHECK(ota_delta_check_and_apply(), "apply did not succeed (rc %02X)", g_gpregret2_host);
      CHECK(app_is_new(), "app is not the new image");
    } else {                                    // too large for the low layout: refused before any write
      printf("  (too large for the low layout: must be refused)\n");
      CHECK(!ota_delta_check_and_apply(), "a container inside the workspace was applied");
      CHECK(g_gpregret2_host == 0xBC, "rc %02X, want BC", g_gpregret2_host);
      CHECK(app_is_old(), "app was modified");
    }
    CHECK(extrafs_intact(), "ExtraFS region was written");
  }

  printf("2. low request, container only in the high place\n");
  fresh(); stage(MOTA_NRF52_STAGE_TOP_HIGH); g_gpregret = GPREGRET_OTA_APPLY;
  memcpy(SNAP, FLASH, FLASH_LEN);
  CHECK(!ota_delta_check_and_apply(), "a low request applied a high container");
  CHECK(g_gpregret2_host == 0xB2, "rc %02X, want B2", g_gpregret2_host);
  CHECK(memcmp(SNAP, FLASH, FLASH_LEN) == 0, "flash changed");

  printf("3. high request, container in the high place (repeater/sensor)\n");
  fresh(); uint32_t at = stage(MOTA_NRF52_STAGE_TOP_HIGH); g_gpregret = GPREGRET_OTA_APPLY_HIGH;
  CHECK(ota_delta_check_and_apply(), "apply did not succeed (rc %02X)", g_gpregret2_host);
  CHECK(g_gpregret2_host == 0xB8, "rc %02X, want B8", g_gpregret2_host);
  CHECK(app_is_new(), "app is not the new image");
  { uint32_t w; memcpy(&w, FLASH + MOTA_NRF52_JOURNAL_HIGH, 4); CHECK(w == J_MAGIC, "no journal at 0xEC000"); }
  if (at >= MOTA_NRF52_JOURNAL + MOTA_NRF52_FLASH_PAGE) CHECK(page_erased(MOTA_NRF52_JOURNAL), "low journal page written");

  printf("4. high request, container staged too low for the apply workspace\n");
  fresh();
  { struct mota_min m; uint32_t hi = stage(MOTA_NRF52_STAGE_TOP_HIGH); parse_mota_at(hi, &m);
    uint32_t mem = patch_memory_size(&m);                       // the workspace this delta was built for
    fresh(); g_gpregret = GPREGRET_OTA_APPLY_HIGH;
    uint32_t lo = (MOTA_NRF52_APP_BASE + mem - 2 * MOTA_NRF52_FLASH_PAGE) & ~(MOTA_NRF52_FLASH_PAGE - 1);
    CHECK(mem > 0, "patch memory_size not readable");
    if (lo < MOTA_NRF52_APP_BASE + (uint32_t)bn || lo + mn > MOTA_NRF52_STAGE_TOP_HIGH) printf("  (skipped: no room for this vector)\n");
    else {
      memcpy(FLASH + lo, mota, mn); memcpy(FLASH + lo + 8 + 229, "APRV", 4);
      CHECK(!ota_delta_check_and_apply(), "a too-low container was applied");
      CHECK(g_gpregret2_host == 0xBC, "rc %02X, want BC", g_gpregret2_host);
      CHECK(app_is_old(), "app was modified");
      CHECK(page_erased(MOTA_NRF52_JOURNAL_HIGH), "journal page written");
      CHECK(!g_committed, "settings were touched");
      CHECK(memcmp(FLASH + lo + 8 + 229, "\0\0\0\0", 4) == 0, "approval not consumed");
    } }

  printf("5. journal-looking ExtraFS data at 0xEC000 (companion)\n");
  fresh(); extrafs_pattern();
  { uint32_t h[5] = { J_MAGIC, 0xD5000u, 0x11111111u, 0x22222222u, 0xFFFFFFFFu };
    memcpy(FLASH + MOTA_NRF52_JOURNAL_HIGH, h, sizeof h); }
  memcpy(SNAP, FLASH, FLASH_LEN);
  CHECK(!ota_delta_resume(), "resumed from ExtraFS data");
  CHECK(g_gpregret2_host == 0xBA, "rc %02X, want BA", g_gpregret2_host);
  CHECK(memcmp(SNAP, FLASH, FLASH_LEN) == 0, "flash changed");

  printf("6. such a page does not block an update request (it did up to mota3.2.3)\n");
  for (int hi = 0; hi <= 1; hi++) {
    fresh(); extrafs_pattern();
    struct mota_min m;
    if (hi) for (uint32_t a = MOTA_NRF52_FS_START; a < MOTA_NRF52_FS_START_HIGH; a++) FLASH[a] = 0xFF;
    uint32_t s = stage(hi ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP); use_layout(hi);
    if (s < MOTA_NRF52_APP_BASE + (uint32_t)bn || !parse_mota_at(s, &m) || s - MOTA_NRF52_APP_BASE < patch_memory_size(&m)) {
      printf("  (%s: skipped, too large)\n", hi ? "high" : "low"); continue;
    }
    uint32_t h[5] = { J_MAGIC, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu };
    memcpy(FLASH + MOTA_NRF52_JOURNAL_HIGH, h, sizeof h);
    memcpy(SNAP, FLASH, FLASH_LEN);
    g_gpregret = hi ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY;
    CHECK(!ota_delta_resume(), "resumed from it");                // main.c: before the DFU decision...
    CHECK(ota_delta_check_and_apply(), "%s: request not applied (rc %02X)", hi ? "high" : "low", g_gpregret2_host);   // ...then this
    CHECK(app_is_new(), "app is not the new image");
    if (!hi) CHECK(memcmp(SNAP + MOTA_NRF52_FS_START, FLASH + MOTA_NRF52_FS_START, MOTA_NRF52_FS_START_HIGH - MOTA_NRF52_FS_START) == 0, "ExtraFS written");
  }

  printf("%s\n", fails ? "FAIL" : "PASS: each request stays in its own layout");
  return fails ? 1 : 0;
}
