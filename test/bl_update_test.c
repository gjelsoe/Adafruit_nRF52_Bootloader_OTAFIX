// Bootloader images over OTA (codec 5): runs the REAL ota_delta_check_and_apply() on a RAM flash that holds
// the whole chip (app, staging, the running bootloader at 0xF4000) with a stubbed MBR COPY_BL.
//
//   bl_update_test <bootloader_region.img> [package.mota]
//
// With a package (e.g. built by the push page from a bootloader .hex/.uf2), it is staged as-is in both layouts
// and must be handed to the MBR, leaving exactly its image in the bootloader region.
//
// The image is a real bootloader region (0xF4000..0xFE000) with the extended capability marker. The "new"
// bootloader is the same image with one byte changed in its unused 0xFF gap (a different image, same board).
// Containers are built here: the bootloader parses only the fixed manifest fields it needs and the trailer,
// and checks image_hash itself; the merkle tree and signature are the app's job (not checked here).
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ota_layout.h"

#define FLASH_LEN 0x100000u
static uint8_t  FLASH[FLASH_LEN];
static uint32_t g_gpregret; static uint16_t g_bank0, g_crc; static uint32_t g_size; static int g_committed;

void     otah_read(uint32_t a, void* d, uint32_t n)        { memcpy(d, FLASH + a, n); }
const uint8_t* otah_ptr(uint32_t a)                        { return FLASH + a; }
void     otah_erase(uint32_t page)                         { memset(FLASH + page, 0xFF, MOTA_NRF52_FLASH_PAGE); }
void     otah_write_words(uint32_t a, const uint32_t* s, uint32_t nw) {
  uint32_t* d = (uint32_t*)(FLASH + a); for (uint32_t i = 0; i < nw; i++) d[i] &= s[i];
}
uint32_t otah_gpregret_get(void)                           { return g_gpregret; }
void     otah_gpregret_set(uint32_t v)                     { g_gpregret = v; }
uint16_t otah_crc16(uint32_t a, uint32_t len)              { (void)a; (void)len; return 0x1234; }
void otah_settings_commit(uint16_t b, uint16_t c, uint32_t s) { g_bank0 = b; g_crc = c; g_size = s; g_committed = 1; }

// The MBR: on success it copies, starts the new bootloader and never returns (longjmp back to the test).
static jmp_buf  g_mbr_jmp; static int g_mbr_calls; static uint32_t g_mbr_src, g_mbr_words, g_mbr_fail;
uint32_t otah_mbr_copy_bl(uint32_t src, uint32_t words) {
  g_mbr_calls++; g_mbr_src = src; g_mbr_words = words;
  if (g_mbr_fail) return g_mbr_fail;
  memmove(FLASH + MOTA_NRF52_BL_START, FLASH + src, words * 4);
  longjmp(g_mbr_jmp, 1);
}

#include "ota_delta.c"

static uint8_t cur[MOTA_NRF52_BL_IMAGE_SIZE], nxt[MOTA_NRF52_BL_IMAGE_SIZE];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static void wr32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// A format-3 container for a bootloader image: fixed manifest, zero leaves (not checked here), payload =
// pad + image, trailer. Staged as the app does: bottom-aligned below `top`, approved. Returns its address.
struct opts { int not_full, bad_pad, short_payload, bad_hash, approve; };
static uint32_t stage_bl(const uint8_t* image, uint32_t top, struct opts o) {
  const uint32_t bsl = 10, psz = MOTA_BL_IMAGE_PAD + MOTA_NRF52_BL_IMAGE_SIZE - (o.short_payload ? 4 : 0);
  const uint32_t bc = (psz + (1u << bsl) - 1) >> bsl;
  const uint32_t total = 8 + MOTA_MFL + bc * 8 + psz + 5;
  uint8_t* c = calloc(1, total);
  memcpy(c, MAGIC, 4); wr32(c + 4, total);
  uint8_t* mf = c + 8;
  mf[0] = MOTA_FORMAT_VER; mf[1] = o.not_full ? 0 : MFLAG_FULL;
  wr32(mf + 3, 0x5D3180AEu);                       // target: not checked by the bootloader
  wr32(mf + 11, MOTA_NRF52_BL_IMAGE_SIZE); wr32(mf + 15, psz); mf[19] = (uint8_t)bsl;
  sha256_ctx_t h; uint8_t d[32]; sha256_init(&h); sha256_update(&h, image, MOTA_NRF52_BL_IMAGE_SIZE); sha256_final(&h, d);
  if (o.bad_hash) d[5] ^= 1;
  memcpy(mf + 28, d, 32); mf[92] = MOTA_CODEC_BL_IMAGE;
  if (o.approve) memcpy(mf + 229, APRV, 4); else memset(mf + 229, 0xFF, 4);
  uint8_t* pl = mf + MOTA_MFL + bc * 8;
  memset(pl, o.bad_pad ? 0x5A : 0, MOTA_BL_IMAGE_PAD);
  memcpy(pl + MOTA_BL_IMAGE_PAD, image, psz - MOTA_BL_IMAGE_PAD);
  memcpy(pl + psz, TRAILER, 5);
  uint32_t at = (uint32_t)((top - total) & ~(MOTA_NRF52_FLASH_PAGE - 1));
  memcpy(FLASH + at, c, total); free(c);
  return at;
}

static uint32_t marker_off(const uint8_t* img) {
  for (uint32_t i = 0; i + 8 <= MOTA_NRF52_BL_IMAGE_SIZE; i++) if (memcmp(img + i, "MOTABLDR", 8) == 0) return i;
  return 0;
}

static void fresh(void) {
  memset(FLASH, 0xFF, FLASH_LEN);
  for (uint32_t a = MOTA_NRF52_APP_BASE; a < MOTA_NRF52_APP_BASE + 0x1000; a++) FLASH[a] = (uint8_t)(a * 13);
  memcpy(FLASH + MOTA_NRF52_BL_START, cur, sizeof(cur));
  g_gpregret = 0; g_gpregret2_host = 0; g_committed = 0; g_mbr_calls = 0; g_mbr_fail = 0;
}
static uint32_t app_sum(void) { uint32_t s = 0; for (uint32_t a = 0; a < 0xF4000; a += 64) s = s * 31 + FLASH[a + 7]; return s; }

// Run one request. Returns 1 if the MBR copied (did not return), 0 if the apply returned.
static int run(uint32_t req) {
  g_gpregret = req;
  if (setjmp(g_mbr_jmp)) return 1;
  ota_delta_check_and_apply();
  return 0;
}

static void expect_refused(const char* what, const uint8_t* image, struct opts o, uint32_t rc) {
  printf("%s\n", what);
  fresh(); o.approve = 1; uint32_t at = stage_bl(image, MOTA_NRF52_STAGE_TOP, o); uint32_t s0 = app_sum();
  CHECK(!run(GPREGRET_OTA_APPLY), "the MBR was asked to copy");
  CHECK(g_gpregret2_host == rc, "rc %02X, want %02X", g_gpregret2_host, rc);
  CHECK(memcmp(FLASH + MOTA_NRF52_BL_START, cur, sizeof(cur)) == 0, "bootloader region changed");
  CHECK(app_sum() == s0 && !g_committed, "app or settings touched");
  CHECK(memcmp(FLASH + at + 8 + 229, "\0\0\0\0", 4) == 0, "approval not consumed");
}

int main(int argc, char** argv) {
  if (argc != 2 && argc != 3) { fprintf(stderr, "usage: bl_update_test <bootloader_region.img> [package.mota]\n"); return 2; }
  FILE* f = fopen(argv[1], "rb");
  if (!f || fread(cur, 1, sizeof(cur), f) != sizeof(cur)) { fprintf(stderr, "cannot read %s\n", argv[1]); return 2; }
  fclose(f);
  uint32_t mo = marker_off(cur);
  if (!mo) { fprintf(stderr, "no MOTABLDR marker in the image\n"); return 2; }
  memcpy(nxt, cur, sizeof(nxt)); nxt[0xFDB00 - MOTA_NRF52_BL_START] ^= 0x01;   // unused 0xFF gap before the config
  printf("bootloader image: marker at 0x%X, board %.24s, SD %04X\n", MOTA_NRF52_BL_START + mo,
         (const char*)cur + mo + 24, (unsigned)(cur[mo + 16] | cur[mo + 17] << 8));

  struct opts ok = { 0 }; ok.approve = 1;
  for (int high = 0; high <= 1; high++) {
    printf("%s layout: a new bootloader is handed to the MBR\n", high ? "high" : "low");
    fresh(); uint32_t at = stage_bl(nxt, high ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP, ok);
    uint32_t s0 = app_sum();
    CHECK(run(high ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY), "the MBR was not asked (rc %02X)", g_gpregret2_host);
    CHECK(g_mbr_calls == 1 && g_mbr_words == MOTA_NRF52_BL_IMAGE_SIZE / 4, "copy %d call(s), %u words", g_mbr_calls, g_mbr_words);
    CHECK((g_mbr_src & 3u) == 0, "source 0x%X not word aligned", g_mbr_src);
    CHECK(memcmp(FLASH + MOTA_NRF52_BL_START, nxt, sizeof(nxt)) == 0, "bootloader region is not the new image");
    CHECK(app_sum() == s0 && !g_committed, "app or settings touched");
    CHECK(memcmp(FLASH + at + 8 + 229, "\0\0\0\0", 4) == 0, "approval not consumed before the copy");
    CHECK(g_gpregret2_host == 0xC0, "rc %02X, want C0", g_gpregret2_host);
  }

  printf("not approved: nothing happens\n");
  { fresh(); struct opts o = { 0 }; stage_bl(nxt, MOTA_NRF52_STAGE_TOP, o);
    CHECK(!run(GPREGRET_OTA_APPLY) && g_gpregret2_host == 0xB2 && !g_mbr_calls, "rc %02X", g_gpregret2_host); }

  printf("the MBR refuses: boot on, rc C3\n");
  { fresh(); stage_bl(nxt, MOTA_NRF52_STAGE_TOP, ok); g_mbr_fail = 7;
    CHECK(!run(GPREGRET_OTA_APPLY) && g_gpregret2_host == 0xC3, "rc %02X", g_gpregret2_host); }

  expect_refused("same bootloader as running: C4", cur, ok, 0xC4);
  { struct opts o = ok; o.bad_hash = 1;      expect_refused("image hash wrong: C1", nxt, o, 0xC1); }
  { struct opts o = ok; o.bad_pad = 1;       expect_refused("pad not zero: C1", nxt, o, 0xC1); }
  { struct opts o = ok; o.short_payload = 1; expect_refused("payload size wrong: C1", nxt, o, 0xC1); }
  { struct opts o = ok; o.not_full = 1;      expect_refused("not flagged FULL: C1", nxt, o, 0xC1); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); wr32(b + 4, 0x00027001u);   // reset vector in the app
    expect_refused("reset vector outside the bootloader: C1", b, ok, 0xC1); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); memcpy(b + mo + 24, "heltec_t114", 12);   // same USB ids, other board
    expect_refused("other board: C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo + 16] ^= 0x01;         // other SoftDevice
    expect_refused("other SoftDevice: C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo + 12] &= (uint8_t)~MOTA_BL_FEAT_EXT;
    expect_refused("marker without board/SoftDevice fields: C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo + 10] &= (uint8_t)~(1u << 2);
    expect_refused("new bootloader could not apply in-place deltas: C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo + 10] &= (uint8_t)~(1u << 5);
    expect_refused("new bootloader could not take the next bootloader: C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo + 10] = 0x05; b[mo + 12] = 0x0E;   // QSPI|CEILING|BOOT
    expect_refused("other OTAFIX fork's marker (byte 12 = storage flags): C2", b, ok, 0xC2); }
  { static uint8_t b[sizeof(nxt)]; memcpy(b, nxt, sizeof b); b[mo] = 'X';
    expect_refused("no capability marker (stock bootloader): C2", b, ok, 0xC2); }

  if (argc == 3) {
    FILE* g = fopen(argv[2], "rb");
    static uint8_t pkg[64 * 1024]; size_t n = g ? fread(pkg, 1, sizeof pkg, g) : 0; if (g) fclose(g);
    const uint32_t bc = (MOTA_BL_IMAGE_PAD + MOTA_NRF52_BL_IMAGE_SIZE + 1023) / 1024;
    const uint8_t* want = pkg + 8 + MOTA_MFL + bc * 8 + MOTA_BL_IMAGE_PAD;
    if (n != 8 + MOTA_MFL + bc * 8 + MOTA_BL_IMAGE_PAD + MOTA_NRF52_BL_IMAGE_SIZE + 5) { printf("FAIL: %s is not a bootloader package\n", argv[2]); return 1; }
    for (int high = 0; high <= 1; high++) {
      printf("%s (%s layout): handed to the MBR\n", argv[2], high ? "high" : "low");
      fresh();
      const uint32_t at = ((high ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP) - (uint32_t)n) & ~(MOTA_NRF52_FLASH_PAGE - 1);
      memcpy(FLASH + at, pkg, n); memcpy(FLASH + at + 8 + 229, APRV, 4);   // approved, as the app does
      if (memcmp(want, cur, sizeof(cur)) == 0) { printf("  (same image as the running one: expecting C4)\n");
        CHECK(!run(high ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY) && g_gpregret2_host == 0xC4, "rc %02X", g_gpregret2_host); continue; }
      CHECK(run(high ? GPREGRET_OTA_APPLY_HIGH : GPREGRET_OTA_APPLY), "not copied (rc %02X)", g_gpregret2_host);
      CHECK(memcmp(FLASH + MOTA_NRF52_BL_START, want, MOTA_NRF52_BL_IMAGE_SIZE) == 0, "region is not the package image");
    }
  }

  printf("%s\n", fails ? "FAIL" : "PASS: bootloader images are copied only when they fit this board");
  return fails ? 1 : 0;
}
