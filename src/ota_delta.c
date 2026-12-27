// MeshCore `.mota` delta-apply for the nRF52 bootloader (single-slot, detools in-place).
// See ota_delta.h for the contract. Compiles for the device (nrfx/SDK) and for a host test harness
// (OTA_DELTA_HOST_TEST: the test TU provides the otah_* flash/settings/gpregret stubs + crc16).
#include "ota_delta.h"
#include "ota_layout.h"
#include "ota_bl_info.h"
#include "ota_lzma.h"
#include "detools/detools.h"
#include <string.h>
#include <stdint.h>

#ifdef OTA_DELTA_HOST_TEST            // the device build gets these from board.h / the Makefile
  #ifndef MOTA_BOARD_NAME
    #define MOTA_BOARD_NAME       "heltec_t096"
  #endif
  #ifndef MOTA_RELEASE
    #define MOTA_RELEASE          0x0324
  #endif
  #ifndef MOTA_SD_VERSION
    #define MOTA_SD_VERSION       0x0611
  #endif
  #ifndef MK_BOOTLOADER_VERSION
    #define MK_BOOTLOADER_VERSION ((0 << 16) + (9 << 8) + 2)
  #endif
#else
  #include "nrf_mbr.h"                // SD_MBR_COMMAND_COPY_BL (bootloader images, codec 5)
#endif

// Capability marker the running MeshCore app scans for (see ota_bl_info.h). `used` + the reference in
// ota_delta_check_and_apply() keep it through -ffunction/data-sections, --gc-sections and -flto.
__attribute__((used)) const mota_bl_info_t g_mota_bl_info = {
  { MOTA_BL_MAGIC0, MOTA_BL_MAGIC1, MOTA_BL_MAGIC2, MOTA_BL_MAGIC3,
    MOTA_BL_MAGIC4, MOTA_BL_MAGIC5, MOTA_BL_MAGIC6, MOTA_BL_MAGIC7 },
  MOTA_BL_APPLY_ABI,
  // in-place deltas: plain (codec 2), LZMA-wrapped (codec 4); bootloader images (codec 5)
  (uint16_t)((1u << 2) | (1u << 4) | (1u << MOTA_CODEC_BL_IMAGE)),
  MOTA_BL_FEAT_JOURNAL | MOTA_BL_FEAT_HIGH_STAGE | MOTA_BL_FEAT_EXT,
  { 0, 0, 0 },
  MOTA_SD_VERSION,
  MOTA_RELEASE,                                         // from the Makefile: the "-motaX.Y.Z" in the git tag
  MK_BOOTLOADER_VERSION,
  MOTA_BOARD_NAME,                                      // from the Makefile: BOARD
};
_Static_assert(sizeof(MOTA_BOARD_NAME) <= MOTA_BL_BOARD_LEN, "board name too long for the marker");

// ---- `.mota` / EndF on-wire constants (mirror of src/helpers/ota/OtaFormat.h, C-friendly) ---------
static const uint8_t MAGIC[4]    = { 'm','O','T','A' };
static const uint8_t TRAILER[5]  = { 'v','k','4','9','6' };
static const uint8_t ENDF[4]     = { 'E','n','d','F' };
static const uint8_t APRV[4]     = { 'A','P','R','V' };
#define ENDF_LEN          56u    // fixed trailer: marker(4)+body_len(4)+body_hash8(8)+fw_ver(4)+target(4)+hw_id(32)
#define MOTA_FORMAT_VER   3u     // .mota format this bootloader parses (fixed layout v3)
#define MOTA_HASH_LEN     8u     // merkle leaf/node/root digest length (sha2-256:8)
#define MOTA_MFL          233u   // fixed manifest-minus-leaves length (head 125 + base_hash 8 + signer 32 + sig 64 + approval 4)
#define MFLAG_FULL        0x01u
#define MFLAG_SIGNED      0x02u
#define CODEC_INPLACE     2u
#define CODEC_INPLACE_LZMA 4u    // the same detools in-place patch, wrapped in "LZMA alone" (ota_lzma.h)
#define codec_ok(c)       ((c) == CODEC_INPLACE || (c) == CODEC_INPLACE_LZMA)
#define PAGE              MOTA_NRF52_FLASH_PAGE

// ---- platform flash / settings / gpregret abstraction --------------------------------------------
#ifdef OTA_DELTA_HOST_TEST
  extern void     otah_read(uint32_t addr, void* dst, uint32_t n);
  extern void     otah_erase(uint32_t page_addr);
  extern void     otah_write_words(uint32_t addr, const uint32_t* src, uint32_t nwords);
  extern uint32_t otah_gpregret_get(void);
  extern void     otah_gpregret_set(uint32_t v);
  extern uint16_t otah_crc16(uint32_t addr, uint32_t len);
  extern void     otah_settings_commit(uint16_t bank0, uint16_t crc, uint32_t size);
  #define APP_BASE        MOTA_NRF52_APP_BASE
  extern const uint8_t* otah_ptr(uint32_t addr);
  static void     fl_read(uint32_t a, void* d, uint32_t n)            { otah_read(a, d, n); }
  static const volatile uint8_t* fl_ptr(uint32_t a)                  { return otah_ptr(a); }
  extern uint32_t otah_mbr_copy_bl(uint32_t src, uint32_t words);    // test: records/performs the copy
  static uint32_t mbr_copy_bl(uint32_t src, uint32_t words)          { return otah_mbr_copy_bl(src, words); }
  static void     fl_erase(uint32_t page)                            { otah_erase(page); }
  static void     fl_write_words(uint32_t a, const uint32_t* s, uint32_t nw) { otah_write_words(a, s, nw); }
  static uint32_t gpregret_get(void)                                 { return otah_gpregret_get(); }
  static void     gpregret_set(uint32_t v)                           { otah_gpregret_set(v); }
  static uint32_t g_gpregret2_host;                                  // diag code, readable by the host tests
  static void     gpregret2_set(uint32_t v)                          { g_gpregret2_host = v; }
  static void     wdt_feed(void)                                     {}
  static uint16_t crc16_region(uint32_t a, uint32_t len)             { return otah_crc16(a, len); }
#else
  #include "nrf.h"
  #include "nrfx_nvmc.h"
  #include "crc16.h"
  #include "bootloader_types.h"
  #include "bootloader_settings.h"
  #include "dfu_types.h"
  #define APP_BASE        ((uint32_t)DFU_BANK_0_REGION_START)
  // Read flash through a VOLATILE pointer. In-place apply WRITES flash (nrfx_nvmc_words_write) and then
  // READS IT BACK here (decode readback + the post-apply sha256). Those touch the same flash through two
  // different pointer provenances (an integer-cast read pointer vs the nrfx write), so whole-program -flto
  // alias analysis concludes they can't alias and caches/reorders a STALE read — the post-check then hashes
  // pre-decode bytes -> mismatch -> apply silently refused. (-fno-strict-aliasing does NOT help: this is
  // provenance, not type-based aliasing.) The host harness can't reproduce it: there read+write hit the
  // same C array, an obvious alias. volatile forces the actual load each time.
  static void     fl_read(uint32_t a, void* d, uint32_t n) {
    const volatile uint8_t* s = (const volatile uint8_t*)(uintptr_t)a; uint8_t* o = (uint8_t*)d;
    for (uint32_t i = 0; i < n; i++) o[i] = s[i];
  }
  static const volatile uint8_t* fl_ptr(uint32_t a)                  { return (const volatile uint8_t*)(uintptr_t)a; }
  _Static_assert(MOTA_NRF52_BL_START == BOOTLOADER_REGION_START &&
                 MOTA_NRF52_BL_END == BOOTLOADER_MBR_PARAMS_PAGE_ADDRESS, "bootloader region (ota_layout.h)");
  // Ask the MBR to replace the bootloader with `words` words from `src` (power-safe: the MBR keeps the request
  // in its parameter page and finishes after a reset). On success it does not return: it starts the new one.
  static uint32_t mbr_copy_bl(uint32_t src, uint32_t words) {
    sd_mbr_command_t c;
    c.command = SD_MBR_COMMAND_COPY_BL;
    c.params.copy_bl.bl_src = (uint32_t*)(uintptr_t)src;
    c.params.copy_bl.bl_len = words;
    return sd_mbr_command(&c);
  }
  static void     fl_erase(uint32_t page)                            { nrfx_nvmc_page_erase(page); }
  static void     fl_write_words(uint32_t a, const uint32_t* s, uint32_t nw) { nrfx_nvmc_words_write(a, s, nw); }
  static uint32_t gpregret_get(void)                                 { return NRF_POWER->GPREGRET; }
  static void     gpregret_set(uint32_t v)                           { NRF_POWER->GPREGRET = v; }
  // Diagnostic: stash an apply bail/progress code in GPREGRET2 (retained across the boot to the app, which
  // reads it back). SD is off in the bootloader, so a direct write is fine.
  static void     gpregret2_set(uint32_t v)                          { NRF_POWER->GPREGRET2 = v; }
  // A watchdog the app started keeps running through the reset into the bootloader (nRF52 WDT can't be
  // stopped). A long in-place apply must not be killed by it; feed every enabled reload register per step.
  static void     wdt_feed(void) {
    if (!NRF_WDT->RUNSTATUS) return;
    for (int i = 0; i < 8; i++) if (NRF_WDT->RREN & (1u << i)) NRF_WDT->RR[i] = WDT_RR_RR_Reload;
  }
  static uint16_t crc16_region(uint32_t a, uint32_t len)             { return crc16_compute((const uint8_t*)(uintptr_t)a, len, NULL); }
  static void otah_settings_commit(uint16_t bank0, uint16_t crc, uint32_t size) {
    bootloader_settings_t s; const bootloader_settings_t* cur;
    bootloader_util_settings_get(&cur); memcpy(&s, cur, sizeof(s));
    s.bank_0 = bank0; s.bank_0_crc = crc; s.bank_0_size = size;
    nrfx_nvmc_page_erase(BOOTLOADER_SETTINGS_ADDRESS);
    nrfx_nvmc_words_write(BOOTLOADER_SETTINGS_ADDRESS, (const uint32_t*)&s, sizeof(s) / 4);
  }
  #define BANK_VALID_APP_V  0x01u
#endif
#ifdef OTA_DELTA_HOST_TEST
  #define BANK_VALID_APP_V  0x01u
#endif
#define BANK_INVALID_APP_V  0xFFu   // anything but BANK_VALID_APP: bootloader_app_is_valid() refuses to jump

#include "sha256.h"

static uint32_t rd_u32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Tiny bounds-checked cursor so the manifest is parsed by reading each field by name in order, instead of
// hand-computed offsets (mirrors MeshCore's OtaByteIO.h ByteReader). Any over-read flips ok=0.

static void sha256_region(uint32_t addr, uint32_t len, uint8_t out[32]) {
  sha256_ctx_t c; sha256_init(&c);
  uint8_t buf[256];
  while (len) { uint32_t n = len < sizeof(buf) ? len : sizeof(buf); fl_read(addr, buf, n); sha256_update(&c, buf, n); addr += n; len -= n; }
  sha256_final(&c, out);
}

// ---- coherent single-page write-back cache (in-place reads back shifted data it just wrote) -------
static uint8_t  g_cache[PAGE];
static uint32_t g_cache_page;                   // page-aligned addr; 0 == INVALID (no app page is at 0)
static int      g_cache_dirty;

static void cache_flush(void) {
  if (!g_cache_page) return;
  if (g_cache_dirty) { fl_erase(g_cache_page); fl_write_words(g_cache_page, (const uint32_t*)g_cache, PAGE / 4); }
  g_cache_page = 0; g_cache_dirty = 0;
}
static void cache_use(uint32_t page) {
  if (g_cache_page == page) return;
  cache_flush();
  g_cache_page = page; g_cache_dirty = 0;
  fl_read(page, g_cache, PAGE);
}
static void cread(uint32_t addr, uint8_t* dst, uint32_t n) {     // coherent read (overlay dirty page)
  fl_read(addr, dst, n);
  if (g_cache_page && g_cache_dirty) {
    uint32_t cs = g_cache_page, ce = g_cache_page + PAGE, a = addr, e = addr + n;
    uint32_t os = a > cs ? a : cs, oe = e < ce ? e : ce;
    if (os < oe) memcpy(dst + (os - a), g_cache + (os - cs), oe - os);
  }
}
static void cwrite(uint32_t addr, const uint8_t* src, uint32_t n) {
  while (n) {
    uint32_t page = addr & ~(PAGE - 1), off = addr - page, chunk = PAGE - off;
    if (chunk > n) chunk = n;
    cache_use(page); memcpy(g_cache + off, src, chunk); g_cache_dirty = 1;
    addr += chunk; src += chunk; n -= chunk;
  }
}
static void cerase(uint32_t addr, uint32_t n) {                  // detools calls this page-aligned
  while (n) {
    uint32_t page = addr & ~(PAGE - 1), off = addr - page, step = PAGE - off;
    if (step > n) step = n;
    if (g_cache_page == page) { memset(g_cache, 0xFF, PAGE); g_cache_dirty = 1; }
    else fl_erase(page);
    addr += step; n -= step;
  }
}

// ---- detools in-place callbacks (region addresses are 0-based; base sits at workspace offset 0) ---
static ota_lzma_t g_lz;         // codec 4: ~8.6 KB decoder state (bss); see patch_open()

struct apply_ctx {
  uint32_t patch_addr, patch_len, patch_pos;
  int lzma;                     // codec 4: the patch is read through g_lz instead of straight from flash
  uint32_t ws_lo, ws_hi;        // workspace = [ws_lo, ws_hi); ws_hi == mota start (never written)
  int step;                     // last COMPLETED step (persisted in the journal)
  int jfail;                    // journal full / write problem -> abort the apply
};

// ---- apply journal (MOTA_NRF52_JOURNAL page, bootloader-owned) ------------------------------------
// [0] "MJN2"  [4] mota_addr  [8] image_hash[0..8)  [16] DONE word (FFFFFFFF = running, 0 = finished)
// [64..PAGE) one word per step, 0 = step completed, written strictly in order: the number of leading zero
// words IS the last completed step. One word per step because the nRF52840 allows only 2 writes to a word
// between erases (nWRITE); a second write is left for a step repeated after a power cut. The page is erased
// once, at the commit point of a fresh apply, and the magic is written last: a page without it is no journal.
// ("MJNL" was the older layout with one BIT per step; its pages are ignored.)
// Active layout: low (journal 0xD3000, containers below it) or high (journal 0xEC000). Chosen per boot from
// the app's request (check_and_apply) or from whichever journal is active (resume); see ota_layout.h.
static uint32_t g_jaddr = MOTA_NRF52_JOURNAL;   // journal page
static uint32_t g_top   = MOTA_NRF52_STAGE_TOP; // a container must end at/below this
static void use_layout(int high) {
  g_jaddr = high ? MOTA_NRF52_JOURNAL_HIGH : MOTA_NRF52_JOURNAL;
  g_top   = high ? MOTA_NRF52_STAGE_TOP_HIGH : MOTA_NRF52_STAGE_TOP;
}
#define J_ADDR        g_jaddr
#define J_MAGIC       0x324E4A4Du          // "MJN2" little-endian
#define J_DONE_OFF    16u
#define J_MAP_OFF     64u
#define J_MAX_STEPS   ((PAGE - J_MAP_OFF) / 4u)   // 1008; the largest image needs about 400

static uint32_t j_word(uint32_t off) { uint32_t w; fl_read(J_ADDR + off, &w, 4); return w; }
static void     j_put(uint32_t off, uint32_t w) { fl_write_words(J_ADDR + off, &w, 1); }

// Fresh apply: (re)initialise the journal for the container at `mota_addr`.
static void j_begin(uint32_t mota_addr, const uint8_t* image_hash) {
  fl_erase(J_ADDR);
  uint32_t h[3] = { mota_addr, rd_u32(image_hash), rd_u32(image_hash + 4) };
  fl_write_words(J_ADDR + 4, h, 3);
  j_put(0, J_MAGIC);                               // last: a power cut before this leaves no journal at all
}
static void j_finish(void) { j_put(J_DONE_OFF, 0); }

// A journalled apply that has not finished: returns its `.mota` address, else 0.
static uint32_t j_active(void) {
  if (j_word(0) != J_MAGIC || j_word(J_DONE_OFF) != 0xFFFFFFFFu) return 0;
  return j_word(4);
}

static int j_steps_done(void) {
  uint32_t n = 0;
  while (n < J_MAX_STEPS && j_word(J_MAP_OFF + n * 4u) == 0) n++;   // a half-written word = not completed
  return (int)n;
}

// Persist "step s completed": zero words [done, s). Steps only ever advance by one, so this is one word.
static int j_set_steps(int done, int s) {
  if (s <= done) return 0;
  if ((uint32_t)s > J_MAX_STEPS) return -1;
  for (int k = done; k < s; k++) j_put(J_MAP_OFF + (uint32_t)k * 4u, 0);
  return 0;
}
static int dt_mr(void* a, void* dst, uintptr_t src, size_t n) {
  struct apply_ctx* c = a; uint32_t addr = c->ws_lo + (uint32_t)src;
  if (addr + n > c->ws_hi) return -DETOOLS_IO_FAILED;
  cread(addr, dst, n); return DETOOLS_OK;
}
static int dt_mw(void* a, uintptr_t dst, void* src, size_t n) {
  struct apply_ctx* c = a; uint32_t addr = c->ws_lo + (uint32_t)dst;
  if (addr + n > c->ws_hi) return -DETOOLS_IO_FAILED;
  cwrite(addr, (const uint8_t*)src, n); return DETOOLS_OK;
}
static int dt_me(void* a, uintptr_t addr0, size_t n) {
  struct apply_ctx* c = a; uint32_t addr = c->ws_lo + (uint32_t)addr0;
  if (addr + n > c->ws_hi) return -DETOOLS_IO_FAILED;
  cerase(addr, n); return DETOOLS_OK;
}
static int dt_ss(void* a, int s) {
  struct apply_ctx* c = a;
  if (s == 0) return DETOOLS_OK;     // detools' "all steps completed" reset: the DONE word marks that instead
  wdt_feed();
  cache_flush();                     // the step's writes must be in flash BEFORE we record it as done
  if (j_set_steps(c->step, s) < 0) { c->jfail = 1; return -DETOOLS_IO_FAILED; }
  c->step = s;
  return DETOOLS_OK;
}
static int dt_sg(void* a, int* s) { *s = ((struct apply_ctx*)a)->step; return DETOOLS_OK; }
static int dt_pr(void* a, uint8_t* dst, size_t n) {
  struct apply_ctx* c = a;
  if (c->patch_pos + n > c->patch_len) return -DETOOLS_IO_FAILED;
  if (c->lzma) { if (ota_lzma_read(&g_lz, dst, (uint32_t)n) != (int32_t)n) return -DETOOLS_IO_FAILED; }
  else fl_read(c->patch_addr + c->patch_pos, dst, n);
  c->patch_pos += (uint32_t)n; return DETOOLS_OK;
}

// ---- `.mota` parse (fixed fields only) + EndF base location --------------------------------------
struct mota_min {
  uint32_t total, image_size, payload_size, payload_addr, approval_addr;
  uint8_t  base_hash[8], image_hash[32], codec_id, is_full, approved;
};
static int parse_mota_at(uint32_t addr, struct mota_min* o) {
  uint8_t b[8 + MOTA_MFL];                          // MAGIC+total + the whole fixed manifest-minus-leaves
  if (addr >= g_top) return 0;
  uint32_t avail = g_top - addr;                     // a container must end below the journal page
  uint32_t hdr = avail < sizeof(b) ? avail : sizeof(b);
  if (hdr < 8 + MOTA_MFL) return 0;                 // need the whole fixed manifest in `b` (trailer read separately)
  fl_read(addr, b, hdr);
  if (memcmp(b, MAGIC, 4) != 0) return 0;
  uint32_t total = rd_u32(b + 4);
  if (total < 8 + MOTA_MFL + 5 || total > avail) return 0;
  uint8_t tr[5]; fl_read(addr + total - 5, tr, 5);
  if (memcmp(tr, TRAILER, 5) != 0) return 0;

  // Fixed-layout manifest — every field at a constant offset; base_hash/signer/signature are always
  // present (zero-filled when not applicable), so there are no conditionals (docs/ota_protocol.md §4).
  // Offsets into the manifest (mirror of OtaFormat.h MOTA_OFF_*); merkle_root, payload_hash, hw_id, signer
  // and signature are verified by the app before it approves, so they are not read here.
  const uint8_t* mf = b + 8;                        // after MAGIC + MOTA_TOTAL_SIZE (validated above)
  if (mf[0] != MOTA_FORMAT_VER) return 0;           // format_ver
  o->image_size   = rd_u32(mf + 11);
  o->payload_size = rd_u32(mf + 15);
  uint8_t bsl     = mf[19];
  memcpy(o->image_hash, mf + 28, 32);
  o->codec_id     = mf[92];
  o->is_full      = (mf[1] & MFLAG_FULL) ? 1 : 0;   // flags
  memcpy(o->base_hash, mf + 125, 8);                // base_hash (zero for full)
  o->approval_addr = addr + 8 + 229;
  o->approved = memcmp(mf + 229, APRV, 4) == 0;
  if (bsl == 0 || bsl > 24 || o->payload_size == 0) return 0;
  uint32_t bs = 1u << bsl, bc = (o->payload_size + bs - 1) / bs;
  uint32_t off = 8 + MOTA_MFL + bc * MOTA_HASH_LEN; // leaves[] then payload
  o->payload_addr = addr + off;
  o->total = total;
  if (off + o->payload_size + 5 != total) return 0; // payload must end exactly at the trailer
  return 1;
}

// Scan page boundaries for a valid `.mota`, returning the HIGHEST one (closest to FS_START).
//
// Direction matters for safety. The app stages the container bottom-aligned and writes [write_start,
// FS_START) contiguously (0xFF-padding the tail up to FS_START), so the *current* `.mota` is always the
// highest in flash; a leftover from a prior, differently-sized fetch sits strictly BELOW it (a larger
// new fetch overwrites everything from its lower start up to FS_START). Scanning top-down therefore
// returns the current container and never stops on a stale one — and the caller's APRV check is applied
// to THAT (highest) container only, so a stale lower `.mota` is never applied even if it is still
// approved. (EndF is the mirror image: the app image grows up from APP_BASE, so the current trailer is
// the LOWEST valid marker and find_body_len scans bottom-up. Each marker is scanned from the end where
// the current one is encountered first.)
#define MOTA_MIN_LEN  (8 + MOTA_MFL + 5)
static uint32_t scan_mota(struct mota_min* o) {
  uint32_t top = (g_top - MOTA_MIN_LEN) & ~(PAGE - 1);
  for (uint32_t a = top + PAGE; a > APP_BASE; ) {        // walk page boundaries high -> low
    a -= PAGE;
    uint8_t m4[4]; fl_read(a, m4, 4);
    if (memcmp(m4, MAGIC, 4) == 0 && parse_mota_at(a, o)) return a;
  }
  return 0;
}

// Locate the running image's EndF trailer (= body_len) by scanning bottom-up for the self-validating
// marker (mirrors the app's FirmwareInfo::find_self_firmware). We deliberately do NOT trust
// bootloader_settings.bank_0_size: the UF2 flasher does not set it to the exact EndF-inclusive image
// size, so trusting it makes a freshly UF2-flashed app fail the base check and silently refuse its first
// OTA update. Bottom-up returns the CURRENT (lowest) trailer; a stale one from a prior larger image sits
// above it and is never reached. No hash check is needed here: the caller immediately recomputes
// sha256(body) and compares it to the delta's base_hash, so a (vanishingly unlikely) coincidental "EndF"
// just fails that gate and the update is refused — never misapplied. Byte-by-byte (like the app) so no
// body_len alignment is assumed; the scan stops at the first match (the current image's trailer).
static int find_body_len(uint32_t* body_len_out) {
  for (uint32_t off = 0; off + ENDF_LEN <= MOTA_NRF52_FS_START - APP_BASE; off++) {
    uint8_t e[8];
    fl_read(APP_BASE + off, e, 8);                  // marker(4) + body_len(4)
    if (memcmp(e, ENDF, 4) == 0 && rd_u32(e + 4) == off) { *body_len_out = off; return 1; }
  }
  return 0;
}

// ---- codec 4: the detools patch is the decoded "LZMA alone" stream of the payload -----------------------
// (Re)start reading the detools patch of `m` from its first byte. Returns its length, 0 if not usable.
static uint32_t patch_open(const struct mota_min* m) {
  if (m->codec_id != CODEC_INPLACE_LZMA) return m->payload_size;
  g_lz.src = fl_ptr(m->payload_addr); g_lz.end = g_lz.src + m->payload_size;   // memory-mapped payload
  return ota_lzma_begin(&g_lz) == 0 ? g_lz.unpacked : 0;
}

// The detools in-place patch header: [type<<4 | compression] then memory_size as a detools size varint
// (6 value bits in the first byte, 7 in each following one, bit 7 = more). Returns 0 if malformed or not an
// in-place patch (type 1), so a wrong patch is refused before the commit point instead of failing after it.
static uint32_t patch_memory_size(const struct mota_min* m) {
  uint8_t b[6]; uint32_t len = patch_open(m), n = len < sizeof(b) ? len : sizeof(b);
  if (n < 2) return 0;
  if (m->codec_id == CODEC_INPLACE_LZMA) { if (ota_lzma_read(&g_lz, b, n) != (int32_t)n) return 0; }
  else fl_read(m->payload_addr, b, n);
  if (((b[0] >> 4) & 7) != 1) return 0;
  uint32_t i = 1, v = b[1] & 0x3fu, sh = 6;
  while (b[i] & 0x80u) {
    if (++i >= n || sh > 27) return 0;
    v |= (uint32_t)(b[i] & 0x7fu) << sh; sh += 7;
  }
  return v;
}

// Clear the approval WITHOUT erasing anything: APRV -> 00000000 only clears bits, which NOR flash allows in
// place. (The old version rewrote the whole page through the cache — erase + program — and a power cut in
// between wiped the `.mota` header itself, so the journal had nothing left to resume.) The field sits at an
// odd offset, so the (at most two) overlapping words are rewritten with just the approval bytes zeroed;
// every other bit is written back unchanged, i.e. a pure bit-clear.
static void clear_approval(const struct mota_min* o) {
  uint32_t a = o->approval_addr, e = a + 4;
  for (uint32_t w = a & ~3u; w < e; w += 4) {
    uint8_t b[4]; fl_read(w, b, 4);
    for (uint32_t i = 0; i < 4; i++) if (w + i >= a && w + i < e) b[i] = 0;
    uint32_t v; memcpy(&v, b, 4);
    fl_write_words(w, &v, 1);
  }
}

// Run (or resume) the in-place decode of the container at mota_addr, verify, and commit. The journal is
// already active. Returns true on success (settings valid, journal DONE); false leaves the settings invalid
// (-> DFU) and the journal DONE, so a failed apply never loops.
static bool run_apply(uint32_t mota_addr, const struct mota_min* m, int resume) {
  struct apply_ctx c;
  c.patch_addr = m->payload_addr; c.patch_len = patch_open(m); c.patch_pos = 0;
  c.lzma = m->codec_id == CODEC_INPLACE_LZMA;
  if (!c.patch_len) { gpregret2_set(0xBD); j_finish(); return false; }   // LZMA header not usable
  c.ws_lo = APP_BASE; c.ws_hi = mota_addr;                     // workspace stays strictly below the mota
  c.step = resume ? j_steps_done() : 0; c.jfail = 0;
  g_cache_page = 0; g_cache_dirty = 0;
  int r = detools_apply_patch_in_place_callbacks(dt_mr, dt_mw, dt_me, dt_ss, dt_sg, dt_pr,
                                                 (size_t)c.patch_len, &c);
  cache_flush();
  if (r < 0) { gpregret2_set(c.jfail ? 0xBB : (0x90 | ((uint32_t)(-r) & 0x0F))); j_finish(); return false; }
  if ((uint32_t)r != m->image_size) { gpregret2_set(0xB6); j_finish(); return false; }   // wrong size

  uint8_t h[32];
  sha256_region(APP_BASE, m->image_size, h);
  if (memcmp(h, m->image_hash, 32) != 0) { gpregret2_set(0xB7); j_finish(); return false; }   // -> DFU

  otah_settings_commit(BANK_VALID_APP_V, crc16_region(APP_BASE, m->image_size), m->image_size);
  j_finish();                                                  // after the commit: a cut in between resumes,
  gpregret2_set(resume ? 0xB9 : 0xB8);                         // finds all steps done, re-verifies, re-commits
  return true;
}

static void keep_marker(void) {
  // Force a volatile read of the capability marker so -flto / --gc-sections cannot fold the reference away
  // and drop it — the running app scans the bootloader flash for it (ota_bl_info.h / OtaBlInfo.h).
  volatile uint8_t keep = *(const volatile uint8_t*)&g_mota_bl_info.magic[0];
  (void)keep;
}

// DIAGNOSTIC codes stashed in GPREGRET2 (the app reads them back into `ota status`):
// 0xB0 entered (pre-gate) | 0xB1 gate passed (GPREGRET was 0x6A) | 0xB2 no/unapproved mota |
// 0xB3 full/bad-codec | 0xB4 no body_len | 0xB5 base mismatch | 0x9N detools err N | 0xB6 wrong size |
// 0xB7 result-hash mismatch | 0xB8 SUCCESS | 0xB9 SUCCESS after resuming an interrupted apply |
// 0xBA journal names no valid container (abandoned -> DFU) | 0xBB journal full |
// 0xBC container staged too low (the new image would overlap it; refused before any write) |
// 0xBD codec 4 whose LZMA header this decoder cannot use (lc/lp/pb, dictionary or size) |
// codec 5 (bootloader image): 0xC0 handed to the MBR | 0xC1 image unusable (size/pad/hash/vectors) |
// 0xC2 not for this board/SoftDevice or it could not apply OTA | 0xC3 the MBR refused | 0xC4 already running.
// If status shows 0xB0 -> GPREGRET wasn't 0x6A at the bootloader.

bool ota_delta_resume(void) {
  // An apply was cut short (power loss / reset). After a power-on reset GPREGRET is gone and the approval
  // was already cleared, so the journal alone drives this. The base is partly overwritten, so there is no
  // base check: the journal binds us to the exact container (address + image_hash prefix).
  keep_marker();
  // Low journal first (every older app and every companion), then the high one (only an app that asked for
  // the high layout ever started it). Reading the high page is harmless on a companion (ExtraFS data): an
  // active journal needs the MJN2 magic, the running marker AND a valid container with the same image hash.
  uint32_t ja = 0;
  for (int high = 0; high <= 1 && !ja; high++) { use_layout(high); ja = j_active(); }
  if (!ja) return false;
  struct mota_min m;
  uint8_t jh[8]; uint32_t w0 = j_word(8), w1 = j_word(12);
  memcpy(jh, &w0, 4); memcpy(jh + 4, &w1, 4);
  if (ja < APP_BASE || ja >= g_top || (ja & (PAGE - 1)) || !parse_mota_at(ja, &m)
      || memcmp(jh, m.image_hash, 8) != 0 || m.is_full || !codec_ok(m.codec_id)) {
    gpregret2_set(0xBA);                                         // nothing applicable: give up -> DFU
    // Close a low journal so it never loops. A high one is left alone: on a companion that page is ExtraFS
    // data that only happens to look like a journal, and the bootloader must never write there. A pending
    // request is not consumed, so such a page cannot block it: check_and_apply handles it next.
    if (g_jaddr == MOTA_NRF52_JOURNAL) j_finish();
    return false;
  }
  uint32_t g = gpregret_get();
  if (g == GPREGRET_OTA_APPLY || g == GPREGRET_OTA_APPLY_HIGH) gpregret_set(0);
  return run_apply(ja, &m, 1);
}

// ---- codec 5: a bootloader image (ota_bl_info.h), copied into place by the MBR ----------------------
// Read the marker of a bootloader image in flash at [a, a + MOTA_NRF52_BL_IMAGE_SIZE). 0 if none.
static uint32_t bl_marker_at(uint32_t a) {
  const uint32_t end = a + MOTA_NRF52_BL_IMAGE_SIZE - sizeof(mota_bl_info_t);
  for (; a <= end; a++) {
    if (*fl_ptr(a) != MOTA_BL_MAGIC0) continue;
    mota_bl_info_t i; fl_read(a, &i, 8);
    if (memcmp(i.magic, g_mota_bl_info.magic, 8) == 0) return a;
  }
  return 0;
}
// Everything a bootloader image must pass before the MBR may copy it. 0 = ok, else the blrc code:
// 0xC1 not a usable image (size, pad, alignment, hash, vector table) | 0xC2 not for this board/SoftDevice or
// it could not apply OTA updates | 0xC4 identical to the running bootloader (nothing to do).
static uint32_t bl_image_check(const struct mota_min* m) {
  const uint32_t img = m->payload_addr + MOTA_BL_IMAGE_PAD;
  if (!m->is_full || m->image_size != MOTA_NRF52_BL_IMAGE_SIZE || (img & 3u)
      || m->payload_size != MOTA_BL_IMAGE_PAD + MOTA_NRF52_BL_IMAGE_SIZE) return 0xC1;
  for (uint32_t i = 0; i < MOTA_BL_IMAGE_PAD; i++) if (*fl_ptr(m->payload_addr + i)) return 0xC1;
  uint8_t h[32];
  sha256_region(img, MOTA_NRF52_BL_IMAGE_SIZE, h);
  if (memcmp(h, m->image_hash, 32) != 0) return 0xC1;
  uint32_t v[2]; fl_read(img, v, 8);                  // initial stack pointer in RAM, reset handler inside it
  if (v[0] <= 0x20000000u || v[0] > 0x20040000u || !(v[1] & 1u)
      || (v[1] & ~1u) < MOTA_NRF52_BL_START || (v[1] & ~1u) >= MOTA_NRF52_BL_END) return 0xC1;
  // the image must carry a marker for this board and SoftDevice, and keep applying OTA updates (format and
  // in-place deltas) — otherwise a node out of reach would lose its only way back
  uint32_t ma = bl_marker_at(img);
  if (!ma) return 0xC2;
  mota_bl_info_t i; fl_read(ma, &i, sizeof(i));
  // codec bits 4 and 5: byte 12 is ours (another OTAFIX fork uses the same magic with byte 12 = storage flags,
  // 0x04 = QSPI, and never sets bit 4), and the new bootloader can take the next bootloader update
  if ((i.codec_mask & ((1u << 4) | (1u << MOTA_CODEC_BL_IMAGE))) != ((1u << 4) | (1u << MOTA_CODEC_BL_IMAGE))
      || !(i.features & MOTA_BL_FEAT_EXT) || memcmp(i.board, g_mota_bl_info.board, MOTA_BL_BOARD_LEN) != 0
      || i.sd_version != g_mota_bl_info.sd_version || i.apply_abi < MOTA_FORMAT_VER
      || !(i.codec_mask & (1u << CODEC_INPLACE)) || !(i.features & MOTA_BL_FEAT_JOURNAL)) return 0xC2;
  for (uint32_t k = 0; k < MOTA_NRF52_BL_IMAGE_SIZE; k += 4) {   // identical to what runs: nothing to copy
    if (*(const volatile uint32_t*)fl_ptr(img + k) != *(const volatile uint32_t*)fl_ptr(MOTA_NRF52_BL_START + k)) return 0;
  }
  return 0xC4;
}

bool ota_delta_check_and_apply(void) {
  keep_marker();
  gpregret2_set(0xB0);
  if (ota_delta_resume()) return true;              // (normally already handled before check_dfu_mode)
  uint32_t req = gpregret_get();
  if (req != GPREGRET_OTA_APPLY && req != GPREGRET_OTA_APPLY_HIGH) return false;
  gpregret_set(0);                                  // consume the trigger so we never loop
  gpregret2_set(0xB1);
  use_layout(req == GPREGRET_OTA_APPLY_HIGH);       // the app says where it staged (ota_layout.h)

  struct mota_min m;
  uint32_t mota_addr = scan_mota(&m);
  if (!mota_addr || !m.approved) { gpregret2_set(0xB2); return false; }   // nothing staged / not approved

  if (m.codec_id == MOTA_CODEC_BL_IMAGE) {          // a new bootloader (codec 5)
    uint32_t rc = bl_image_check(&m);
    if (rc) { gpregret2_set(rc); goto reject; }
    // Consume the approval first: from here the MBR owns the copy (it finishes it after a reset); the GPREGRET
    // path never starts it again. The app is not touched.
    clear_approval(&m);
    gpregret2_set(0xC0);
    mbr_copy_bl(m.payload_addr + MOTA_BL_IMAGE_PAD, MOTA_NRF52_BL_IMAGE_SIZE / 4);
    gpregret2_set(0xC3);                            // only reached if the MBR refused: boot the app as it is
    return false;
  }

  // base check (non-destructive): the running image's body must hash to the delta's base_hash.
  // Any pre-apply rejection clears the approval (this `.mota` is not applicable) and boots normally.
  uint32_t body_len;
  uint8_t base32[32];
  if (m.is_full || !codec_ok(m.codec_id))      { gpregret2_set(0xB3); goto reject; }
  if (!find_body_len(&body_len))                { gpregret2_set(0xB4); goto reject; }
  sha256_region(APP_BASE, body_len, base32);
  if (memcmp(base32, m.base_hash, 8) != 0)      { gpregret2_set(0xB5); goto reject; }   // wrong base
  // the in-place workspace [APP_BASE, APP_BASE + memory_size) must end at/below the container it is read from;
  // a container staged lower (too large for the space above the workspace) would fail half-way -> DFU
  { uint32_t mem = patch_memory_size(&m);
    if (!mem || mota_addr - APP_BASE < mem)      { gpregret2_set(0xBC); goto reject; } }

  // ---- commit point, in this order (each step is safe to be cut after):
  //  1. journal: from here on an interruption RESUMES this container (base still intact = step 0)
  //  2. approval cleared (bit-clear, no erase): the GPREGRET path can never re-start it; the journal owns it
  //  3. settings invalid: never jump into a half-patched app (UF2 leaves crc=0, which disables the CRC
  //     check — without this a cut mid-apply booted a corrupt image)
  j_begin(mota_addr, m.image_hash);
  clear_approval(&m);
  otah_settings_commit(BANK_INVALID_APP_V, 0, 0);
  return run_apply(mota_addr, &m, 0);

reject:
  clear_approval(&m);
  return false;
}
