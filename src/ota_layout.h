// Shared OTA flash-layout constants for the MeshCore `.mota` delta-apply path on nRF52840 (RAK4631).
// SINGLE SOURCE OF TRUTH — keep byte-identical with MeshCore src/helpers/ota/OtaFlashLayout_nrf52.h.
//
// The running app lives at the SoftDevice end (APP_BASE) up to the primary LittleFS region at
// FS_START. MeshCore stages a verified+approved `.mota` in the free flash below FS_START; on the next
// boot the bootloader scans [APP_BASE, FS_START) for it and applies it in place. APP_BASE here is the
// nominal S140 value; the bootloader itself uses the runtime DFU_BANK_0_REGION_START (== CODE_REGION_1
// _START) so it tracks the actual SoftDevice — the two must agree on a given device.

#ifndef OTA_LAYOUT_H_
#define OTA_LAYOUT_H_

#define MOTA_NRF52_APP_BASE    0x00026000u   // S140 end (== CODE_REGION_1_START on RAK4631)
// Scan/workspace ceiling: below the lowest FS region. Companion builds put ExtraFS at 0xD4000; the
// repeater leaves 0xD4000..0xED000 free. 0xD4000 is the safe universal ceiling for all RAK4631 roles.
#define MOTA_NRF52_FS_START    0x000D4000u
#define MOTA_NRF52_FLASH_PAGE  4096u

// Apply journal: the last page below FS_START is owned by the bootloader. It records which `.mota` is being
// applied and which detools in-place steps are done (one bit cleared per step, NOR-safe, no erase during
// the apply), so a power loss mid-apply RESUMES on the next boot instead of leaving a half-patched app.
// The app stages its `.mota` strictly below it (MOTA_NRF52_STAGE_TOP). Backward compatible: an older app
// that stages up to FS_START always overlaps this page, so this bootloader refuses that container (safe,
// nothing applied); an older bootloader just scans below FS_START and finds the new app's container.
#define MOTA_NRF52_JOURNAL     (MOTA_NRF52_FS_START - MOTA_NRF52_FLASH_PAGE)   // 0xD3000
#define MOTA_NRF52_STAGE_TOP   MOTA_NRF52_JOURNAL

// GPREGRET value MeshCore writes (then resets) to ask the bootloader to apply a staged `.mota`.
// Distinct from the Adafruit DFU magics (0x57 UF2, 0x4E serial, 0xA8 OTA-BLE) so it never enters DFU.
#define GPREGRET_OTA_APPLY     0x6Au

// High staging layout (MOTA_BL_FEAT_HIGH_STAGE). Repeater and sensor builds keep 0xD4000..0xED000 free (no
// ExtraFS; InternalFS starts at 0xED000), so their app may stage up to the page below InternalFS and ask for
// the apply with GPREGRET_OTA_APPLY_HIGH. Same rules as above, one level up: the journal is the last page
// below FS_START_HIGH and containers end at/below it. The bootloader cannot see the build's role, so it uses
// this layout ONLY when the app asks for it (GPREGRET_OTA_APPLY_HIGH) or a high journal is already active.
// Companion builds (ExtraFS at 0xD4000) never ask, so their ExtraFS is never scanned for an apply, erased or
// written. A low request (0x6A) keeps the low layout exactly as before.
#define MOTA_NRF52_FS_START_HIGH   0x000ED000u                                          // InternalFS start
#define MOTA_NRF52_JOURNAL_HIGH    (MOTA_NRF52_FS_START_HIGH - MOTA_NRF52_FLASH_PAGE)    // 0xEC000
#define MOTA_NRF52_STAGE_TOP_HIGH  MOTA_NRF52_JOURNAL_HIGH
#define GPREGRET_OTA_APPLY_HIGH    0x6Bu

// Bootloader region (nRF52840 Adafruit layout) — what a bootloader image (codec 5, ota_bl_info.h) replaces:
// [BL_START, BL_END) incl. the board config at 0xFDC00; BL_END is the MBR parameter page.
#define MOTA_NRF52_BL_START        0x000F4000u
#define MOTA_NRF52_BL_END          0x000FE000u
#define MOTA_NRF52_BL_IMAGE_SIZE   (MOTA_NRF52_BL_END - MOTA_NRF52_BL_START)          // 40 KB

#endif // OTA_LAYOUT_H_
