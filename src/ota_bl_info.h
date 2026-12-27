// MeshCore OTA bootloader capability marker.
//
// A const blob the bootloader embeds in its flash so the RUNNING app can tell, BEFORE staging+approving+
// rebooting, whether THIS bootloader can actually apply a given `.mota`. Without it the app would reboot
// into a bootloader that silently can't apply (legacy, stock Adafruit, or an OLDER OTAFIX that predates a
// `.mota` format change) and the device would just come back up unchanged.
//
// The app scans the bootloader flash region for MOTA_BL_MAGIC and reads the fields. Mirror of MeshCore's
// src/helpers/ota/OtaBlInfo.h — keep byte-identical.
#ifndef OTA_BL_INFO_H_
#define OTA_BL_INFO_H_

#include <stdint.h>

// 8-byte magic (distinctive enough that a stray match in flash is implausible).
#define MOTA_BL_MAGIC0 'M'
#define MOTA_BL_MAGIC1 'O'
#define MOTA_BL_MAGIC2 'T'
#define MOTA_BL_MAGIC3 'A'
#define MOTA_BL_MAGIC4 'B'
#define MOTA_BL_MAGIC5 'L'
#define MOTA_BL_MAGIC6 'D'
#define MOTA_BL_MAGIC7 'R'

// Highest `.mota` format_ver this bootloader's apply understands. Bump when the on-flash `.mota` layout the
// bootloader parses changes (e.g. the fixed-layout manifest). The app requires bl.apply_abi >= mota.format_ver.
#define MOTA_BL_APPLY_ABI  3u   // v3: 8-byte merkle digests + payload_hash in the fixed manifest

#define MOTA_BL_BOARD_LEN 24u

typedef struct {
  uint8_t  magic[8];     // MOTA_BL_MAGIC*
  uint16_t apply_abi;    // max .mota format_ver this bootloader can apply
  uint16_t codec_mask;   // bit i set => can apply codec_id i (in-place delta = bit 2)
  uint8_t  features;     // MOTA_BL_FEAT_* (was reserved[0], 0 in older bootloaders)
  uint8_t  reserved[3];  // 0
  // ---- valid only with MOTA_BL_FEAT_EXT (older markers end above) ----
  uint16_t sd_version;   // SoftDevice it is built for, e.g. 0x0611 = S140 6.1.1, 0x0730 = 7.3.0
  uint16_t release;      // OTAFIX "-motaX.Y.Z" release: (X << 8) | (Y << 4) | Z, e.g. 0x0324; 0 = unknown
                         // (always 0 before mota3.2.4). bl_version stays the same between such releases.
  uint32_t bl_version;   // MK_BOOTLOADER_VERSION: (major << 16) | (minor << 8) | patch
  char     board[MOTA_BL_BOARD_LEN];   // the BOARD it is built for (make BOARD=...), zero padded. Not the USB
                                       // VID/PID: boards share those (T096, T1 and T114 are all 239A:0071)
} mota_bl_info_t;

// Power-safe apply: progress is journalled at MOTA_NRF52_JOURNAL and an interrupted apply resumes on the
// next boot. The app must stage below MOTA_NRF52_STAGE_TOP (it always does from this version on).
#define MOTA_BL_FEAT_JOURNAL  0x01u
// High staging: accepts GPREGRET_OTA_APPLY_HIGH (0x6B) = a container staged below MOTA_NRF52_STAGE_TOP_HIGH
// (0xEC000) with its journal at MOTA_NRF52_JOURNAL_HIGH. Only for builds that keep 0xD4000..0xED000 free.
#define MOTA_BL_FEAT_HIGH_STAGE 0x02u
// The marker carries sd_version / bl_version / board (above). A bootloader image (codec 5) is only installed
// if ITS marker has this bit and names the same board and SoftDevice as the bootloader that installs it.
#define MOTA_BL_FEAT_EXT        0x04u

// Codec 5: the `.mota` payload is a whole bootloader region image (MOTA_NRF52_BL_IMAGE_SIZE bytes) behind
// MOTA_BL_IMAGE_PAD zero bytes. A staged container starts on a flash page and its payload at offset
// 8 + 233 + 8 * leaves, which is 1 mod 4: the pad puts the image on a word boundary, so the MBR can copy it
// (SD_MBR_COMMAND_COPY_BL) straight from the staged container. image_hash = sha256 of the image (no pad).
#define MOTA_CODEC_BL_IMAGE     5u
#define MOTA_BL_IMAGE_PAD       3u

#endif // OTA_BL_INFO_H_
