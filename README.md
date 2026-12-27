# Adafruit nRF52 Bootloader with Enhanced OTA DFU

## Changes in OTAFIX 2.3
- **ST7735 Display support**  
  Added ST7735 display driver and refactored display code to allow for configuring different display sizes at the board level.  

- **New boards**  
  Heltec T096  
  Heltec T1  
  RAK 3401  

## Changes in OTAFIX 2.2

- **Use maximum TX power for BLE**  
  Changed BLE TX power to be set to +8 for nRF52840.

- **New boards**  
  Elecrow ThinkNode M1, M3, M6  
  LilyGo T-Echo  
  Minewsemi MX25LE01  
  Seeed SenseCAP Solar Node P1

## Changes in OTAFIX 2.1

- **Defaults to OTA DFU mode**  
  When no valid application is present, the bootloader defaults to OTA DFU mode.  
  This prevents devices from becoming stuck in UF2 mode after a failed OTA update.

- **High-MTU BLE support**  
  Enables larger DFU packets for improved throughput when supported by the client.  
  The Android DFU app and [`dfu.py`](https://github.com/recrof/nrf_dfu_py) support large packets; the iOS DFU app is limited to 20-byte packets.

- **Lazy flash erase**  
  Flash pages are erased on demand during the transfer instead of upfront, significantly reducing the delay during DFU initialisation before the transfer begins.

- **Small-packet accumulation**  
  Packets smaller than 64 bytes are combined at the transport layer and written to flash in chunks of up to 240 bytes.  
  This improves OTA performance from iOS devices and other small-packet DFU hosts by reducing flash write overhead.

- **Automatic application boot after OTA over USB**  
  When connected to a USB host, devices now automatically reboot into the application after a successful OTA update, instead of requiring a manual reset.

- **Unique BLE advertising names per board**  
  In OTA DFU mode, devices advertise using a board-specific name instead of the generic `AdaDFU`.  
  See the [BLE advertising names](#ble-advertising-names) section for the current names.  
---

## MeshCore `.mota` in-place OTA apply (power-safe)

> **Credit.** The in-place `.mota` apply started as vk496's (Valentin Kivachuk Burda) `feature/ota-delta-apply`
> bootloader branch, which this work is built on. mikecarper has developed that branch much further in
> parallel ([`mikecarper/Adafruit_nRF52_Bootloader_OTAFIX` `feature/ota-delta-apply`](https://github.com/mikecarper/Adafruit_nRF52_Bootloader_OTAFIX/tree/feature/ota-delta-apply):
> QSPI, SD and hybrid staging, bootloader updates, Bluetooth DFU recovery and many boards). The two are
> separate developments and **not compatible**: both use the `MOTABLDR` magic, but byte 12, GPREGRET `0x6B`,
> GPREGRET2 and the bootloader-update package mean different things. Use this bootloader with this MeshCore
> fork. Its marker is recognised by codec bit 4 (that fork never sets it); a new bootloader image must set bits
> 4 and 5, so the other fork's bootloader is refused (`0xC2`) instead of being misread.

This build also applies MeshCore over-the-air delta updates (`.mota`, detools in-place) staged by the
MeshCore firmware below the filesystem. Progress is journalled in the page just below `0xD4000`
(`MOTA_NRF52_JOURNAL`, 0xD3000), one word per completed step: an apply interrupted by a power cut resumes on the next power-up, and the
bootloader never jumps into a half-patched app.

**High staging (repeater/sensor).** Builds without ExtraFS keep `0xD4000..0xED000` free, so their app may
stage a `.mota` up to the page below InternalFS and request the apply with `GPREGRET = 0x6B` (instead of
`0x6A`). The journal is then the page `0xEC000`. That gives 188,416 B for a staged delta instead of 86,016 B.
The bootloader uses the high layout only when the app asks for it (or a high journal is already running), so a
companion's ExtraFS is never scanned for an apply, erased or written. A container staged so low that the apply
workspace would reach it is refused before any write (`blrc` `0xBC`).

**LZMA-wrapped deltas (codec 4).** The in-place patch may arrive wrapped in "LZMA alone" (lc=0, lp=0, pb=0,
4 KB dictionary, real size in the header), about half the size of the plain (CRLE) patch. `src/ota_lzma.c` is a
small decoder fixed to those settings (~1.2 KB of code, ~8.6 KB of RAM while applying); the patch is decoded
from the staged container as detools reads it, also when an interrupted apply resumes. A header the decoder
cannot use is refused before any write (`blrc` `0xBD`).

**Bootloader images (codec 5).** A full `.mota` may carry a new bootloader: the whole region
`0xF4000..0xFE000` (40 KB) behind 3 zero bytes, so it sits word aligned in the staged container. Before
anything is written the bootloader checks the image hash, the vector table (stack in RAM, reset handler in the
bootloader region) and the image's own `MOTABLDR` marker: same board name (`make BOARD=...`, not the USB
VID/PID, which boards share) and SoftDevice, codec bits 4 and 5, and the new bootloader must still apply format 3 in-place deltas
with a journal. It then clears the approval and lets the MBR copy the image (`SD_MBR_COMMAND_COPY_BL`), which
finishes the copy across a power cut and starts the new bootloader. The app is not touched; it boots again
afterwards. Result codes: `0xC0` handed to the MBR, `0xC1` image unusable, `0xC2` other board or SoftDevice
or not OTA capable, `0xC3` the MBR refused, `0xC4` same bootloader as running.

Builds need GCC 14 or newer: with GCC 13 the Heltec T114 no longer fits (CI uses 15.2).

Capability marker `MOTABLDR` advertises `features = JOURNAL | HIGH_STAGE | EXT`, `codec_mask = 0x34` (codecs
2, 4 and 5) and, after the original 16 bytes, the SoftDevice version, the `motaX.Y.Z` release, the bootloader
version and the board name. The release comes from the newest git tag (`0.9.2-OTAFIX2.3-mota3.2.4`, each number 0 to 15), so
tag a release before building it: until then a build carries the number of the previous tag, or 0 (unknown) without one.
Install this version when no interrupted update is waiting to be resumed: up to mota3.2.3 the journal had
another layout, which this version ignores.
Host tests: `cd test && make check`; the power-cut sweep
`./powerloss_sim <base.img> <delta.mota> <new.img> [uf2_crc0] [double] [high]`; and
`./layout_test <base.img> <delta.mota> <new.img>` (each request stays in its own layout); and
`./bl_update_test <bootloader_region.img>` (codec 5 checks and the MBR hand-over).

## Boards supported
- Elecrow ThinkNode M1
- Elecrow ThinkNode M3
- Elecrow ThinkNode M6
- Heltec T096
- Heltec T1
- Heltec T114 / HT-nRF5262
- LilyGO T-Echo
- Minewsemi MX25LE01
- Nologo ProMicro NRF52840 (aka SuperMini NRF52840)
- RAK 4631
- RAK 3401
- RAK WisMesh Tag
- Seeed Studio SenseCAP Card Tracker T1000-E
- Seeed SenseCAP Solar Node P1
- Seeed Studio Wio Tracker L1
- Seeed Studio XIAO nRF52840 BLE ([See note](#notes-on-xiao-nrf52840-ble)
- Seeed Studio XIAO nRF52840 BLE SENSE

If there is another nRF52840-based board you would like to see supported please raise a github issue and we can make it happen.
## BLE advertising names

When in OTA DFU mode, devices advertise using a board-specific name rather than the generic `AdaDFU`.

| Board                        | OTA DFU advertising name |
| ---------------------------- | ------------------------ |
| Elecrow ThinkNode M1         | `TNM1_DFU`               |
| Elecrow ThinkNode M3         | `TNM3_DFU`               |
| Elecrow ThinkNode M6         | `TNM6_DFU`               |
| Heltec T096                  | `T096_DFU`               |
| Heltec T1                    | `T1_DFU`                 |
| Heltec T114                  | `T114_DFU`               |
| LILYGO T-Echo                | `LGTE_DFU`               |
| Minewsemi MX25LE01           | `MX25_DFU`               |
| ProMicro NRF52840            | `PROM_DFU`               |
| RAK 4631                     | `4631_DFU`               |
| RAK 3401                     | `3401_DFU`               |
| RAK WisMesh Tag              | `RTAG_DFU`               |
| Seeed SenseCAP Solar Node P1 | `SCAP_DFU`               |
| Seeed T1000e                 | `T1KE_DFU`               |
| Seeed WioTracker L1          | `WTL1_DFU`               |
| XIAO NRF52 BLE / SENSE       | `XIAO_DFU`               |


---

## Installation

**IMPORTANT:** If you are running a MeshCore companion firmware or Ripple firmware on your device **you will need to run an erase after flashing a new bootloader**. Use the MeshCore web flasher to do the erase, it will guide you to the correct erase firmware for your device. Other erase firmwares will not work, they will not erase the ExtraFS area.

The recommended way to install the bootloader is using the UF2 file.  
Download the UF2 file for your board (they can be found in the releases with filenames beginning with `update-`), enter UF2 mode (usually by double pressing the reset button within 0.5s) and copy the UF2 file across.

If you have somehow managed to accidentally flash an incorrect bootloader to your device you will likely require flashing a full bootloader and SoftDevice zip package using ``adafruit-nrfutil``

---

## Troubleshooting

### Device does not appear as a USB drive or serial port

If the device does not show up on your computer after flashing the bootloader or performing an OTA update, it may be **waiting in OTA DFU mode**.

In **OTAFIX 2.0** and above, OTA DFU is the default state when no valid application is present.  
In this mode:
- No UF2 drive is exposed
- No serial port is available
- The device is waiting for an OTA firmware update over BLE

**What to do:**
- Perform an OTA update using a supported DFU app, **or**
- Explicitly request UF2/serial mode using **double-reset**.

This behaviour is intentional and prevents devices from getting stuck in UF2 mode after failed OTA updates.

---

### OTA update fails with `Error: Operation Failed`

If an OTA update consistently fails early with `Error: Operation Failed`, this is often caused by BLE stack incompatibilities when **Request High MTU** is enabled.

**What to try:**
- Experiment with different PRN settings. Try 12, 8, 1, or even off altogether!
- Disable **Request High MTU** in your DFU app

While high MTU significantly improves performance on supported devices, it is not required for a successful OTA update.

---

## Recommended OTA DFU settings

To perform the OTA update you can use **nRF Device Firmware Update**  
([Android](https://play.google.com/store/apps/details?id=no.nordicsemi.android.dfu&hl=en&gl=US) / [iOS](https://apps.apple.com/sa/app/device-firmware-update/id1624454660))  
or **nRF Connect**  
([Android](https://play.google.com/store/apps/details?id=no.nordicsemi.android.mcp&hl=en&gl=US) / [iOS](https://apps.apple.com/gb/app/nrf-connect-for-mobile/id1054362403)).

My preference is the **nRF Device Firmware Update** app.

For **OTAFIX 2.0**, the following settings are recommended (these may change — feel free to experiment and report your findings):

<table>
<tr>
<td valign="top">

**Packet Receipt Notification (PRN):** ON  
**Number of packets:** 30  
**Reboot time:** 0ms  
**Scan timeout:** 2000ms  
**Request high MTU:** ON for Android (See notes below) / Not available on iOS  
**Disable resume:** ON  
**Prepare object delay:** 0ms  
**Force scanning:** ON  
**Keep bond:** OFF  
**External MCU DFU:** OFF  

**Notes:**
- Some Android devices and BLE stacks do not behave well with **Request high MTU** enabled.  
  If the transfer fails early with `ERROR: Operation Failed`, retry with **Request high MTU turned OFF**.
- For maximum speed, Packet Receipt Notification can be disabled, and the number of packets increased.  
  Android is generally more tolerant of higher values; on iOS and other small-packet hosts, values above ~60 are not recommended.

</td>
</tr>
</table>

[Recommended settings for versions prior to 2.0 can be found here](docs/oldsettings.md).

**IMPORTANT:**  
On <u>older versions</u> of the bootloader, performing an OTA update while the device was connected to a computer USB host would complete successfully but **would not automatically boot into the new application firmware**, requiring a manual reset.  
This issue is fixed in **OTAFIX 2.0**.

---

## OTA update on a MeshCore repeater

First you will need to login to the repeater and issue the `start ota` CLI command.

Next, open the nRF Device Firmware Update app, select the appropriate MeshCore firmware zip file for your device, select your device (it will be advertised as `ProMicro_OTA` / `RAK4631_OTA`, etc), and press start.

---

## Donations

Although it's not necessary, if you find this useful please consider donating to support my work!

[![Ko-Fi](https://img.shields.io/badge/Ko--fi-F16061?style=for-the-badge&logo=ko-fi&logoColor=white)](https://ko-fi.com/oltaco)

---

## Notes on Xiao NRF52840 BLE

Many of these boards are shipped with the Sense version of the bootloader installed. If your board has the Sense version installed you must use the Sense version when updating via UF2.

You can look at the INFO_UF2.TXT file on the UF2 drive to check what version is currently installed.

To check:
1. Enter UF2 DFU mode (double-press reset) 
2. Open the `INFO_UF2.TXT` file on the mounted drive  

If the file shows: "Board-ID: nRF52840-SeeedXiaoSense-v1" then you must install the ***SENSE*** variant if updating via UF2 file.
