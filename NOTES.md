# Plustek OpticFilm 135i — reverse-engineering notes

Source analysed: `Plustek/OpticFilm 135i/` (Windows QuickScan Plus package, driver INF dated 2025-05-06,
`Scanapi_x64.dll` version 1.4.27.0), statically analysed for interoperability; later confirmed and extended with
USB captures of the Windows driver and with our own code on the real scanner.

> The vendor software (`Plustek/`) and the USB captures (`open_questions/`) referred to below are **not part of
> this repository**: the software is proprietary, and the captures are several GB and contain real scans.
> The decoders in `tools/capture/` reproduce the logs from your own USBPcap captures.

## Device identity
- USB `07b3:1436`, internal module name **A81**, product "OpticFilm 135i".
- Verified on hardware (`lsusb -v`, see `open_questions/i135_info.md`): strings "Plustek INC" /
  "Film Scanner(A81)" / serial "1" (constant → two units can't be told apart by serial), **bcdDevice 0x0702**,
  USB 2.0 High Speed, self powered (MaxPower 10 mA), 1 configuration, 1 interface (0, class 0xFF/0xFF/0xFF).
- Endpoints: **0x81 bulk IN** (512 B), **0x02 bulk OUT** (512 B), **0x83 interrupt IN** (1 B, bInterval 8 =
  16 ms; button events). Matches what `discover_endpoints()` expects.
- HW resolution 7200 dpi (`HWDPI`, `UnitDPI`), motor 3600 dpi; CCD with staggered lines (`StaggeredLine=4`,
  `LineSpace=-24`), horizontal mirror.
- Supports IR channel (dust removal), "Toggle" modes (light/IR toggle scan), multi-exposure, 16-bit/channel.
- Has SPI flash (`FlashRAM=1`, `FlashSize=64,8`) — calibration can be stored there
  (`flash_addr_positive_scan=1,0x00000,0x10000`).

## Software stack (Windows)
```
OpticFilm.exe (MFC UI) -> OFScanServ.dll -> Scanapi_x64.dll  (SCANAPI_GetFunctionTable)
Scanapi_x64.dll: CScanApi -> CScan -> CPlustek{ CAsic(GL843Ex|GL846|GL125|GL126|GL128), CAfe(WM8199|AD9826|ES8140|HT82V36) } -> CUsb
CUsb -> \\.\Usbscan%d (stock Microsoft usbscan.sys, no custom kernel driver) via DeviceIoControl/ReadFile/WriteFile
```
Everything is user-mode → fully reproducible with libusb.
The DLL is an unoptimised build with many debug strings → easy to read in a disassembler.

## ASIC: Genesys Logic GL12x family (GL124 descendant)
Evidence: registers > 0xFF (0x101, 0x107, 0x108, 0x114, 0x115) and the 0x183 write bank are GL124-family only.
Driver contains classes for GL125/GL126/GL128 (plus GL843Ex/GL846).
**Resolved: the exact GL12x type does not matter to the driver.** `CPlustek` (ctor 0x180001cf0) holds one
member object per ASIC (GL846 @+0x11488, GL125 @+0x114b0, GL126 @+0x114d8, GL128 @+0x11500); the vtables of
CGL125/126/128/846 are identical except for the destructor (one shared method 0x18005924c) — all real logic is in
`CAsic`, driven by the INI. The only device-dependent switch in the protocol code is **bcdDevice** (below).
No INI key selects the ASIC. (Chip marking would still be nice-to-know, not needed.)
AFE likely **Wolfson WM8199** (`@` key = AFE reg/val pairs; `AfeReadReg/AfeWriteReg` = ASIC regs used to tunnel AFE access).

## USB wire protocol (decoded from CUsb)
usbscan IOCTLs used: READ_REGISTERS 0x8000200C, WRITE_REGISTERS 0x80002010, GET_DEVICE_DESCRIPTOR 0x80002018,
WAIT_ON_DEVICE_EVENT 0x80002008 (interrupt EP, buttons), CANCEL_IO 0x80002004.
usbscan maps these to vendor control transfers: bmRequestType 0xC0/0x40, bRequest = 0x0C if length==1 else 0x04,
wValue = uOffset, wIndex = uIndex.  Same constants as SANE `genesys` backend:

| wValue | SANE name | Usage here |
|---|---|---|
| 0x83 | VALUE_SET_REGISTER | write reg 0x00-0xFF: payload = (reg,val) pairs, ≤32 pairs per transfer |
| 0x183 | VALUE_SET_REGISTER\|0x100 | write reg 0x100-0x1FF (low byte in payload) |
| 0x8E \| (reg&0x100) | VALUE_GET_REGISTER | read: wIndex = ((reg<<8)&0xFFFF)\|0x22, len 2, byte[1] must be 0x55, byte[0]=value |
| 0x8A / 0x8B | GPIO_READ / GPIO_WRITE | aux regs by wIndex (0x03,0x05,0x06,0x07,0x09,0x0b,0x0c,0x0e,0x0f,0x10-0x12,0x26fe) — AHB/flash access |
| 0x8C | VALUE_BUF_ENDACCESS | wIndex 0x0f/0x17/0x18 |
| 0x8D | ? | single byte, wIndex 0 |
| 0x82 | VALUE_BUFFER | 8-byte bulk header before bulk IN/OUT |

~~Bulk header `{dir, 0x11, 0x82, 0, u32 len}`~~ — **wrong for the 135i** (that is the GL84x layout). Captured
reality: see "Bulk / AHB access" in the capture section below.

### bcdDevice-dependent behaviour (CUsb, 0x18016dd40..0x180176f4f)
CUsb fetches {VID, PID, bcdDevice, LangId} via IOCTL 0x80002018 and stores bcdDevice at CUsb+0x8c. The code branches
on thresholds 0x200, 0x300, 0x400, 0x600, 0x606 and on `== 0x602`. **0x0702 is ≥ every threshold and ≠ 0x602**, so
the 135i always takes the newest path:
- **Write acknowledge (bcd ≥ 0x200), every control-OUT** (`0x180176b30`): after the write, read 1 byte with
  wValue 0x8E, wIndex **0x20** (up to 10 polls) until bit0 = 1; if never set, repeat the whole write (up to 10×).
  Confirmed by the captures (one poll after every control OUT, never after an IN). Implemented in
  `genesys::Protocol::acknowledged_write` (2026-11-28).
- usbscan IO_BLOCK mapping confirmed: uOffset → wValue, uLength → wLength, uIndex → wIndex.
- Register write `0x18016e6d0`: payload {reg&0xff, val}, wValue 0x83|(reg&0x100), wIndex 0 (main ASIC) —
  alt. target #1 uses wValue 0x8B, wIndex 0x0A (slave chip, unused: INI has no `Slave`).
- Register read `0x18016e240`: wValue 0x8E|(reg&0x100), wIndex (reg<<8)|0x22 (slave: |0x0A), 2 bytes, byte1 = 0x55.
- **"0x8C write" helper `0x180177480`**: 1-byte control-OUT, wValue 0x8C, wIndex = target, data = value. Used with
  target 0x10 and 0x13 (clock settings, below) and 0x0F. (Same as SANE's `write_0x8c(index, value)`.)
- **Clock setup (bcd ≥ 0x600)** `0x18016dd40` (target 0x10) / `0x18016e040` (target 0x13), argument in MHz:
  24→0x0A, 30→0x0B, 40→0x0C, 48→0x0D, **60→0x0E** (INI `AHBClock=60`), 80→0x0F. Two variants, chosen by caller:
  `write_0x8c(target, code)`, or one 6-byte control-OUT wValue 0x8B, wIndex 0x0E,
  data `{target, 0, 0, 0x02, code, code}`. (bcd 0x300..0x5FF used a different code table 0x84..0xD4.)
- **AFE access (bcd ≥ 0x606)** uses the INI register triples instead of hard-coded 0x50/0x46/0x47:
  read (`0x18016f230`): write ASIC reg `AfeReadReg[0]`=0x50 ← AFE address, read regs 0x107 (hi) and 0x108 (lo),
  value = ((r107 & 1) << 7) | (r108 & 0x7F). Write (`0x18016f4a0`) uses `AfeWriteReg` = 0x51 (addr), 0x5D, 0x5E (data).

## USB captures of the Windows driver (2026-11-27)
Sources: `open_questions/recording00/scan_ir/` (600 dpi, 48-bit colour negative **with IR**) and `open_questions/recording00/scan_no_ir/`
(7200 dpi, 48-bit colour positive, no IR); each has `scan_sequence.txt` (steps), the pcapng, and `decoded.log` /
`decoded_collapsed.log` produced by `tools/capture/decode_usbpcap.py` + `collapse_loops.py`.
Captured with USBPcap on Windows. **Packets are truncated at 65535 bytes** (snaplen), so the protocol is complete but
large image/shading transfers are cut off → image layout can't be checked from these files.
The IR session was recorded first (flash counter, below).

Second batch (2026-11-28, **complete, untruncated data**): `open_questions/recording01/full_size_ir/` and
`open_questions/recording01/full_size_no_ir/` (600 dpi, 48-bit colour **positive**, empty 6-frame strip holder, with/without IR),
plus `open_questions/recording01/Buttons/` (every front-panel button). Image streams: `tools/capture/extract_bulk_in.py`, then
concatenate from the `idx8` file on; view them with `tools/capture/render_raw.py`. Register names below follow SANE's GL124 naming, which fits
all observations.

### Low-level commands (all control transfers bRequest 0x0C if wLength == 1, else 0x04)
| Command | Setup | Meaning |
|---|---|---|
| Write regs | OUT wValue 0x83 / 0x183, wIndex 0, (reg,val) pairs | as before; **every write is followed by one ack poll** |
| Ack poll | IN wValue 0x8E, wIndex 0x20, len 1 | bit0 = 1 → done (was always ready on the first poll) |
| Read reg | IN wValue 0x8E\|(reg&0x100), wIndex (reg<<8)\|0x22, len 2 | {value, 0x55} |
| 0x8C write | OUT wValue 0x8C, wIndex 0x10 / 0x13, len 1 | clocks: **0x0D at init/idle, 0x0E right before every scan/calibration** |
| Bulk header | OUT wValue 0x82, **wIndex 0 = read / 1 = write / 8 = first read of the final scan**, 8 bytes `{u32 AHB address LE, u32 length LE}` | then bulk data on EP 0x81 / 0x02 |
| Bulk done | IN wValue 0x8E, wIndex 0x18, len 1 → 0x02 | after every bulk transfer |
| End scan | OUT wValue 0x8D, wIndex 0, len 1, data 0x00 | once after the last image read |
| Misc | IN wValue 0x8A wIndex 0x26FE → 00 (first command after enumeration); IN wValue 0x8E wIndex 0 → 00 (before clock setup) | unknown purpose |

Windows sends **one** bulk header for the whole transfer (up to 7 962 624 bytes) and then reads it as several URBs.
It does **not** chunk at 0xFC00 like SANE. `Protocol::bulk_read` / `ahb_write` now do the same: one header, data in
`bulk_in`/`bulk_out` calls of ≤ 64 KiB (multiple of 512), zero padding, and the 0x8E/0x18 status read afterwards. Bulk IN returns exactly the announced
length. **Bulk OUT is padded with extra bytes up to a multiple of 512**: header length 10 528 / 10 672 → 10 752 bytes
sent.

### Bulk / AHB memory map
- `0x10000000` read (wIndex 0): image FIFO (calibration lines and scan data).
- Motor slope tables (write, 512 bytes = 256 × u16 LE, decreasing step periods): `0x10000000 + n·0x4000`, n = 0..4.
  Holder moves upload tables 3 and 4 (0x1000C000, 0x10010000); the scan uploads all 5. Same as SANE gl124.
- Shading (write, 4 bytes per pixel `{u16 dark, u16 gain}` LE, gain 0x4000 = 1.0?): `0x10014000` (colour) and
  `0x10034000` (IR pass, only in IR mode). 600 dpi: 10 672 B = 2668 px; 7200 dpi: 126 384 B = 31 596 px.
  The first upload is dark only (gain 0x4000), the second has real gains.
- No gamma table upload was seen (48-bit output).

### SPI flash (via wValue 0x8A read / 0x8B write)
- `8B idx 07 ← 01`, `8B idx 09 ← 00000000` (enable/setup), `8A idx 10` (3 B) → **c8 40 13 = JEDEC ID GigaDevice
  GD25Q40, 512 KiB**.
- Read: `8B idx 0B ← u32 address LE`, then `8A idx 0F` (64 B). Init reads 0x010000..0x01017F: first 8 bytes FF,
  rest 00 (no stored calibration).
- Write: `8B idx 0B ← address`, `8B idx 0F ← data`. After every scan the driver writes 2 bytes at **0x010168**, a
  bit-clearing counter: f8ff → f0ff (IR scan) → e0ff (7200 dpi scan) → c0ff (after the two 2026-11-28 scans). It is
  probably a scan/usage counter. Our driver
  should leave it alone, or only ever clear bits — never erase the flash.

### Status / GPIO registers
- **0x101 = status** (SANE `sanei_genesys` bits): 0x80 PWRBIT, 0x40 BUFEMPTY, 0x20 FEEDFSH, 0x10 SCANFSH, 0x08 HOMESNR,
  0x04 LAMPSTS, 0x02 FEBUSY, 0x01 MOTORENB. Before init 40, idle (after init) d0/d8, motor moving d9/d1/f1, scanning cd → ed → **ad (BUFEMPTY
  cleared = data ready)**.
- 0x102..0x105: buffer fill counter, read once BUFEMPTY clears (≈ SANE `read_valid_words` for GL124).
- 0x100: bit0 = 1 while data is still pending after stop; polled until f0.
- 0x31 = GPIO inputs: ff idle without holder, **f7 with holder inserted (bit3)**, b3 when eject is triggered.
  0x32 = GPIO outputs (read-modify-write; values 03/05/07/8d/9d/bd/8f…; LED / loader control).
- 0x03: 0x10 = LAMPPWR (0x30 lamp on, 0x20 lamp off for dark shading).
- 0x0F ← 01 = start motor/scan; 0x01 bit0 = scan enable (02 ↔ 03 around each acquisition, 0x22/0x23 in IR mode).
- 0xD0/0xD1/0xD2 and 0xE0..0xF8: written before every acquisition. E0..F7 = 12 pixel boundaries spaced 0xA8D
  (0x00A8, 0x0B35/36, 0x15C3/C4 … 0x3FFB), probably CCD segment layout.

### Interrupt endpoint 0x83 (1 byte) — buttons and holder
One byte per event, sent on press (no release event). These match INI `ButtonID="8,32,64,4,68"`:
| Byte | Source |
|---|---|
| `0x08` | film holder inserted (sensor) → the driver feeds the holder in (dir reg 0x09=00, steps 0x3D..0x3F = 0x001A22) |
| `0x20` | **Positive** button |
| `0x40` | **Negative** button |
| `0x04` | **Custom** button |
| `0x44` | **Eject** button → with a holder: reg 0x09 = 08 (reverse), move 0x000C12 steps, 0x09 = 00. Without a holder the driver does nothing |
- **Power** button: no interrupt. The scanner turns off and on again, drops off the bus and re-enumerates as a new
  USB device; the driver then runs the full init again. The library must therefore handle hot-unplug/replug.
- The Windows driver does no register access in response to the three scan buttons; it only starts the app action.
  Our library just needs to report them.

### Observed sequence (identical in both sessions apart from resolution/IR)
1. **Power-on/attach**: `8A idx 26FE`; read 0x101; write the INI default table `"0"` (4 transfers of ≤32 pairs,
   but 0x04F=0x63 and 0x07E/0x07F=75 30 from the INI overrides); `8C 10/13 ← 0D`; 0x0B pulse 64→6C, 0x13=0F;
   flash ID + calibration-area read; 0x03 pulse 10→00; AFE regs 0..7 ← INI `"@"` (f8 80 00…) via 0x51/0x5D/0x5E;
   GPIO setup (0x31 fe/7e/fe, 0x32, 0x36=fc, 0x33=8e).
2. **Idle**: every 5–15 s read 0x101 and 0x31. With a holder inserted, every ~190 ms: read 0x31, 0x100, 0x101; write
   0x36=fc, 0x3A=00, 0x36=fc, 0x33=0e; read-modify-write 0x32.
3. **Holder insert**: interrupt 0x08 → upload slope tables 3 + 4 → 0x02=18, 0x3D..3F = steps → 0x0F=01 → poll 0x101
   (two moves: forward 0x1A22 = 6690 steps with reg 0x02 = 0x18, then **reverse** with 0x02 = 0x1C and a step limit of
   0x011742 = 71 490. That is presumably "run back until the loader sensor"; see Scan planning).
4. **Calibration** (details and formulas: section "Calibration" below; each acquisition: write 0xD0..0xF8 + geometry regs, 0x0D=07, 0x01=03, 0x0F=01, poll 0x101,
   read 0x102..0x105, bulk read, 0x01=02):
   a. AFE offset: AFE 5..7 = 0x80 → read dark line; = 0xFF → read; compute 9-bit offsets (AFE 5..7, MSB in 0x5D).
   b. AFE gain: AFE 2..4 = 0 → read one white line (6144 B / 62208 B); compute gains (e.g. 2B/1D/24, 28/1A/20).
   c. Offset pass a. repeated with the new gains.
   d. Shading: lamp off (0x03=20) → read dark lines → upload dark shading; lamp on → read white lines → upload final
      shading (in IR mode both for colour and for IR at 0x34000).
5. **Scan**: upload 5 slope tables; write the full scan register set (see `decoded.log`); 0x01=23 (IR) / 22,
   0x0F=01; one bulk header (wIndex 8 for the first) per block of 515 088 B (600 dpi IR) / 497 664 B (7200 dpi);
   at the end `8D ← 00`, lamp off, flash counter write, return to the idle GPIO state.
6. **Eject**: interrupt 0x44 → reverse move → idle.

### Image data format (600 dpi, verified on the untruncated captures)
- **16-bit little-endian, pixel-interleaved R,G,B** (6 bytes/pixel), no line headers or padding. Rendering confirms it
  (the planar interpretation gives garbage).
- 600 dpi: **864 px/line = 5184 bytes** (= 36.6 mm, the full holder width including the black frame border).
  LINCNT (regs 0x25..0x27, 24-bit BE) = 6005 → exactly 6005 lines = 31 129 920 bytes (≈ 254 mm, the whole 6-frame strip).
  Transfer: first header wIndex 8, then wIndex 0, 523 584 B per block (= 101 lines), last block shorter.
- **R, G and B are not realigned vertically**. Measured over 192 frame edges with sub-line interpolation: **R lags B by
  4.00 lines and G lags B by 2.00 lines at 600 dpi**, in both scans, and in IR mode per exposure (counted in that
  exposure's own lines). That is exactly INI `LineSpace=-24` (7200 dpi units) × 600/7200 = 2 lines per channel step.
  Implemented as `image::channel_delays()` + `image::LineAligner`. **Scaling verified by the recording02 sweep**
  (see below): R/G lag = 8/4 @1200, 12/6 @1800, 16/8 @2400, 24/12 @3600, 48/24 @7200 dpi, always in units of the
  vertical resolution, also in both IR exposures.
- **IR mode ("toggle")**: LINCNT doubles (0x305A = 12 378), and lines **alternate between two exposures** (12 300 lines
  = 6150 pairs were transferred, each line 5184 B, blocks of 518 400 B = 100 lines). Inside the empty frames the odd
  lines saturate (65535/65534/65535, like the non-IR scan); the even lines are flat ~61 100 in all three channels.
  **Verified on a real slide scan (recording03): even stream lines (0, 2, …) = IR, odd = RGB.**
  Calibration reads also double in IR mode (6144 vs 3072 B). Implemented as `image::ToggleAssembler`.
- Geometry registers: see the resolution table in the recording02 section.

## Recording02 (2026-11-29): resolution sweep, gray/24-bit, holders
No `scan_sequence.txt` files this time; contents inferred from the traffic. Decoded logs are next to each capture
(`*.decoded.log`, `*.decoded_collapsed.log`). Offsets: `tools/capture/measure_channel_offsets.py` (streams *.gz).

### Resolution sweep (`res_sweep/ir/`, IR on, empty strip holder)
| dpi | DPISET 0x2C | ENDPIXEL 0x85 | width px (bytes/line) | lines read / LINCNT | R−B / G−B lag | block |
|---|---|---|---|---|---|---|
| 600 | 200 | 0x1463 | 864 (5 184) | 12 300 / 12 378 | 4.0 / 2.0 | 518 400 |
| 1200 | 400 | 0x1463 | 1 728 (10 368) | 24 350 / 24 382 | 8.0 / 4.0 | 518 400 |
| 1800 | 600 | 0x1463 | 2 592 (15 552) | 36 320 / 36 386 | 12.1 / 6.0 | 497 664 |
| 2400 | **1200** | 0x1463 | **5 184** (31 104) | 48 048 / 48 390 | 16.0 / 8.0 | 497 664 |
| 3600 | 1200 | 0x1463 | 5 184 (31 104) | 72 336 / 72 398 | 23.9 / 12.0 | 497 664 |
| 7200 | 1200 | **0x28A3** | 10 368 (62 208) | 144 032 / 144 426 | 48.2 / 24.1 | 497 664 |
- STRPIXEL is always 0x23. The pixel span (ENDPIXEL−STRPIXEL = 5184) is in 3600 dpi units and is doubled at 7200 dpi,
  where reg 0x1D=01 and 0x18=10 also switch on (both CCD rows, staggered). DPISET = dpi/3 up to 1800 dpi; above that
  the CCD runs at full 3600 dpi (DPISET 1200).
- **2400 dpi is delivered 3600 dpi wide** (5184 px) at 2400 dpi vertically. The Windows software scales it down
  horizontally, and our driver has to do the same.
- The driver stops reading before LINCNT is reached (the margin is 32–394 lines). It ends with `0x8D`. At 2400 dpi it had
  already sent the next bulk header (497 664 B) and cancelled it with `0x8D` twice, without reading. So 0x8D also aborts
  a pending read.
- Other per-resolution registers: 0x28..0x2B (grows with dpi), 0xA4/A5 = 0xAA/AB (0x23, 0x0B, 6, 4, 3, 1), 0x3B/0x3C,
  0x32 bit7 (cleared at 7200), and the 7200 dpi timing block 0x52–0x5B, 0x70–0x73, 0x16/0x18. The static ones are
  **exactly the INI `Speed1` (7200) / `Speed2` sets** plus the section keys (e.g. `"3b"=00,01`), so they come from
  `config::DeviceConfig`. Computed by the driver: LINCNT, DPISET, ENDPIXEL, 0x28..0x2B, 0xA4..0xAB.
- Flash counter at 0x010168 has moved on to the second byte (00 f8), so it is a 16-bit bit-clearing counter.

### Gray 8/16-bit and "24-bit colour" (600 dpi)
- **8-bit gray and 16-bit gray produce exactly the same registers and data as 48-bit colour** (6005 lines × 5184 B
  RGB16). The scanner always delivers 48-bit RGB, and gray conversion and bit-depth reduction happen in software.
- The "24-bit colour" capture ran in **IR toggle mode** (LINCNT 12 378, 0x19=08, same data size as the IR scans);
  IR was probably still enabled in the application.

### Film strip holder vs. slide (dia) holder insert/eject
- Identical traffic: same interrupts (0x08 insert, 0x44 eject), same feed (0x1A22 forward + reverse up to 0x011742 steps), same eject
  (0x0C12 reverse), same register values (0x31 = f7 with a holder, 0x32, 0x100, 0x101). **No electrical holder-type
  detection.**
- The holder type is read **optically**: the strip holder's head has a row of 4 rectangular windows (visible in the scan
  top, about 3.4 × 5.9 mm at 600 dpi). `FilmSetting.ini` has `[ILEX_Film_GetType] HoleWid = 4.2, HoleCenter = 8.47`
  (mm), so the application classifies the holder from that hole pattern in a (pre)scan. Decoding it needs a scan of the
  slide holder.

## Recording03 (2026-11-29): real IR scan, negative, holders with tape
Files: `600dpi_read_scan_with_ir` (4 real slides, slide holder, IR on), `600dpi_48bit_negative` (empty slide holder,
negative, no IR), `film_holder_taped` / `dia_holder_taped` (only the picture windows covered with tape, confirmed by the user; code holes untouched). No description
files; contents inferred.
- **IR exposure order**: stream lines 0, 2, 4, … are the IR exposure (flat frames with dust specks only) and 1, 3, 5, …
  the RGB exposure (the actual pictures). The three channels of the IR exposure carry the same signal with equal noise
  (sd ≈ 730 at 54 000), so `ToggleAssembler` uses their mean as IR. Within a pair the RGB exposure lies about 0.45 lines
  (of pair pitch) before the IR one; this is not corrected.
- **Negative mode** changes only the window: ENDPIXEL 0x14AB instead of 0x1463 (span 5256 instead of 5184 sensor px,
  so 876 instead of 864 px at 600 dpi, 5256 B/line), plus the dependent 0x2A. AFE gains and offsets come out of
  calibration about the same. Inversion and orange-mask removal happen in software. → `genesys::scan_geometry(dpi,
  FilmMode::Negative)`.
- **Holder code** (head of the holder, transmitted light), measured at 600 dpi from the left edge of the line and the
  holder's top edge: holes 3.5 × 6.1 mm, 3.0–9.1 mm below the edge, centres at 4.6 + 7.0·i mm. **Strip holder 1111,
  slide holder 1000** (only the leftmost hole open). The holder's top edge is ~4.2 mm into a scan from the home
  position. → `image::read_holder_code()` / `classify_holder()`, validated on all four recording03 scans (the
  negative scan was made with the empty slide holder). `FilmSetting.ini`'s HoleWid 4.2 / HoleCenter 8.47 don't match
  these measurements; they are probably in another reference frame.
  **Since the horizontal mirror (bc8ff12) scan output is mirrored**: the line start, and hole 0, is at the right edge,
  and the holder head's bright cut-out corner (~5.7 mm wide, ~14 mm high) is at the left. Until 2026-12-03
  `read_holder_code()` measured from the left of mirrored lines and read the corner as hole 0 and holes 3..1 as
  1..3 - right for these two holders by luck (strip: corner + 3 holes = 1111; slide: corner only = 1000, its real
  hole never looked at). Fixed to measure from the right edge.
- Register 0x5E differs between runs only because it holds the last AFE data byte written.

### Library state after recording03
- `genesys::scan_geometry()` — DPISET, STRPIXEL, ENDPIXEL, 0x1D and line widths for 600 … 7200 dpi,
  positive and negative.
- `image::LineAligner` / `channel_delays()` — colour-line realignment (verified 600–7200 dpi).
- `image::ToggleAssembler` — IR scans into aligned R,G,B,IR lines.
- `image::downscale_line()` — area-averaging horizontal downscale (2400 dpi: 5184 → 3456 px).
- `image::read_holder_code()` / `classify_holder()` — optical holder detection.
- Not yet: scan planning (LINCNT, 0x28..0x2B, 0xA4..0xAB, motor tables), calibration, the scan state machine.

## Recording04 (2026-11-29): positive IR at 1200/1800/2400 dpi (repeat)
Files: `recording04/{1200,1800,2400}dpi_positive_ir.pcapng.gz` (no `scan_sequence.txt`).
- **IR was on**: the register state at the start of each final scan is identical to the recording02 IR sweep at the
  same resolution (0x2B = 0x0D / 0x10 / 0x1B again), apart from 0x5E (last AFE byte). So the scan registers, 0x2B
  included, are reproducible across sessions. **These recordings do not answer check B** (that needs IR *off*).
- New: here the driver's power-on writes a superset of the default table: first a motor block (0x1C, 0x02 = 78,
  0x3D..0x3F = 000001, 0x7D..0x7F, **0x8A..0x92 = 00**), then the table, then **0x114 = 0x115 = 0x80** (the INI root
  values, which no earlier recording ever wrote). It also writes 0x114/0x115 again before the scan. The end state
  otherwise equals the older power-on. Cause: **a newer installation of the Windows software** (confirmed by the
  user; recording00..03 came from an older one).
- Effect, measured on the hardware: none. 0x114/0x115 read 0x80 after switching on, before we ever wrote them (it is
  the chip's reset value), and 0x8A..0x92 are written again before every holder move and calibration.
  `device::power_on()` follows the **newer** driver by default (`PowerOnOptions::newer_driver_registers`, 127
  register writes); `scan135ctl init <ini> --older-driver-sequence` uses the older one (116). Both verified on the
  scanner (status 0xD0 afterwards).

## Recording05 (2026-11-30): positive without IR at 1200/1800/2400 dpi (newer software)
Files: `recording05/{1200,1800,2400}dpi_positive_no_ir.pcapng[.gz]` (no `scan_sequence.txt`).
- Final scan vs the IR sweep at the same resolution: 0x2B (0x13 / 0x17 / 0x26 vs 0x0D / 0x10 / 0x1B),
  0x28..0x2A (+44), LINCNT, 0xA5/0xAB (acceleration entries 35 / 18 / 11, as `plan_scan()` computes), the IR flags
  (0x0C = 00, 0x19 = 00), 0x32 = 95 instead of bd, and the visible segment table (0xD0..0xF8). Nothing else.
- Power-on: same as recording04 except **0x91/0x92 = 2a f8** (recording04: 00 00). The newer driver's extra block
  is its cached copy of the motor registers, not a fixed table. `init` writes 0 there; every move and the scan set
  these registers before using them.

## Scan planning (derived 2026-11-29 from all recordings) → `genesys::plan_scan()`
Final-scan registers that the Windows driver computes, next to the static ones from the INI. Each rule below matches
**every** captured final scan: 600 dpi with and without IR, negative, the 1200–7200 dpi IR sweep and 7200 dpi without
IR. `tests/test_scan_plan.cpp` checks every case.
- **Motor scan speed**: slope tables 0–2 (AHB 0x10000000 + n·0x4000, 256 × u16) = max(ramp[i], P), with the fixed
  captured acceleration ramp (54484, 16345, 11122, … 1170) and the plateau
  **P = ⌊T × exposures × dpi / 3600⌋, T = 7000 (14000 at 7200 dpi)**, which gives 1166, 2333, 4666, 7000, 9333, 14000,
  28000 and 56000. The fast moves around a scan (tables 3/4) use a second captured ramp ending at 751; **holder feed and eject use a
  third one** (58823, 17391, 11834, … 800), identical in every recording → `holder_move_slope_table()`.
- **0xA4/0xA5 = 0xAA/0xAB** = number of slope-table entries up to and including the first plateau entry (117, 35, 11,
  6, 4, 3, 2, 1).
- **0x28..0x2A = 10807 + 44·(no IR) + transferred_px / k**, k = 4 for ≤1800 dpi (binned) and 2 for ≥2400 dpi. The
  negative window's extra 12 px at 600 dpi add 3, as predicted.
- **0x2B**: no formula found. It is deterministic per mode (no IR / IR: 600 0x10 / 0x0A; 1200 0x13 / 0x0D; 1800 0x17 /
  0x10; 2400 0x26 / 0x1B; 3600 ? / 0x1B; 7200 0x2E / 0x26) and only changes between calibration steps, which may hint
  at a buffer/timing meaning. **3600 dpi without IR is not captured**; `plan_scan()` assumes the 2400 dpi value
  **0x26** (with IR 2400 and 3600 share 0x1B). Hardware-tested 2026-12-02 (see open question B).
- **0xD0..0xF8**: independent of resolution, one of two fixed sets. No IR: D0/D1/D2 = 0A/0A/0A, six segments of 2712
  from 104 to 16381. IR: D0/D1 = 0A/1A (no D2), segments of 2701 from 168 to 16379. F8 = 05.
- **LINCNT** (0x25..0x27): Windows programs 10·dpi + margin per exposure (×2 for IR) and stops early with 0x8D.
  `plan_scan()` instead programs exactly exposures × (lines + colour delay) and reads all of it; lines ≤ 10·dpi
  (`AreaPage`). Untested on hardware.
- **FEEDL** (0x3D..0x3F) = 1: the scan starts wherever the holder is after insertion. There is no positioning move.
  Sequence regs: 0x02 = 0x30 for the scan (SANE GL124 names: AGOHOME|MTRPWR), 0x18 forward fast feed, 0x1C reverse;
  0x01 = 0x23 for the scan (IR) / 0x03 for calibration reads (SCAN bit + shading-area bit; 0x20 probably enables
  shading correction).
- From the INI (DeviceConfig): timing sets Speed1/Speed2, toggle flags 0x0C/0x19/0x32.20/0x03.10, `3b`, 0x18.

## Calibration (derived 2026-11-29) → `device::calibrate()`, `device::calib::*`
Derived from recording01 (600 dpi with and without IR) and verified two ways: fed with the recorded reads, our code
gives the driver's AFE gains exactly, its offsets within ±1 and a **byte-identical shading table** (checked once with
the full reads; the excerpts that matter are kept in `tests/test_calibration_recorded.cpp`); on the real scanner it
gives nearly the same values as the recorded session.
- **Reads**: offset probes 1 line × 512 px, gain read 1 line × 5184 px, shading reads 128 lines × 864 px. In IR mode
  every read holds two lines per line (IR, then visible); the driver uses the visible one. Each read: segment regs
  0xD0..0xF8 (only before the first of a group), the read's block (recorded per mode), AFE values, 0x0D = 07,
  0x01 = 03 (0x23 with shading), 0x0F = 01, poll 0x101 until BUFEMPTY (0x40) clears, bulk read, 0x01 = 02/22, poll 0x100
  bit 0 clear. 0x102..0x105 (word count) can be skipped.
- **AFE offsets** (registers 5..7): **9-bit sign-magnitude**, bit 8 = negative (in 0x5D). Probe at +128 and +255 with
  gain 0, take the mean of the optical black pixels 5..17 (`OPTICALBLACK = 5,17`), solve linearly for black = 0:
  `ceil(128 − black₁₂₈ / slope + 0.1)` (11 of 12 recorded values exact, one off by 2).
- **AFE gains** (registers 2..4, 0..63): read at gain 0 with the black offsets; `code = floor(75 − 75 · p95 / LINEGAIN)`,
  p95 = 95th percentile of the lit pixels (> 10000), `LINEGAIN = 0xD600`. The AFE gain law is ≈ 75 / (75 − code).
  All 6 recorded codes exact. Then the offset probes are repeated with the new gains (slope ~30–44 per step).
- **Pedestals**: from the second black offset v₀ and its slope, `v₀ + floor(target / slope)` with target
  `LINEDARK = 0x300` for the dark read and **≈1250** (not in the model file; 1248.4..1248.8 fits all but one) for
  the white read and the scan.
- **Dark shading**: lamp off (0x03 = 0x20, ~300 ms), 128 lines; per pixel and channel `floor(sum of the middle 96 /
  96)` (`PIXELDARKFILTER = 128,16,16`). Uploaded first with gain 0x4000.
- **White shading**: lamp on (0x03 = 0x30), 128 lines **with the dark table active** (0x01 = 0x23), so the values are
  already dark-corrected; `gain = min(0xFFFF, floor(PIXELGAIN · 0x4000 / trimmed mean))`, `PIXELGAIN = 0x14000,
  0x14800, 0x15600` (R, G, B). Exact for all 2574 lit entries. White therefore comes out at PIXELGAIN (> 65535):
  open light clips on purpose, film fits below.
- **Shading table layout** (AHB 0x10014000): pixel-interleaved R,G,B entries `{u16 dark, u16 gain}`, **126 entries
  (42 px) per 512-byte block, then 8 unused bytes**; 864 px → 2592 entries → 10 528 bytes (no padding after the last).
- **Setup**: lamp on, 0x8C wIndex 0x10/0x13 = 0x0E, the mode's registers from the model file with 0x0B = 0x8C,
  0x7E/0x7F = 0x36/0xB0, 0x8A..0x8F = 0, AFE 0/1 from `"@"`, 0x32 bit 1 cleared. In this configuration 0x101 bit 3 no
  longer reports the slot entrance; `calibrate()` restores 0x32/0x33/0x36/0x3A afterwards.
- **IR (toggle) mode** (recording01/full_size_ir, model file mode `PositiveToggle/Color/600`: same registers as
  `Positive` plus 0x0C = 01, 0x19 = 08, 0x32 bit 5 (INI `IRMASK`), and **six PIXELGAIN values**
  `0xF000 ×3, 0x16000 ×3`). Same phases with the IR read blocks (LINCNT doubled, other 0x28..0x2B, IR segment
  table). Every read holds two lines per line, IR first; **the AFE values come from the visible (second) line**.
  For the dark read the driver also switches the IR LED off (0x19 = 00, 0x32 bit 5 cleared, after 0x03 = 20) and on
  again with the lamp. **Two shading tables**, each computed with the usual formulas from its own exposure's lines
  (even = IR, odd = visible): 0x10014000 = IR with PIXELGAIN 1..3 (0xF000), 0x10034000 = visible with PIXELGAIN
  4..6 (0x16000). Uploaded in that order after the dark and after the white read. Checked with the full recorded reads
  (excerpts in `tests/test_calibration_recorded.cpp`): gains exact, offsets ±1, **both
  tables byte-identical** to the driver's. The scan itself is the no-IR sequence with the IR plan (`plan_scan()`),
  read in blocks of 100 lines (whole exposure pairs); `ToggleAssembler` gives R,G,B,IR.
- **IR on the hardware (2026-11-30)**: `calibrate --ir` (no holder): gains 43/30/36 (recording: 43/29/36), check with
  half gains 45 021/45 010/45 060 visible (expected 0x16000/2 = 45 056) and 30 648 IR (expected 0xF000/2 = 30 720),
  spread 0.1–0.2 %. `scan --ir` with a black-and-white (silver) negative in the strip holder: 12 008 raw lines,
  6000 R,G,B,IR lines, 68 s including calibration and the return home. Silver blocks IR, so the IR image shows the
  pictures too: visible and IR profiles correlate best at 0 lines shift (peak 0.05 lines), so exposure order and
  alignment are right. The holder head comes out brighter in IR than in the visible image.
- **Other modes (600–3600 dpi, positive/negative, with/without IR; derived 2026-11-30 from recording01–05)**: every
  capture has the same seven reads with the same register blocks as at 600 dpi; only these values change:
  - probes and gain read: LINCNT = exposures, 0x28..0x2A = `line_length(dpi, IR, 512 or 5184 px)` (the scan
    formula with the read's width; the divisor follows the **scan** resolution), 0x2B = 03 / 1F (newer driver;
    recording01 had 01 / 04). DPISET 1200 and the window stay as at 600 dpi.
  - dark and white reads: DPISET, ENDPIXEL and width **of the scan** (negative: 876 px at 600 dpi), LINCNT
    128 × exposures, 0x28..0x2A = the scan's line length, 0x1D = 0 up to 1800 / 1 at 2400–3600 dpi (the scan itself
    has 0 there), 0x2B white 07/0D/13/1F/1F and dark 01/0B/10/1F/1F (600/1200/1800/2400/3600; the dark value differs
    between sessions of the same mode, e.g. 06 or 01 at 600 dpi), white acceleration 0xA4/A5 = 0xAA/AB = 0B up to
    1800 dpi, 04 above.
  - model file section: 600 → `600`, 1200/1800 → `1200`, 2400/3600 → `3600` (`Positive`, `Negative`, `*Toggle`);
    the recorded setups equal these sections exactly. Negative film has the same calibration constants as positive.
  - Fed with the reads of recording05 (1200 dpi), recording03 (negative 600 dpi) and the recording02 sweep (2400 dpi
    IR, two tables), the shading formulas give **byte-identical tables** (21 064 / 10 672 / 2 × 63 192 bytes).
  - AFE: offsets ±1 as before, but the gain code is sometimes one off. Over **all 18 recorded sessions (54
    channels)** the p95 rule gives 45 exact codes, every miss is ±1 (8 of 9 too high). No statistic tried fits all:
    quantiles 0.90–0.995 (lit or all pixels), max of block averages, mean of the top N, also with the gain-law
    constant and rounding fitted (best 50/54). ±1 code ≈ 1.3 % gain, which the shading corrects; kept as is.
  - Bulk blocks of the scan: as many lines as fit into 512 KiB (even with IR): 101/100 (600), 99/98 (negative 600),
    50 (1200), 33 (1800), 16 (2400/3600).
  - **Hardware (2026-11-30)**: `calibrate` at 600 dpi (re-check with the new probe/gain 0x2B), 1200 dpi, negative
    600 dpi and 2400 dpi with IR: check reads with half gains 40 900 / 41 920 / 43 770 (no IR) and 45 030 visible /
    30 660 IR at 2400 dpi, spread 0.1–0.2 % in every mode. Scans of a black-and-white negative (strip holder):
    `--negative` 600 dpi whole holder (876 px, 44 s with calibration and return) and `--dpi 2400 --negative`, 1 inch
    (2416 raw lines, 3504 px after scaling 5256 → 3504, 16 s). The code-hole edges of the holder head lie at exactly
    4× the 600 dpi positions (927/231.5, 1576/394.5, 2241/559.5, 2900/725), so the 2400 dpi scaling is right.
- **Hardware (2026-11-29, no holder)**: gains 41/27/34, offsets −19/−17/−21, pedestals −1/8/1 and 10/24/14, dark
  522/600/565, white 51 915/51 992/52 046 with 4–5 % spread; a check read with half the shading gains gives
  40 904/41 913/43 774 (expected PIXELGAIN/2 = 40 960/41 984/43 776) with **0.1 % spread**. Lamp on ≈ 2.8 s.

## 7200 dpi: staggered CCD rows (analysed 2026-11-30)
- recording00/scan_no_ir (7200 dpi) is **truncated**: USBPcap kept only the first 65 508 bytes of every
  497 664-byte bulk read (one line in eight). The recording02 7200 dpi IR sweep capture is complete.
- A 7200 dpi line (10 368 px) **interleaves two CCD rows pixel by pixel**: even and odd columns see the vertical
  code-hole edges at the same x (2800.2 / 2800.2, 4785.4 / 4785.4 …). The **odd columns lag 4 lines** (in the
  exposure's own lines): holder-head edge 3.9, code-hole top edges 4.00–4.02 in the visible and 3.9–4.0 in the IR
  exposure, across the whole width. = INI `StaggeredLine = 4`. Implemented as `ChannelDelays::odd_pixels` (set by
  `plan_scan()` at 7200 dpi; LINCNT includes it), applied by `LineAligner` on top of the colour delays (48/24).
- Calibration at 7200: same reads; the **gain read covers both rows** (10 368 px, ENDPIXEL 0x28A3, line length
  16 035 / 15 991 with IR), shading reads 10 368 px with 0x1D = 2, 0x2B = 0x3D in gain, dark and white reads, white
  acceleration 3. The recorded 7200 setups equal the model file's `7200` sections; recomputed from the recording02
  reads, **both 126 384-byte tables are byte-identical** to the driver's.
- Bulk blocks: 8 lines (512 KiB / 62 208 B).
- **Hardware (2026-11-30)**: `calibrate --dpi 7200`: check with half gains 40 871 / 41 871 / 43 774, spread
  0.1–0.2 % (the dark read spreads 7–10 %: the two rows have different dark levels, corrected per pixel).
  `scan --dpi 7200`, 4000 lines of the strip holder head (4052 raw lines, 45 s with calibration and return; status
  right after the scan 0xFC, home 0xF8). Raw stream: odd columns lag 3.84–4.08 lines at the head and code-hole edges;
  aligned output: −0.08…+0.17 lines, the comb pattern of the raw edges is gone.
- **Full holder (2026-12-02)**: `scan --dpi 7200` to TIFF, 72 000 lines (72 052 raw, all arrived), 545 s with
  calibration and return, ~7.8 MB/s from the scanner; status after 0xD5, home 0xD8. BigTIFF 3.25 GB (raw 4.48 GB),
  compressed on the worker thread at ~13 MB/s (debug build), peak RSS 37 MB. Image complete, same layout as at 600 dpi.
  **But the holder did not return home**: it moved back only a little and stuck out at the back; `wait_for_holder_home()`
  took **0xD8** (MOTORENB clear, **FEEDFSH clear**) for home, and the following `eject` (3090 steps) left it inside.
  Recovered with 22 more ejects (~1 cm each, the user watching) until 0x31 = FF / 0x101 = F0.
  Every good return ended at 0xF8 (both recordings, all our scans before). Compared with the Windows driver (recording00
  7200 dpi full holder, recording01 600 dpi): same scan registers (LINCNT one line less), similar amount read, but the
  driver **never writes 0x8C after a scan**, while our `finish()` switched both clocks to idle (0x0D) right after
  end-scan, i.e. during the AGOHOME return. The clock switch stops the return at 7200 dpi (Speed1 timing; at 600 dpi
  and for 4000 lines at 7200 it did not matter). Fixed 2026-12-02: the clocks go idle only once the holder is home, and
  a motor stop without FEEDFSH is reported as an error. **Verified on the hardware**: the same full-holder 7200 dpi
  scan then returned home (0xF8, holder home confirmed by the user), 560 s in total (the return ~15 s). FEEDFSH
  itself seems to mean "the scan's feed ran to its end" (0xF5 right after end-scan in recording00, set during the
  return in recording01), not "home".
  **Real cause (2026-12-03)**: the same early stop (0xD8, ~10 cm out at the back, 21 ejects to recover) happened at
  **1800 dpi** in the first scan after a power cycle with the holder left inside. In that state `init` (power-on)
  leaves the **"no holder" GPIO state** (0x33 = 8E, 0x32 bit 1 = `LoaderHomeSensorReg` set), while a feed leaves
  0x33 = 0E and 0x32 bit 1 clear. `scan()` restored its start snapshot of 0x3A/0x36/0x33/0x32 right after end-scan,
  i.e. during the AGOHOME return: after a feed that changes nothing, after init-with-holder it switches the loader
  home-sensor line and stops the return. The 12-02 full-holder run was also the first scan after "power cycle + init
  with the holder inside"; its verification run most likely started from a freshly fed holder, so the clock change
  was not the actual fix (kept anyway: the Windows driver does not switch the clocks there either). Fix: `scan()`
  restores clocks **and** GPIOs only once the holder is home, and `power_on()` leaves the feed's GPIO state when
  0x31 shows a holder (the Windows driver was never recorded attaching with a holder inside). **Verified on the
  hardware**: load, power cycle, init (0x33 = 0E, 0x32 = 05), 600 dpi scan of 4000 lines → home 0xF8, holder inside
  (user).

## Scan (600 dpi colour, no IR; IR and other modes see Calibration) → `device::scan()`, `scan135ctl scan`
Sequence after the calibration, lamp still on (recording01/full_size_no_ir): `plan_scan()` registers (geometry,
LINCNT, 0x28..0x2B, FEEDL, acceleration, segment table), slope tables 3/4 = fast table (ends at 751) and 0..2 = scan
table, 0x03 = 0x30, the recorded static block (`scan_static_registers()`: 0x01 = 22, 0x02 = 30, 0x04 = 42,
0x05 = 40, 0x7D..0x81, 0x8A..0x92, 0xAC..0xAF, 0x0D = 07, …), 0x01 = 0x23, 0x0F = 01, wait for BUFEMPTY to clear, then
read blocks of 101 lines (first header wIndex 8) without further polling, `8D` end-scan, lamp off, GPIO restored.
The driver also dumps all registers before starting; that read is skipped.
- **First scan on the hardware (2026-11-30)**: empty slide holder, `scan135ctl load` then `scan`, 6000 lines (10 in).
  All 6004 programmed lines arrived (plan_scan's "read everything" policy works; the Windows driver stops one block
  early), 25 s including the calibration, status 0xD5 afterwards as recorded. The image shows the holder head with
  its single code hole and the four slide windows. **Colour alignment verified**: the window edges cross 50 % in R, G
  and B within 0.1 line. Open windows clip at 65535 (by design, see Calibration), the black frame reads ~700–800.
  The holder passes through the scanner and comes out at the back (user), so the scan needs ~25 cm free behind it.
- **After the scan the holder returns by itself**: the scan block sets 0x02 = 0x30 = MTRPWR | **AGOHOME** (SANE GL124),
  so at the end of the scan the ASIC drives the holder back to the home position. Status right after the scan:
  0xD1 (motor on), once home 0xF8, as in the recording. `eject` (3090 steps) then brings it out **at the front**
  (confirmed by the user). The Windows driver switches the lamp off and restores the GPIOs right away and only notices
  the return through its idle polling (recording01: still 0xF1 10 s after the scan, 0xF8 at the next status read
  21 s after it). `scan()` does the same and then polls 0x101 until MOTORENB clears (`wait_for_holder_home()`, 60 s
  timeout, then motor off), so `eject` can follow directly.
- **Aborted scan (2026-12-05)**: the line sink threw after 1500 of 6000 lines (600 dpi positive, no IR, freshly
  fed empty holder after `init` without a holder). `scan()`'s error path (end-scan, lamp off, clocks and GPIOs
  restored at once, no wait) left the ASIC driving the holder home by itself: 0x101 = A1 right after the abort,
  A9 (home sensor) after 4.8 s, E8 (motor off, FEEDFSH and home sensor set) after 5.0 s; 0x31 = F7 throughout. The
  holder came back to the start (user). E8 differs from the F8 after a complete scan in bit 0x10 (meaning unknown).
  Not tried: an abort after "power cycle + init with the holder inside", the state in which restoring the GPIOs
  during the return stopped the holder early (above).
- **Horizontal mirror**: the model file sets `HorizontalMirror=1`; `scan()` reverses the pixel order of every aligned
  line (`scan_options()`), the `.raw` stream stays as read. **Checked on the hardware 2026-11-30**: with the mirror
  the empty 6-frame strip holder looks as seen from the top (user). Same run: `scan` returned with 0xF8 after 43.7 s
  (~18 s of it the holder's return), `eject` worked right after. The strip holder head shows four code holes (the
  slide holder: one).

## IR dust removal on colour slides (2026-12-03) → `image::DustRemover`

Scan: 4 colour slides in the slide holder, 2400 dpi positive + IR (`scans/slides_2400_ir.tif`).
- Clean film IR ~53000, noise sigma ~600 counts (constant in counts, not relative).
- **IR is blurred against visible** (focus set for visible light): a fibre 2 px wide
  and 60 % dark in green is an 8 px wide, 17 % deep dip in IR (x 2440, y 2687).
  So the IR loss cannot be divided out of a speck: dividing leaves a dark core with a
  bright halo. Specks are filled instead; division only where defects are dense
  (fingerprints, smudges: wide and shallow, measured well by the blurred IR).
- First version (threshold 0.85, divide anything with t >= 0.5): 1.76 % marked, fibres
  only half removed. Threshold 0.92 alone: 3.9 %, mostly noise on the dark IR ramp
  at the mount edges (IR 1400 -> 52000 over ~30 px). An absolute minimum drop of
  3000 counts (~5 sigma) removes those: 1.0 %. Filling the fingerprint (top of slide
  1) smeared it into blocks; with the density rule (> 25 % defects within the
  radius -> divide) it is removed and the detail stays.
- Result: 1.0 % defects, 111465 px divided, 213760 filled, 0 left.

## Frame layout of the holders (measured 2026-12-03) → `image::FrameFinder`

From the sweep scans (strip holder, B&W negatives, 600-3600 dpi, positive and negative mode) and the colour slide
scan (slide holder, 2400 dpi), in output orientation:
- Feed position repeats within ~0.25 mm between loads, modes and resolutions.
- **Strip holder windows:** 6, 24.1 x 35.4..36.0 mm, x 5.5 mm (positive) / 6.0 mm (negative mode, 0.5 mm wider
  scan line) from the left, first top 21.6 mm below the holder's top edge, pitch 37.85..37.97 mm - matches
  `FilmSetting.ini` FilmHei 36.02 + GapSize 1.90 = 37.92. Inside a window the strip shows its own edges (clear base
  between frames, ~2 mm above the window bottom, the strongest falling edge there), so a free edge search fails;
  a rigid 6-window grid fit works on every scan.
- **Holder vs film levels:** holder ~930 (positive mode) / ~1060 (with IR); dense B&W negative areas 1000-1500, as
  dark as the holder per pixel. Edges across the whole window width still show.
- **Slide holder:** mount openings 22.7 x 34.8 mm (ActualFilmWidth/Height 23.52 x 34.70), x ~6.1 mm, tops 27.1 /
  90.1 / 152.9 / 214.8 mm (slots ~62.6 mm apart, mounts with ~0.5 mm play). Inside the opening a ~0.5 mm black film
  border (visible ~1800 vs holder ~920) precedes the picture: without IR the border-to-picture step is the stronger
  edge; with IR the border is transparent. Taking the outermost step within 1.5 mm gives the same frames with and
  without IR (within 0.13 mm).
- Slides with IR: the brightest channel (IR, ~53000) is ~80 % of open light, so "empty window" uses green only.
- `scans/sweep/1800_pos_ir.tif` is unfinished (IFD offset 0 in the header: the writer never closed it).

## Per-model config: `Scanapi_07b3_1436.ini` (gold mine — reuse at runtime)
- `"0"=hex:` default ASIC register table (reg,val pairs); `"114"`,`"115"` etc. = individual regs;
  `"3b"=hex:00,01` = multi-byte reg (big-endian from that address); `"32.20"=hex:20` = reg 0x32, mask 0x20.
- `"@"` = AFE register (addr,val) pairs.
- Sections per source/mode/dpi: `Positive|Negative|*IR|*Toggle` / `Color|Gray` / `300|600|1200|3600|7200`,
  with `#INCLUDE` of `Speed1` (7200 dpi) or `Speed2` (others) timing sets.
- Calibration defaults (`LINEGAIN`, `PIXELGAIN`, `LINEDARK`, `PIXELDARK`, `AREASHADING`), motor `Curve="30,2500,180"`,
  `HomeCarriageStep`, `LoaderHomeSensorReg=0x32,0x02`, `IRMASK=0x32,0x20,0x20`, `ShutterReg=0x15,0x10`,
  `LedPowerID`, `ButtonID/ButtonIDMask` (5 buttons), `StandbyReg=0x31,0x80`.

## App-level geometry: `FilmSetting.ini`
Film holder frame layout in mm (4-frame mounted slide holder = Type0, 6-frame strip = Type2..4).

## Open questions (need hardware)
1. ~~Exact ASIC and USB endpoint layout~~ → **answered** (endpoints/bcdDevice above; ASIC type irrelevant).
2. ~~Full init / calibration / scan sequence~~ → **largely answered** by the captures (section above). Init uses the
   `write_0x8c` clock variant. Image format, buttons and colour-line offset at 600 dpi: answered.

- ~~**C. Calibration hang**~~ → **worked around 2026-12-03** (cause unknown, see below): the first `scan --dpi 7200` of a session, right after
  `load`, with the **release build** (never used on the hardware before), hung in the first calibration probe read:
  no data within 5 s, then status stuck at **0xC9** (scanning, BUFEMPTY, no lamp) although 0x01 was back at 0x22 and
  0x8D had been sent; `calibrate` then refused ("motor is running"). Only a power cycle cleared it. After the power
  cycle and `init`, `calibrate --dpi 7200` worked with the debug and the release build, and the full scan (debug build)
  worked. Hint: the release build's first probe read gave much lower black offsets at gain 0 (−111/−58/−81 vs
  −27/−22/−27 debug), so the first read may start before something has settled. To check: a settle delay before the
  first acquisition (what does the Windows driver wait there?), and a recovery path for a hung read (0x101 stuck
  with MOTORENB) other than a power cycle.
  **Second occurrence (2026-12-03, debug build)**: a scan sweep (one `load`, then one `scan` process per mode) ran
  600 pos+IR, 600 neg, 1200 pos, 1200 neg+IR, 1800 pos+IR fine (each home 0xF8); the next process, `scan --dpi 2400
  --negative`, hung in its first calibration read in the same way. So the build type is not the cause. State read
  afterwards (after the error path had switched the lamp off): 0x101 = C9 (MOTORENB), **0x100 = F2** (bit 1, SANE
  GL124 MOTMFLG, set; idle is F0), 0x102..0x105 = 0 (no data), 0x01 = 22, 0x02 = 00, 0x0F = 00, 0x1D = 00,
  0x2B = 03 (probe value), 0x3D..0x3F = 00 00 01, 0x31 = F7, 0x32 = 35, 0x33 = 0E. The engine apparently waits in
  the one-step feed of the read. Both hangs came in a new process after another one had uploaded its own slope
  tables (`load`, then an 1800 dpi IR scan), at a high resolution (7200, 2400); calibration itself uploads none.
  A calibration timeout now reports these registers in its message, read before anything is switched off.
  **Narrowed down the same day** (each line: what ran before a `calibrate --dpi 2400 --negative`, full-holder scans):
  - 1800 dpi positive + IR **scan** → hang, **4 of 4** (two power-on sessions; identical register dump each time,
    full 512-register dump in `open_questions/question_c/`, local only).
  - 1800 IR calibration only; 600 dpi IR scan; 1800 dpi scan without IR; 3600 dpi scan without IR (same step
    period 7000 and line count 36 024 as the 1800 IR scan) → all fine.
  - Ruled out: leftover registers (the calibration rewrites every low register the scan sets; only 0xAE/0xAF are
    not rewritten, with the same values) and leftover slope tables (a calibration that uploads its own tables 0..4
    first still hung; change reverted).
  - **1800 IR scan → `init` (power-on sequence again) → 2400 calibration: fine.** The scan leaves state behind that
    no register shows, and the power-on sequence clears it.
  Workaround: `device::reinitialise()` re-runs the power-on sequence on an initialised scanner; `Scanner::calibrate()`
  / `scan()` and `scan135ctl calibrate` / `scan` call it first. **Verified on the hardware**: 1800 IR scan, then a
  full 2400 negative scan, both home at 0xF8. Which part of the sequence matters, and why only 1800 IR leaves the
  state, is still open (the Windows driver always feeds the holder before a calibration, so never meets it).
  **Release build on the hardware (2026-12-03)**: 7200 dpi (4000 lines), 1800 IR and 2400 negative full-holder
  scans in a row, all fine and home at 0xF8; TIFF compression ~2.4× faster than the debug build. The release build
  is fine for hardware runs.

Still open — to record or check (USBPcap with full snaplen, **plus a `scan_sequence.txt` per recording**):
- ~~**A. First hardware run of our code**~~ → **done 2026-11-29** (Linux, via udev `GROUP="plugdev"`; `uaccess` gives
  no ACL to remote/seatless sessions). `probe`: bulk in 0x81, bulk out 0x02, interrupt in 0x83. `read-reg 0x101` =
  **0x40** (BUFEMPTY only), `read-reg 0x31` = 0xff (no holder). 0x40 is right: it is what the Windows driver reads
  first after attach in all five recordings (`RREG 101 -> 40`); d0 only appears after the init sequence. So the
  register-read path (request, wValue/wIndex encoding, 0x55 ack) works on real hardware.
- ~~**Power-on init on hardware**~~ → **done 2026-11-29**: `scan135ctl init <ini>` (`device::power_on()`) replays
  step 1 of the observed sequence without the flash reads and the two unknown reads (0x8A/0x26FE, 0x8E/0x00).
  Result: status 0x40 → **0xD0**, 0x32 = 03, 0x0B/0x13/0x4F/0x7E read back as written; running it again is harmless.
  The GPIO steps are read-modify-write (0x31 bit 7 low/high, 0x32 bit 1 low/high, then 0x32 bit 0). The last step
  only ever showed 03 → 03, so whether it sets bit 0 (INI `LoaderInterruptReg`) or bit 1 is not yet known.
- ~~**Holder feed/eject on hardware**~~ → **done 2026-11-29**, empty slide holder: `scan135ctl load` waits for the
  insertion event and feeds while the user still pushes (the rollers only catch a holder that is being pushed in;
  a `feed` of a holder resting in the slot ran the motor without catching it). Feed ends at 0xD8 / 0x31 = f7 /
  0x32 = 05, holder gripped; `eject` ends at 0xF8 with the holder out far enough to pull, then 0xF0 / 0x31 = ff.
  Not done (unknown if needed): the driver's ~190 ms polling loop while a holder is inside.
- **Holder sensors** (measured with `scan135ctl watch`):
  - **0x101 bit 3** = entrance (loader) sensor, INI `LoaderSensorReg = 0x101,0x08`: set while a holder is pushed into
    the slot, after the feed and after an eject until the holder is pulled out. The Windows driver checks only this
    between the insertion event and the feed.
  - **0x31 bit 3 clear** = holder fully in. On insertion both change within 1 ms of each other; on removal 0x31
    clears ~20 ms before 0x101.
  - **Insertion event 0x08**: fires on every push-in, 0–40 ms after the sensors; removal sends no event. The event
    **stays queued in the scanner until the host reads it**, possibly much later, so `load` drains old events first
    and ignores an insertion event while the entrance sensor is clear. Reads on endpoint 0x83 must wait longer than
    its 16 ms polling interval; with 1 ms timeouts a queued event is never seen.
- Not possible / not needed: 300 dpi (the scanner INI has a section for it, but the application offers only
  600/1200/1800/2400/3600/7200: `OpticFilm.ini` `SupportWhichDPI=2016` = bits 5..10, assuming a 75/100/150/200/300/…
  list), preview (the application has none; every recording contains exactly one scan, so the
  holder must be detected from the final scan itself) and single-frame scans (the application always scans the whole
  holder). Partial scans will be planned by us from the holder top edge + `FilmSetting.ini` frame positions.
- Done: IR order, negative mode, holder codes (confirmed by the user: tape covered only the picture windows, so
  slide holder = 1 code hole, strip holder = 4), colour offsets at all resolutions, gray modes, insert/eject.
- ~~**B. Register 0x2B without IR**~~ → **answered 2026-11-30** by recording05 (positive, no IR, 1200/1800/2400 dpi):
  0x2B = **0x13 / 0x17 / 0x26**, and 0x28..0x2A = the IR value **+ 44** at all three resolutions, so the "+44 without
  IR" rule holds. **3600 dpi without IR** is still not captured: `plan_scan()` and `calibrate()` now use the assumed
  0x2B = **0x26** (2400 dpi value; with IR 2400 and 3600 share 0x1B), calibration reads follow the rules of the other
  modes. **Hardware (2026-12-02)**: calibrate + scan of the B&W negative strip, 7200 lines in 38 s, gain codes
  40/26/33, holder home at 0xF8. Image clean: no repeated or skipped lines, R/B aligned to G (0 lines), no column
  stripes, sharp edges; code hole 841 lines vs 561 at 2400 dpi (×1.499), width 5256 vs 3504 px. So 0x26 works; a
  recording would still show whether the Windows driver uses the same value.
