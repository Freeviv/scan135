# Changelog

All notable changes to scan135. Versions follow [Semantic Versioning](https://semver.org/);
while the major version is 0, a new minor version may change the API.

## 0.1.0-beta.2 — 2026-12-05

Suggestions from writing the Python bindings (README, "Embedding").

### Added

- `TiffWriter::write_line()`, `DustRemover::push()`, `FrameFinder::push()` and
  `FrameSplitter::push()` also take a pointer and a size, so data that is not in a
  `std::vector` (e.g. a numpy array) need not be copied first.
- An optional `cancelled` callback for `Scanner::load_holder()`,
  `Scanner::wait_for_event()`, `device::wait_for_event()` and
  `device::wait_for_holder_insertion()`, asked at least every 250 ms.
- `operator==` / `!=` for `ScanRequest`, `Frame`, `DeviceEvent` and `DustOptions`.
- `genesys::kSupportedDpi`, `genesys::kHolderAreaInches` and `genesys::max_scan_lines()`.
- Documented: a line sink may throw to stop a scan, and what state that leaves.

### Changed

- `Scanner` takes its transport as `std::shared_ptr<usb::Transport>`; a
  `std::unique_ptr` still converts, so existing code compiles unchanged.
- `device::to_string(Event)` names are all lower case ("positive button" instead of
  "Positive button").
- As a subproject, scan135 no longer adds install rules (`SCAN135_INSTALL`, default on
  only at top level); when on, they are in the components `scan135_development` and
  `scan135_tools`.
- The libraries are position-independent also with `SCAN135_ENABLE_HARDENING=OFF`.

## 0.1.0-beta.1 — 2026-12-03

First beta: the library scans with the Plustek OpticFilm 135i from Linux, without the
vendor software. Everything below has been run on the real scanner unless noted.

### Scanner

- Power-on initialisation, film holder load (feed while it is pushed in), eject and
  button/holder events (`device::`, `scan135ctl init` / `load` / `eject` / `watch`).
- Calibration (AFE offset and gain, shading) and scanning at 600, 1200, 1800, 2400,
  3600 and 7200 dpi; positive and negative film; with or without infrared (RGBI).
  Whole holders at 7200 dpi stream to disk with ~40 MB of memory.
- `Scanner` class: one object for initialise, load, calibrate, scan and eject, with
  calibration reuse between scans of the same mode.
- Holder type (film strip or mounted slides) from the code holes in the holder head.

### Image processing

- 16-bit TIFF output (RGB or RGBI, deflate with predictor, BigTIFF when needed) and a
  TIFF reader for the library's own files.
- IR dust and scratch removal (`image::DustRemover`, `scan135ctl dust`) for colour film;
  refuses silver black-and-white film, whose IR channel shows the picture.
- Frame finding and splitting (`image::FrameFinder` / `FrameSplitter`,
  `scan135ctl split`): one image per frame, empty windows skipped.

### Build

- C++17, CMake 3.25; libraries `scan135::core` (no dependencies), `scan135::tiff`
  (zlib) and `scan135::usb` (libusb); `find_package(scan135)` after install;
  `scan135/version.hpp`.
- udev rule for access without root (`packaging/udev/`).

### Known limitations

- Linux only so far (macOS and Windows untested).
- Tried with black-and-white negatives and colour slides; **colour negative film has not
  been scanned yet**, and dust removal has only been tried on slides at 2400 dpi.
- No negative inversion, orange-mask removal or colour management: images are linear
  sensor values. Frames are not rotated.
- No grey-scale modes, no preview or partial scans (a scan always starts at the holder
  head).
- A calibration after a full 1800 dpi IR scan used to hang the scanner; the library now
  repeats the power-on sequence before every calibration and scan, which avoids it.
  The cause is unknown (NOTES.md, open question C).
- 3600 dpi without IR uses one register value (0x2B) that was never captured from the
  Windows driver; it is derived and works on the hardware.
- The AFE gain the calibration picks can differ by one step from the Windows driver's
  in some channels (no visible effect).
