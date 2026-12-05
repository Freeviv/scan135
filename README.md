# scan135 — native driver library for the Plustek OpticFilm 135i

C++17 library to drive the Plustek OpticFilm 135i film scanner (USB `07b3:1436`)
without the vendor software. Linux first; the USB layer uses libusb, so macOS
and Windows (with WinUSB) are possible. Reverse-engineering notes: [NOTES.md](NOTES.md).

> **Status: beta (0.1.0-beta.2).** Initialisation, holder handling, calibration and
> scans at 600–7200 dpi (positive/negative, with or without infrared) work on the
> real scanner, as do 16-bit TIFF output, IR dust removal and frame splitting.
> Linux only so far; colour negative film is untried. Changes and known limitations:
> [CHANGELOG.md](CHANGELOG.md).

## Layout

| Path | Content |
|---|---|
| `include/scan135/` | public headers |
| `src/genesys/` | Genesys GL12x USB protocol (`Protocol`), register model (`RegisterSet`), scan geometry and planning |
| `src/config/` | parser for the vendor model file (`RegistryIni`) and mode resolution (`DeviceConfig`) |
| `src/image/` | line alignment, IR/visible toggle assembly, resampling, holder-code detection, TIFF writer and reader, dust removal, frame splitting |
| `src/device/` | device-level sequences on top of the protocol (power-on, holder feed/eject, events, calibration, scan) |
| `src/usb/` | libusb transport (`LibusbTransport`); the only code touching the OS |
| `tools/scan135ctl.cpp` | diagnostics CLI |
| `examples/` | example programs for library users |
| `docs/` | library documentation |
| `tools/capture/` | Python 3 scripts (stdlib only) that decode USBPcap captures of the Windows driver |
| `tests/` | GoogleTest/GMock unit tests (USB is mocked via `usb::Transport`) |
| `packaging/udev/` | udev rule for non-root device access |

Libraries: `scan135::core` (no dependencies, holds all testable logic),
`scan135::tiff` (16-bit TIFF writer, adds zlib) and `scan135::usb` (adds libusb).
**Using the library in your own program: [docs/library.md](docs/library.md)**, with a
complete example in [examples/scan_holder.cpp](examples/scan_holder.cpp). API reference from the
Doxygen comments (needs `doxygen`): `cmake --build --preset debug --target scan135_docs`,
then open `build/debug/docs/html/index.html`.

### Vendor files

Nothing from the vendor software is in this repository. The scanner's model file
`Scanapi_07b3_1436.ini` (register defaults, calibration settings) comes with the
Windows driver package; point the tools and the optional integration test at your
own copy.

## Dependencies (Debian/Ubuntu)

```sh
sudo apt install cmake ninja-build pkg-config libusb-1.0-0-dev zlib1g-dev clang-tidy clang-format
```

GoogleTest/GMock are not taken from the system: CMake fetches
`https://github.com/google/googletest.git` at configure time, pinned to the
v1.18.0 commit hash (`tests/CMakeLists.txt`). The first configure needs network access.

## Build & test

```sh
cmake --preset debug          # or: asan, tidy, release
cmake --build --preset debug
ctest --preset debug
```

Presets build with `-Werror`. The `asan` preset enables AddressSanitizer + UBSan;
`tidy` runs clang-tidy (`.clang-tidy`, CppCoreGuidelines checks). Hardening
flags (stack protector, `_FORTIFY_SOURCE=3`, `_GLIBCXX_ASSERTIONS`, full RELRO,
CET) are on by default (`SCAN135_ENABLE_HARDENING`).

The vendor model file `Scanapi_07b3_1436.ini` is used by an integration test if
present (default location `Plustek/OpticFilm 135i/`, git-ignored; override with
`-DSCAN135_VENDOR_INI=<path>`); otherwise that test is skipped.

`tests/test_calibration_recorded.cpp` checks the calibration math against the Windows
driver with small excerpts of recorded reads (a few hundred numbers, embedded in the
test), so no capture files are needed.

## Tool

```sh
./build/debug/tools/scan135ctl dump-config path/to/Scanapi_07b3_1436.ini Positive/Color/1200
./build/debug/tools/scan135ctl probe
./build/debug/tools/scan135ctl read-reg 0x101
./build/debug/tools/scan135ctl init path/to/Scanapi_07b3_1436.ini   # writes registers; no motor or flash access
./build/debug/tools/scan135ctl init path/to/Scanapi_07b3_1436.ini --older-driver-sequence
./build/debug/tools/scan135ctl load    # wait until a holder is pushed in, then pull it in (motor)
./build/debug/tools/scan135ctl watch   # print button/holder events and sensor changes (read-only)
./build/debug/tools/scan135ctl calibrate path/to/Scanapi_07b3_1436.ini   # lamp on ~3 s, no motor
./build/debug/tools/scan135ctl scan path/to/Scanapi_07b3_1436.ini scans/out.tif   # 600 dpi, moves the holder
./build/debug/tools/scan135ctl scan path/to/Scanapi_07b3_1436.ini scans/out.tif --ir   # RGBI TIFF (IR = 4th sample)
./build/debug/tools/scan135ctl scan path/to/Scanapi_07b3_1436.ini scans/out.ppm --ir   # PPM + scans/out.ppm.ir.pgm
./build/debug/tools/scan135ctl scan path/to/Scanapi_07b3_1436.ini scans/out.ppm 2400 --dpi 2400 --negative   # 1 inch
./build/debug/tools/scan135ctl eject   # push it out again (motor)
./build/debug/tools/scan135ctl to-tiff scans/out.ppm scans/out.tif --dpi 600   # convert an older PPM scan
./build/debug/tools/scan135ctl dust scans/out.tif scans/clean.tif   # IR dust removal (RGBI in, RGB out)
./build/debug/tools/scan135ctl split scans/out.tif scans/frame   # one TIFF per frame: scans/frame_1.tif, ...
```

The file name chooses the format: `.tif`/`.tiff` writes a 16-bit TIFF (deflate level 1
with the horizontal predictor, about a third smaller than PPM on film scans; RGBI with
`--ir`, the IR channel as an unspecified extra sample; BigTIFF when a classic TIFF could
pass 4 GiB, i.e. a whole holder at 7200 dpi). Anything else writes PPM. TIFF data is
compressed on a worker thread so reading from the scanner never waits for it.

`init` follows the power-on of the newer Windows software, which also writes
0x8A–0x92 = 0 and 0x114/0x115 from the model file. `--older-driver-sequence` leaves
those out, as older versions of the Windows software do. On the hardware both give the
same result (see NOTES.md, "Recording04").

The scan pulls the holder through the scanner: keep about 25 cm free behind it.

Device access without root: install `packaging/udev/60-scan135.rules` to
`/etc/udev/rules.d/` and replug the scanner. Local desktop users get access via
`uaccess`; over SSH/headless, be a member of `plugdev`.

## Roadmap

1. ~~Decode the USB protocol and scan sequence from captures~~
2. ~~Read-only access to the real scanner from Linux~~
3. ~~Device initialisation (power-on sequence: register defaults, AFE, GPIO)~~ (`scan135ctl init`)
4. ~~Holder load/eject and button events~~ (`scan135ctl load` / `eject` / `watch`)
5. ~~Calibration (AFE offset/gain, shading) and a first 600 dpi scan~~ (`scan135ctl calibrate` / `scan`)
6. ~~All resolutions, IR, negative film~~ (600–7200 dpi; gray modes not yet)
7. ~~16-bit TIFF output~~ (RGB/RGBI, deflate)
8. IR dust removal (`scan135ctl dust`; colour film only; tried on colour slides at 2400 dpi)
9. Frame splitting (`scan135ctl split`; strip and slide holder)

Open hardware questions are tracked at the end of [NOTES.md](NOTES.md#open-questions-need-hardware).

## Design rules

- C++17, CppCoreGuidelines; RAII for every resource (libusb context, handle,
  claimed interface, descriptors).
- Errors are exceptions derived from `scan135::Error` (`ProtocolError`,
  `UsbError`, `ConfigError`); misuse throws `std::out_of_range` /
  `std::invalid_argument` / `std::length_error`.
- Input files are untrusted: size limits, strict parsing, no path traversal in
  `#INCLUDE`, cycle and depth limits.
- Inputs are validated before any USB traffic, so invalid requests never leave the
  device half configured.
- Every unit gets unit tests; hardware access goes through the abstract
  `usb::Transport` so it can be mocked.
- Every public declaration has a Doxygen comment; the `scan135_docs` target fails on
  any warning and must build before a change is committed.

### Embedding: bindings, plugins, subprojects

The library is also built into other projects (the Python bindings, plugins, CMake
subprojects). These rules keep that working; a change must not undo them.

- **Position-independent always.** `scan135_configure_target()` sets
  `POSITION_INDEPENDENT_CODE ON` for every target, unconditionally. Never tie it to an
  option such as `SCAN135_ENABLE_HARDENING`: the static libraries must link into
  shared objects.
- **Install rules are opt-in and in a component.** Every `install()` sits inside
  `if(SCAN135_INSTALL)` (default `PROJECT_IS_TOP_LEVEL`) and names a `COMPONENT`
  (`scan135_development` for headers, libraries and CMake files, `scan135_tools` for
  programs), so a parent project's install never ships scan135's files.
- **Line data from any buffer.** Every public function that takes a line of samples as
  `const std::vector<…>&` also takes `(const Sample* data, std::size_t size)`; the vector
  overload forwards to the pointer one. (C++17 has no `std::span`.) Null data throws
  `std::invalid_argument`.
- **Long waits are cancellable.** Every call that can wait on the user or the device for
  more than a second takes an optional `std::function<bool()> cancelled`
  (`device::CancelCheck`), asks it at least every `device::kEventSlice` and returns as on
  timeout when it says true. Callbacks into the caller (line sinks, outputs) may throw to
  abort; the documentation says what state that leaves.
- **Value types compare.** Public plain structs (requests, options, results such as
  `ScanRequest`, `Frame`, `DeviceEvent`, `DustOptions`) have memberwise `operator==` and
  `operator!=` as hidden friends. A new field goes into the comparison and its test.
- **Limits are public, and there is only one copy.** Values a caller needs to offer or
  check choices (`genesys::kSupportedDpi`, `kHolderAreaInches`, `max_scan_lines()`) are
  declared in the public headers, and the library's own checks use those declarations,
  not private copies in a `.cpp`.
- **Caller-implemented interfaces are shared.** Objects a caller may implement in
  another language (`usb::Transport`) are taken as `std::shared_ptr`, so the caller can
  keep its own reference; a `std::unique_ptr` still converts.
- **Names for display are consistent.** Strings from `to_string()` functions are lower
  case ("holder inserted", "eject button").

## License

MIT, see [LICENSE](LICENSE).

## Disclaimer

This is an independent project, not affiliated with or endorsed by Plustek Inc.
"Plustek" and "OpticFilm" are trademarks of Plustek Inc. and are used here only to
name the hardware this library works with. Use at your own risk.
