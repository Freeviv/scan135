# Using the scan135 library

scan135 drives the Plustek OpticFilm 135i film scanner (USB 07b3:1436) natively,
without the vendor software. This guide is for programs that use the library;
`scan135ctl` (see the [README](../README.md)) is a diagnostics tool built on its
lower layers.

> **Status:** version 0.1, the API is not stable yet (a new minor version may break
> it). Developed and tested on Linux. Every scan mode follows rules measured on the
> Windows driver, but not every combination has run on the scanner yet (see
> [Scan modes](#scan-modes)).

Contents:
[Building against scan135](#building-against-scan135) ·
[A complete program](#a-complete-program) ·
[The Scanner class](#the-scanner-class) ·
[Image data](#image-data) ·
[Writing TIFF](#writing-tiff) ·
[Reusing a calibration](#reusing-a-calibration) ·
[Errors and device state](#errors-and-device-state) ·
[Threads and timing](#threads-and-timing) ·
[Lower layers](#lower-layers) ·
[Testing without a scanner](#testing-without-a-scanner) ·
[Scan modes](#scan-modes) ·
[Limitations](#limitations)

## Building against scan135

Requirements: a C++17 compiler, CMake ≥ 3.25, `libusb-1.0` (for `scan135::usb`) and
zlib (for `scan135::tiff`). On Debian/Ubuntu:
`sudo apt install pkg-config libusb-1.0-0-dev zlib1g-dev`.

**Installed** (`cmake --install`), then in your project:

```cmake
find_package(scan135 0.1 REQUIRED)
target_link_libraries(my_app PRIVATE scan135::usb scan135::tiff)
```

**As a subproject**, without installing:

```cmake
include(FetchContent)
FetchContent_Declare(scan135
    GIT_REPOSITORY <url of this repository>
    GIT_TAG        v0.1.0-beta.2)   # a release tag, or a commit hash
FetchContent_MakeAvailable(scan135)   # or: add_subdirectory(path/to/scan135)
target_link_libraries(my_app PRIVATE scan135::usb scan135::tiff)
```

As a subproject, scan135 builds only its libraries: tools, examples and tests
(`SCAN135_BUILD_TOOLS`, `SCAN135_BUILD_EXAMPLES`, `SCAN135_BUILD_TESTS`) default to off,
and so do its install rules (`SCAN135_INSTALL`), so installing your project (e.g. a
Python wheel) does not ship scan135's headers and libraries. Turned on, they are in the
install component `scan135_development` (`scan135_tools` for `scan135ctl`).

The libraries are always built position-independent, so the static libraries can be
linked into a shared object (a Python extension, a plugin), with or without
`SCAN135_ENABLE_HARDENING`.

| Target | Contents | Dependencies |
|---|---|---|
| `scan135::core` | `Scanner`, protocol, model-file parser, scan planning, calibration, scan, image processing | none |
| `scan135::usb` | `usb::open_scanner()`, `usb::LibusbTransport`; the only code that touches the OS | `scan135::core`, libusb-1.0 |
| `scan135::tiff` | `image::TiffWriter`, `image::TiffReader` (16-bit TIFF, deflate) | `scan135::core`, zlib |

`SCAN135_WITH_LIBUSB` and `SCAN135_WITH_TIFF` (both on) switch the last two off.

`scan135/version.hpp` gives the version the program was built against
(`scan135::kVersion`, e.g. `"0.1.0-beta.2"`, and `kVersionMajor/Minor/Patch`). While
the major version is 0, a new minor version may change the API: `find_package(scan135 0.1)`
accepts 0.1.x only.

**Device access:** a program needs read/write access to the USB device. Install
`packaging/udev/60-scan135.rules` to `/etc/udev/rules.d/`; desktop users get access
through `uaccess`, remote (SSH) users must be in the `plugdev` group.

**Model file:** the library needs the scanner's model file `Scanapi_07b3_1436.ini`
from the Windows driver package (register defaults, calibration constants). It is
not part of this repository; your program has to be given its path.

## A complete program

[`examples/scan_holder.cpp`](../examples/scan_holder.cpp) initialises the scanner if
needed, waits for a holder, scans it completely into a TIFF and ejects it. It is
built with the project (`build/<preset>/examples/scan_holder`), so it always matches
the current API:

```sh
./build/debug/examples/scan_holder path/to/Scanapi_07b3_1436.ini scans/holder.tif 1200
```

The core of it:

```cpp
#include "scan135/device/scan.hpp"         // ScanReport
#include "scan135/genesys/scan_plan.hpp"   // ScanRequest, ScanPlan
#include "scan135/image/tiff_writer.hpp"
#include "scan135/scanner.hpp"
#include "scan135/usb/open_scanner.hpp"

using namespace std::chrono_literals;

const scan135::genesys::ScanRequest request{1200, scan135::genesys::FilmMode::Positive,
                                            /*infrared=*/false, /*lines=*/12000};
const auto plan = scan135::Scanner::plan(request);           // checks the request

scan135::Scanner scanner = scan135::usb::open_scanner(model_file);
scanner.initialise();                                         // power-on, if not done yet
if (!scanner.load_holder(120s, [](scan135::LoadPrompt p) { /* tell the user */ })) {
    return; // nobody inserted a holder
}

std::ofstream file("holder.tif", std::ios::binary);
scan135::image::TiffWriter tiff(file, {static_cast<std::uint32_t>(plan.geometry.output_pixels),
                                       static_cast<std::uint32_t>(request.lines),
                                       static_cast<std::uint16_t>(scan135::Scanner::channels(request)),
                                       request.dpi});
scanner.scan(request, [&tiff](const std::vector<std::uint16_t>& line) { tiff.write_line(line); });
tiff.finish();

scanner.eject_holder();
```

## The Scanner class

`scan135::Scanner` (`scanner.hpp`) owns the USB connection and the model file and
offers the operations an application needs. Every call blocks until the device has
finished.

`scanner.hpp` keeps its implementation private (pimpl) and only declares the types
in its signatures. Include the headers of the types you use:

| Type | Header |
|---|---|
| `genesys::ScanRequest`, `genesys::ScanPlan` | `genesys/scan_plan.hpp` |
| `device::ScanReport` | `device/scan.hpp` |
| `device::CalibrationResult` | `device/calibration.hpp` |
| `device::DeviceEvent` | `device/events.hpp` |
| `device::MotionTiming` | `device/holder.hpp` |
| `device::PowerOnOptions` | `device/power_on.hpp` |
| `config::DeviceConfig` | `config/device_config.hpp` |

### Opening

```cpp
scan135::Scanner scanner = scan135::usb::open_scanner("path/to/Scanapi_07b3_1436.ini");
```

`open_scanner()` loads the model file first (a malformed file throws `ConfigError`
before any USB access), then opens the first 135i over libusb (`UsbError` if it is
missing, not accessible, or claimed by another process). `Scanner` is movable, not
copyable; the connection is closed when it is destroyed.

Without `scan135::usb` (e.g. with your own transport):
`Scanner(std::shared_ptr<usb::Transport>, Scanner::load_model(path), timing)`
(a `std::unique_ptr` converts; a `std::shared_ptr` lets the caller keep its own reference).

### Power-on

After the scanner is switched on it needs the power-on sequence once (registers,
clocks, analog front end; no motor movement):

```cpp
scanner.initialise();   // returns true if it ran, false if the scanner was initialised already
```

`initialised()` only asks. Everything that moves the motor or scans throws
`ProtocolError("scanner is not initialised …")` without it.

### The film holder

The user pushes the holder into the slot; the scanner reports the insertion and the
host must start the feed **while the holder is still being pushed** — the rollers
do not catch a holder resting in the slot. `load_holder()` handles all of this:

```cpp
bool loaded = scanner.load_holder(std::chrono::seconds{120}, [](scan135::LoadPrompt p) {
    if (p == scan135::LoadPrompt::RemoveHolder) { /* "pull the holder out of the slot" */ }
    if (p == scan135::LoadPrompt::InsertHolder) { /* "push the holder in" */ }
});
```

- Returns `true` at once if a holder is inside already.
- A holder resting in the slot (not fed) has to come out first: `RemoveHolder`.
- Old queued insertion events are discarded; only an insertion while the entrance
  sensor sees a holder counts.
- Returns `false` if nothing happened within the timeout.
- A third argument, `std::function<bool()> cancelled`, is asked at least every 250 ms
  while waiting for the user; returning `true` ends the wait (e.g. on Ctrl+C) and
  `load_holder()` returns `false` with nothing moved. A feed already started is not
  interrupted.

`holder()` tells where a holder is (`None`, `AtEntrance`, `Inside`), `eject_holder()`
pushes it out at the front.

**The holder passes out at the back of the scanner during a scan:** leave about
25 cm free behind it.

### Scanning

A scan is described by a `genesys::ScanRequest`:

| Field | Meaning |
|---|---|
| `dpi` | 600, 1200, 1800, 2400, 3600 or 7200 (`genesys::kSupportedDpi`) |
| `film` | `FilmMode::Positive` or `FilmMode::Negative` (negative: slightly wider window) |
| `infrared` | `true` adds an IR channel (a second exposure per line) |
| `lines` | output lines from the holder head, 1 … `genesys::max_scan_lines(dpi)` = 10 × dpi (`kHolderAreaInches`: the whole holder) |

```cpp
const scan135::genesys::ScanPlan plan = scan135::Scanner::plan(request);
// plan.geometry.output_pixels: line width; Scanner::channels(request): 3 or 4

scan135::device::ScanReport report = scanner.scan(request, sink);
```

`plan()` throws `std::invalid_argument` for an unsupported request, without device
access. `scan()` needs a holder inside. It

1. calibrates (lamp, AFE offsets and gains, dark and white shading; about 5–10 s,
   no motor movement),
2. scans, calling `sink` once per output line ([Image data](#image-data)),
3. switches the lamp off,
4. waits until the holder has travelled back home.

When it returns the holder is at the scan start again: scan again or eject.
`ScanReport` holds the calibration (`report.calibration`), the line counts and the
status values.

`calibrate(mode)` runs the calibration alone (no holder needed); its result can be
reused, see [below](#reusing-a-calibration).

**Stopping a scan:** the sink may throw; this is the supported way to abort a scan.
`scan()` then ends the scan (end-scan command), switches the lamp off, restores the
clocks and GPIOs and rethrows the sink's exception unchanged, without waiting for the
holder. The scanner drives the holder home by itself: on the scanner (one abort at
600 dpi, NOTES.md) it was back about 5 s later. Before the next `scan()` or
`eject_holder()`, wait until `holder()` is `Inside` and the motor has stopped; `scan()`
refuses with "motor is running" before that. If the holder does not come back, treat
it as after a `ProtocolError` ([Errors and device state](#errors-and-device-state)).

**Durations measured on the scanner:** 600 dpi whole holder ~45 s (with IR ~70 s),
3600 dpi 2 inches ~40 s, 7200 dpi whole holder ~9.5 min, each including calibration
and the return.

### Events

`wait_for_event(timeout)` returns the next button press or holder insertion
(`device::Event::PositiveButton`, `NegativeButton`, `CustomButton`, `EjectButton`,
`HolderInserted`), `std::nullopt` on timeout. `wait_for_event(timeout, cancelled)`
also returns `std::nullopt` once `cancelled()` returns `true` (asked at least every
250 ms). `device::to_string(kind)` gives a lower-case name ("eject button"). Mapping
buttons to actions is up to the application.

## Image data

`sink` receives `const std::vector<std::uint16_t>&`, one line per call, in order
(`TiffWriter::write_line()`, `DustRemover::push()`, `FrameFinder::push()` and
`FrameSplitter::push()` also take a pointer and a size, for data that is not in a
`std::vector`, e.g. a numpy array):

- **Samples:** pixel-interleaved, `R,G,B` per pixel, or `R,G,B,IR` with
  `infrared`. Width `plan.geometry.output_pixels` pixels.
- **Count:** exactly `request.lines` lines. The extra lines the scanner reads for
  the colour offsets are consumed internally.
- **Already done:** colour channels aligned (the R, G, B sensor rows are lines
  apart), at 7200 dpi the two staggered CCD rows realigned, at 2400 dpi the
  3600 dpi line scaled down, mirrored as the model file says (`HorizontalMirror`;
  the result looks as seen from the top of the holder).
- **Not done:** negative film is delivered as scanned, **not inverted**; no colour
  management or gamma (linear sensor values after shading).
- **Levels:** shading puts open light (no film) at the model file's `PIXELGAIN`,
  above 65535, so empty holder windows clip at 65535 on purpose; film lies below.
- **Orientation:** line 0 is above the holder head; the code holes and frames
  follow. Lines are mirrored so pictures read the right way round. `image::read_holder_code()` /
  `classify_holder()` identify the holder type (strip or slide holder) from the first lines.

Widths for positive film: 864 px (600 dpi), 1728, 2592, 3456, 5184, 10368 px (7200 dpi);
negative film is slightly wider (876 px at 600 dpi).

## Writing TIFF

`image::TiffWriter` (target `scan135::tiff`) writes 16-bit TIFF line by line:

```cpp
std::ofstream file("out.tif", std::ios::binary);
scan135::image::TiffFormat format;
format.width = static_cast<std::uint32_t>(plan.geometry.output_pixels);
format.height = static_cast<std::uint32_t>(request.lines);
format.channels = static_cast<std::uint16_t>(scan135::Scanner::channels(request)); // 1, 3 or 4
format.dpi = request.dpi;          // resolution tags (0: none)
scan135::image::TiffWriter tiff(file, format);
// ... tiff.write_line(line) for every line ...
tiff.finish();                     // writes the directory; without it the file is unreadable
```

- 3 channels → RGB, 4 → RGB plus IR as an "unspecified" extra sample (RGBI, the
  layout other film-scanner software uses), 1 → greyscale.
- Deflate with the horizontal predictor by default (`deflate_level` 1, about a
  third smaller than uncompressed on film scans); `TiffCompression::None` turns it off.
- BigTIFF is chosen automatically when the file could exceed 4 GiB (a whole holder
  at 7200 dpi); `big_tiff = true` forces it.
- The stream must be seekable (a file or a string stream). The writer does not own it.
- `write_line()` throws if a line has the wrong length or too many lines come;
  `finish()` throws unless exactly `height` lines were written.

`image::TiffReader` (same target) reads such files back line by line, for
post-processing: little-endian classic TIFF or BigTIFF, 16-bit chunky samples in
strips, uncompressed or deflate. Other layouts throw `FileFormatError`.

## Dust removal

`image::DustRemover` removes dust and scratches from RGBI scans (`--ir`) using the IR
channel, as a streaming filter: RGBI lines in, cleaned RGB lines out, a few hundred
lines of memory even at 7200 dpi.

```cpp
scan135::image::DustRemover remover(width, scan135::image::dust_options_for(dpi),
                                    [&](const scan135::image::Line& rgb) { tiff.write_line(rgb); });
// ... remover.push(rgbi_line) for every line (e.g. as the scan's LineSink) ...
remover.finish();                                  // emits the last lines
if (remover.stats().defect_fraction() > 0.02) {    // IR shows the picture: see below
}
```

How it works (details in `dust.hpp`): a morphological closing of the IR channel
gives the clean film level, filling dark features up to about 0.6 mm wide (dust,
scratches of any length) but keeping large ones (holder, frame edges). Pixels clearly
more than 8 % (and at least 3000 counts) below it are defects. Isolated defects
(dust, fibres, hairs) are filled from the nearest clean pixels; dense ones
(fingerprints, smudges) get R, G and B divided by the IR loss, which keeps the image
under them. Division is not used for single specks because the scanner's IR image is
noticeably blurred (focus is set for visible light): a speck's IR dip is wider and
shallower than its visible shadow. `scan135ctl dust in.tif out.tif` applies it to a
saved RGBI TIFF (`--threshold 0.9` is less eager, `--radius N` sets the largest
defect size).

Tried on a 2400 dpi scan of four colour slides: 1.0 % of the film marked, dust,
fibres and a fingerprint removed, no visible damage to image detail.

It only works on film whose image is transparent to IR: colour negatives, slides
and chromogenic black-and-white film. In silver black-and-white film (and
Kodachrome) the picture itself blocks IR; the defect fraction then comes out at tens
of percent, and `scan135ctl dust` refuses to write the result.

## Splitting frames

`image::FrameFinder` finds the frames of a whole-holder scan; `image::FrameSplitter`
cuts them out. Both stream, so the finder needs one pass over the scan and the
splitter a second:

```cpp
scan135::image::FrameFinder finder(width, channels, dpi);
for (const auto& line : scan) {                       // first pass
    finder.push(line);
}
const scan135::image::FrameLayout layout = finder.finish();   // holder type, frames
std::vector<scan135::image::Frame> frames;
for (const auto& f : layout.frames) {
    if (!f.empty) {
        frames.push_back(f);
    }
}
scan135::image::FrameSplitter splitter(width, channels, frames,
    [&](std::size_t frame, const scan135::image::Line& line) { /* frames[frame] gets line */ });
for (const auto& line : scan) {                       // second pass
    splitter.push(line);
}
```

The finder keeps only a 200 dpi brightness map (about 4 MB for a whole holder at any
resolution). It reads the holder type from the code holes and then looks for the
straight, full-width edges between the dark holder and its windows: for the strip
holder a rigid grid of 6 windows (36.0 x 24.1 mm, 37.9 mm pitch), for the slide holder
each mount opening by itself. Frames come out accurate to about 0.13 mm and shrunk by
`FrameOptions::inset_mm` (0.2 mm) to keep the holder edge out; a window with no film
in it is marked `empty`. `scan135ctl split scan.tif out/frame` writes
`out/frame_1.tif` and so on (`--list` only prints the frames, `--all` keeps empty ones).

Frames are cut as they lie in the holder: rotating them (portrait frames, slides put
in upside down) is up to the application.

## Reusing a calibration

Every `scan(request, sink)` calibrates first, as the Windows driver always does. For
several scans in a row in the same mode the calibration can be reused:

```cpp
const scan135::device::CalibrationResult calibration = scanner.calibrate(request);
// or: the calibration of a previous scan, report.calibration
scanner.scan(request, calibration, sink);
```

Instead of measuring, the scan writes the stored AFE settings and shading tables and
gives the lamp about two seconds to settle; that saves about 5 s per scan. The
calibration must come from the same resolution, film type and IR setting
(`CalibrationResult::mode`); otherwise `scan()` throws `std::invalid_argument`
before touching the device. The lamp and sensor drift with temperature, so do not
keep a calibration for long; a fresh one is the safe default.

## Errors and device state

Errors are exceptions (`error.hpp`):

| Exception | When |
|---|---|
| `scan135::UsbError` (`code()`) | a USB transfer failed, device missing or busy |
| `scan135::ProtocolError` | unexpected device answer, timeouts, wrong device state ("not initialised", "motor is running", "no film holder inside", "the holder stopped before reaching home") |
| `scan135::ConfigError` (`line()`) | malformed model file, missing values, mode not in the model file |
| `scan135::FileFormatError` | `TiffReader`: not a TIFF, unsupported layout, damaged strip |
| `std::invalid_argument` | invalid request (unsupported dpi, line count), calibration of another mode — thrown before the device is touched |
| `std::runtime_error` | calibration finds no light |

These four derive from `scan135::Error`.

What the library guarantees on errors:

- `calibrate()` and `scan()` switch the lamp off and restore the GPIOs on every exit,
  also when they throw.
- Motor moves that do not end in time are stopped (motor power off).
- After a `ProtocolError` in a holder move or scan, the holder may be anywhere: check
  `holder()` and ask the user where it is before moving it again. A holder left at
  the back comes out with repeated `eject_holder()` calls, each moving it a short way
  toward the front (nominally 22 mm; about 1 cm per call was seen with a holder stuck
  at the back).
- Once so far, the scanner hung in the first calibration read and kept reporting a
  running acquisition (0x101 = 0xC9); only switching it off and on helped, then
  `initialise()` again. The cause is unknown (NOTES.md, open question C).

## Threads and timing

- All calls block. A full 7200 dpi scan takes about 9.5 minutes; run it on a worker
  thread if your program has a UI.
- `Scanner` is **not thread-safe**: use it from one thread at a time. Only one process
  can open the scanner.
- **`sink` runs inside the USB read loop.** Keep it short. If it is slower than the
  scanner (up to ~8 MB/s), the scanner's buffer fills up, and how the scanner behaves
  then has not been tested. For anything expensive, queue the line and process it on
  another thread, as `scan135ctl` does for TIFF compression (`AsyncOutput` in
  `tools/scan135ctl.cpp`). Deflate level 1 is several times faster than the scanner
  in an optimised build, so writing TIFF directly in the sink, as the example does,
  is fine there.
- `device::MotionTiming` (passed to `open_scanner()` or the constructor) holds all
  waits and timeouts and the `sleep` function; `default_motion_timing()` sleeps for
  real. Tests pass a fake `sleep` that only records.

## Lower layers

`Scanner` combines functions that are public too, for programs that need finer
control. `scanner.protocol()`, `scanner.transport()` and `scanner.model()` give access
to them.

| Namespace | Header | What it is for |
|---|---|---|
| `usb` | `usb/transport.hpp`, `usb/libusb_transport.hpp` | `Transport` interface, `LibusbTransport::open()` |
| `genesys` | `genesys/protocol.hpp` | `Protocol`: register and bulk access over a `Transport` |
| `genesys` | `genesys/scan_plan.hpp`, `genesys/scan_geometry.hpp` | `plan_scan()`: `ScanRequest` → `ScanPlan` |
| `config` | `config/registry_ini.hpp`, `config/device_config.hpp` | model file, `DeviceConfig::resolve(mode)` |
| `device` | `device/power_on.hpp` | `power_on()`, `make_power_on_plan()` |
| `device` | `device/events.hpp` | `wait_for_event()`, `drain_events()`, `wait_for_holder_insertion()` |
| `device` | `device/holder.hpp` | `holder_present()`, `holder_at_entrance()`, `feed_holder()`, `eject_holder()` |
| `device` | `device/calibration.hpp` | `calibrate()`, `calibration_constants()`, `calibration_setup_registers()` |
| `device` | `device/scan.hpp` | `scan()` (with or without a stored calibration), `model_file_mode()`, `scan_options()` |
| `image` | `image/holder_code.hpp`, `image/line_aligner.hpp`, `image/frames.hpp`, … | holder type, channel alignment, resampling, frames |

What `Scanner::scan()` does with them, for a mode `request`:

```cpp
const config::Settings mode = model.resolve(device::model_file_mode(request));  // e.g. "Positive/Color/1200"
device::scan(protocol, device::calibration_setup_registers(mode), device::calibration_constants(mode),
             genesys::plan_scan(request), device::scan_options(mode), timing, sink);
```

`tools/scan135ctl.cpp` uses these functions directly and is a further example.

## Testing without a scanner

Everything above `usb::Transport` is independent of the hardware. Implement its five
virtual functions (`control_out`, `control_in`, `bulk_out`, `bulk_in`,
`interrupt_in`) to simulate the scanner, construct `Scanner` with it and a
`MotionTiming` whose `sleep` does nothing. The project's own tests do this with a
scripted fake (`tests/fake_scanner.hpp`, `tests/test_scanner.cpp`; not part of the
installed API), which answers register reads from queues and logs every write.

## Scan modes

| dpi | Positive | Negative | With IR |
|---|---|---|---|
| 600 | scanned | scanned | scanned (positive) |
| 1200 | calibrated | — | — |
| 1800 | — | — | — |
| 2400 | — | scanned (1 inch) | calibrated |
| 3600 | — | scanned (2 inches, no IR) | — |
| 7200 | scanned (whole holder) | — | — |

"scanned" = has run on the scanner and the image was checked; "calibrated" = only
the calibration has run there; "—" = not run on the hardware yet. All modes use the
same rules, derived from recordings of the Windows driver in every mode, and are
covered by unit tests. Two special cases:

- **3600 dpi without IR** uses one register value (0x2B) that was never recorded;
  the value of 2400 dpi is used and works on the scanner.
- **Greyscale** modes exist in the model file but are not implemented.

Scans with a reused calibration have not run on the scanner yet.

## Limitations

- No preview scan and no partial scans: a scan always starts at the holder head, and
  `lines` sets how far it goes. Single frames are cut from the result afterwards
  (`image::FrameFinder`), tried on the strip holder (B&W negatives, 600-3600 dpi) and
  the slide holder (2400 dpi, with and without IR).
- Dust removal (`image::DustRemover`) is tried on one colour slide scan (2400 dpi) so
  far, not yet on colour negatives or at other resolutions.
- Negative inversion and colour correction are up to the application.
- Linux only so far; the libusb transport should work on macOS and Windows (with
  WinUSB) but has not been tried there.
