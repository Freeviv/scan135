#include "scan135/device/calibration.hpp"

#include "calibration_internal.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/scan_geometry.hpp"
#include "scan135/genesys/scan_plan.hpp"
#include "scan135/util/text.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>

namespace scan135::device {

namespace {

using genesys::RegisterWrite;
using std::chrono::milliseconds;

// --- register blocks recorded for 600 dpi colour without IR ----------------------
// (recording01/full_size_no_ir, Windows driver, in the order it wrote them).
// They are templates: mode_blocks() replaces the values that depend on the
// mode (resolution, window, line count, line length, 0x2B, acceleration).

constexpr std::string_view kSegmentBlock =
    "0d0=0a 0d1=0a 0d2=0a 0e0=00 0e1=68 0e2=0b 0e3=00 0e4=0b 0e5=01 0e6=15 0e7=99 0e8=15 0e9=9a 0ea=20 0eb=32 "
    "0ec=20 0ed=33 0ee=2a 0ef=cb 0f0=2a 0f1=cc 0f2=35 0f3=64 0f4=35 0f5=65 0f6=3f 0f7=fd 0f8=05";

// 1 line of 512 pixels: offset probes.
constexpr std::string_view kOffsetReadBlock =
    "003=30 02c=04 02d=b0 080=00 081=23 082=00 083=00 084=23 085=00 086=02 087=23 004=42 001=02 005=40 002=00 "
    "0a2=00 0a3=00 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 01d=00 0a4=00 0a5=01 0ac=00 0ad=01 00d=04 "
    "025=00 026=00 027=01 028=00 029=2a 02a=e3 02b=01";

// 1 line of 5184 pixels: gain read.
constexpr std::string_view kGainReadBlock =
    "001=02 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 02c=04 02d=b0 002=00 0a2=00 0a3=00 "
    "01d=00 0a4=00 0a5=01 0ac=00 0ad=01 080=00 081=23 082=00 083=00 084=23 085=00 086=14 087=63 025=00 026=00 "
    "027=01 028=00 029=2f 02a=73 02b=04";

// Back to 512 pixels for the second offset pass (only the window changes).
constexpr std::string_view kOffsetReadAgainBlock = "082=00 083=00 084=23 085=00 086=02 087=23";

// 128 lines of 864 pixels, lamp off.
constexpr std::string_view kDarkReadBlock =
    "001=02 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 002=00 080=00 081=23 082=00 083=00 "
    "084=23 085=00 086=14 087=63 02c=00 02d=c8 0a2=00 0a3=01 01d=00 0ac=00 0ad=01 00d=07 0a4=00 0a5=01 025=00 "
    "026=00 027=80 028=00 029=2b 02a=3b 02b=01";

// 128 lines of 864 pixels, lamp on, shading active.
constexpr std::string_view kWhiteReadBlock =
    "001=22 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 080=00 081=23 082=00 083=00 084=23 "
    "085=00 086=14 087=63 02c=00 02d=c8 002=00 0a2=00 0a3=00 01d=00 0ac=00 0ad=01 00d=07 01c=00 0a4=00 0a5=0b "
    "0aa=00 0ab=0b 028=00 029=2b 02a=3b 02b=07 025=00 026=00 027=80";

// --- the same reads recorded for 600 dpi colour with IR (toggle mode) ------------
// (recording01/full_size_ir): two lines per line, other segment table.

constexpr std::string_view kToggleSegmentBlock =
    "0d0=0a 0d1=1a 0e0=00 0e1=a8 0e2=0b 0e3=35 0e4=0b 0e5=36 0e6=15 0e7=c3 0e8=15 0e9=c4 0ea=20 0eb=51 0ec=20 0ed=52 "
    "0ee=2a 0ef=df 0f0=2a 0f1=e0 0f2=35 0f3=6d 0f4=35 0f5=6e 0f6=3f 0f7=fb 0f8=05";

constexpr std::string_view kToggleOffsetReadBlock =
    "003=30 02c=04 02d=b0 080=00 081=23 082=00 083=00 084=23 085=00 086=02 087=23 004=42 001=02 005=40 002=00 "
    "0a2=00 0a3=00 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 01d=00 0a4=00 0a5=01 0ac=00 0ad=01 025=00 "
    "026=00 027=02 028=00 029=2a 02a=b7 02b=03";

constexpr std::string_view kToggleGainReadBlock =
    "001=02 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 02c=04 02d=b0 002=00 0a2=00 0a3=00 "
    "01d=00 0a4=00 0a5=01 0ac=00 0ad=01 080=00 081=23 082=00 083=00 084=23 085=00 086=14 087=63 025=00 026=00 "
    "027=02 028=00 029=2f 02a=47 02b=1f";

constexpr std::string_view kToggleDarkReadBlock =
    "001=02 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 002=00 080=00 081=23 082=00 083=00 "
    "084=23 085=00 086=14 087=63 02c=00 02d=c8 0a2=00 0a3=01 01d=00 0ac=00 0ad=01 00d=07 0a4=00 0a5=01 025=00 "
    "026=01 027=00 028=00 029=2b 02a=0f 02b=06";

constexpr std::string_view kToggleWhiteReadBlock =
    "001=22 004=42 005=40 03d=00 03e=00 03f=01 0a6=00 0a7=01 0a8=00 0a9=01 080=00 081=23 082=00 083=00 084=23 "
    "085=00 086=14 087=63 02c=00 02d=c8 002=00 0a2=00 0a3=00 01d=00 0ac=00 0ad=01 00d=07 01c=00 0a4=00 0a5=0b "
    "0aa=00 0ab=0b 028=00 029=2b 02a=0f 02b=07 025=00 026=01 027=00";

/** @brief The recorded register blocks (templates) of one exposure mode. */
struct BlockTemplates {
    std::string_view segments;
    std::string_view offset;
    std::string_view gain;
    std::string_view offset_again;
    std::string_view dark;
    std::string_view white;
};

constexpr BlockTemplates kNoIrBlocks{kSegmentBlock,         kOffsetReadBlock, kGainReadBlock,
                                     kOffsetReadAgainBlock, kDarkReadBlock,   kWhiteReadBlock};
constexpr BlockTemplates kToggleBlocks{kToggleSegmentBlock,   kToggleOffsetReadBlock, kToggleGainReadBlock,
                                       kOffsetReadAgainBlock, kToggleDarkReadBlock,   kToggleWhiteReadBlock};

constexpr std::size_t kOffsetReadWidth = 512;
constexpr std::size_t kGainReadWidth = 5184; // both CCD rows at 7200 dpi: twice as wide

/**
 * @brief Values of the calibration reads that are recorded per resolution, not
 * computed (recording00..05; positive and negative alike). 0x2B of the dark
 * read even differs between sessions of the same mode; one recorded value is used.
 */
struct ShadingReadValues {
    unsigned dpi;
    std::uint8_t reg_0x1d;     ///< 0 binned, 1 at 2400/3600, 2 at 7200 dpi
    std::uint8_t dark_0x2b;    ///< without IR
    std::uint8_t dark_0x2b_ir; ///< with IR
    std::uint8_t white_0x2b;
    std::uint8_t white_acceleration; ///< 0xA4/A5 and 0xAA/AB of the white read
    std::uint8_t gain_0x2b;          ///< 0x2B of the gain read
};
constexpr std::array<ShadingReadValues, 6> kShadingReadValues{{{600, 0, 0x01, 0x06, 0x07, 0x0B, 0x1F},
                                                               {1200, 0, 0x0B, 0x0B, 0x0D, 0x0B, 0x1F},
                                                               {1800, 0, 0x10, 0x10, 0x13, 0x0B, 0x1F},
                                                               {2400, 1, 0x1F, 0x1F, 0x1F, 0x04, 0x1F},
                                                               {3600, 1, 0x1F, 0x1F, 0x1F, 0x04, 0x1F},
                                                               {7200, 2, 0x3D, 0x3D, 0x3D, 0x03, 0x3D}}};
// 0x2B of the probe reads (newer driver, recording03..05; the same at every
// resolution).
constexpr std::uint8_t kProbe0x2b = 0x03;

// Registers and values used around the reads.
constexpr std::uint16_t kRegScanControl = 0x01; // bit0 SCAN, bit1 shading area?, bit5 shading
constexpr std::uint8_t kScanIdle = 0x02;
constexpr std::uint8_t kScanIdleShading = 0x22;
constexpr std::uint8_t kScanStartBit = 0x01;
constexpr std::uint16_t kRegLamp = 0x03;
constexpr std::uint8_t kLampOn = 0x30;
constexpr std::uint8_t kLampOff = 0x20;
constexpr std::uint8_t kLampPulse = 0x10;
constexpr std::uint8_t kLampIdle = 0x00;
constexpr std::uint16_t kRegClear = 0x0D;
constexpr std::uint8_t kClearAll = 0x07;
constexpr std::uint16_t kRegStart = 0x0F;
constexpr std::uint16_t kRegShutter = 0x15; // INI ShutterReg = 0x15,0x10
constexpr std::uint8_t kShutterBit = 0x10;
constexpr std::uint16_t kRegGpioOutputs = 0x32;
constexpr std::uint8_t kLoaderGpioBit = 0x02;
constexpr std::uint16_t kRegShadingDone = 0x0A;
constexpr std::uint8_t kShadingDoneValue = 0x48;
constexpr std::uint8_t k8cClockIdle = 0x0D;
constexpr std::uint8_t k8cClockScan = 0x0E;
constexpr std::uint8_t k8cIndexClock1 = 0x10;
constexpr std::uint8_t k8cIndexClock2 = 0x13;

constexpr std::uint16_t kRegAfeAddress = 0x51;
constexpr std::uint16_t kRegAfeDataHigh = 0x5D;
constexpr std::uint16_t kRegAfeDataLow = 0x5E;
constexpr std::uint8_t kAfeFirstGain = 2;
constexpr std::uint8_t kAfeFirstOffset = 5;
constexpr std::uint8_t kInitialGain = 0x1C;

// Shading tables: the first exposure's at 0x14000 (no IR: the only one; toggle:
// IR), the second exposure's at 0x34000 (toggle: visible).
constexpr std::uint32_t kShadingAddress = 0x10014000;
constexpr std::uint32_t kSecondShadingAddress = 0x10034000;

// Toggle mode: IR exposure on (model file 0x19 = 08, IRMASK = 0x32,0x20,0x20).
constexpr std::uint16_t kRegToggle = 0x19;
constexpr std::uint8_t kToggleOn = 0x08;
constexpr std::uint8_t kToggleOff = 0x00;
constexpr std::uint8_t kIrGpioBit = 0x20;
constexpr std::uint8_t kStatusBufferEmptyBit = 0x40;
constexpr std::uint8_t kDataPendingBit = 0x01;

constexpr milliseconds kLampWarmUp{300};
constexpr milliseconds kLampCoolDown{300};
constexpr milliseconds kLampSettle{30};
// Reusing a calibration: a fresh one reads for several seconds after the lamp
// comes on before the scan starts; give the lamp a comparable time (chosen,
// checked on the hardware by comparing levels with a fresh calibration).
constexpr milliseconds kReuseLampSettle{2000};
constexpr milliseconds kDataTimeout{5000};

auto parse_block(std::string_view text) -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> writes;
    for (std::size_t pos = 0; pos < text.size();) {
        const std::size_t end = std::min(text.find(' ', pos), text.size());
        const std::string_view item = text.substr(pos, end - pos);
        const std::size_t eq = item.find('=');
        const auto address = util::parse_unsigned(item.substr(0, eq), 16, genesys::kMaxRegisterAddress);
        const auto value =
            eq == std::string_view::npos ? std::nullopt : util::parse_unsigned(item.substr(eq + 1), 16, 0xFF);
        if (!address || !value) {
            throw std::logic_error("malformed register block entry: " + std::string(item));
        }
        writes.push_back({static_cast<std::uint16_t>(*address), static_cast<std::uint8_t>(*value)});
        pos = end + 1;
    }
    return writes;
}

void write_afe(genesys::Protocol& protocol, std::uint8_t reg, std::uint16_t value)
{
    protocol.write_registers({RegisterWrite{kRegAfeAddress, reg},
                              RegisterWrite{kRegAfeDataHigh, static_cast<std::uint8_t>((value >> 8U) & 0x01U)},
                              RegisterWrite{kRegAfeDataLow, static_cast<std::uint8_t>(value & 0xFFU)}});
}

void write_afe_gains(genesys::Protocol& protocol, const std::array<std::uint8_t, calib::kChannels>& gains)
{
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        write_afe(protocol, static_cast<std::uint8_t>(kAfeFirstGain + c), gains[c]);
    }
}

void write_afe_offsets(genesys::Protocol& protocol, const std::array<int, calib::kChannels>& offsets)
{
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        write_afe(protocol, static_cast<std::uint8_t>(kAfeFirstOffset + c), calib::encode_offset(offsets[c]));
    }
}

auto all_channels(int value) -> std::array<int, calib::kChannels>
{
    return {value, value, value};
}

/**
 * @brief Registers read into the message of a timeout, before anything is
 * switched off: status, data counters, the read's control and motor registers
 * (open question C in NOTES.md, a read that never delivers data).
 */
constexpr std::array<std::uint16_t, 19> kTimeoutDiagnostics{0x100, 0x101, 0x102, 0x103, 0x104, 0x105, 0x001,
                                                            0x002, 0x003, 0x004, 0x005, 0x00F, 0x01D, 0x02B,
                                                            0x031, 0x032, 0x03D, 0x03E, 0x03F};

/**
 * @brief "100=f2 101=c9 …" for the timeout message; a register that cannot be
 * read shows as "??" (the device may be gone).
 */
auto diagnostic_registers(genesys::Protocol& protocol) -> std::string
{
    std::string text;
    for (const std::uint16_t address : kTimeoutDiagnostics) {
        if (!text.empty()) {
            text += ' ';
        }
        text += util::to_hex(address, 3) + '=';
        try {
            text += util::to_hex(protocol.read_register(address), 2);
        }
        catch (const std::exception&) {
            text += "??";
        }
    }
    return text;
}

void wait_until(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t mask, bool set,
                const MotionTiming& timing, const char* what)
{
    for (milliseconds waited{0};; waited += timing.poll_interval) {
        const bool is_set = (protocol.read_register(address) & mask) != 0;
        if (is_set == set) {
            return;
        }
        if (waited >= kDataTimeout) {
            throw ProtocolError(std::string("calibration: timeout waiting for ") + what +
                                " (registers: " + diagnostic_registers(protocol) + ')');
        }
        timing.sleep(timing.poll_interval);
    }
}

/**
 * @brief One acquisition: [segment registers], [the read's block], start, wait for
 * data, read, stop. The caller writes the AFE values before. Like the Windows
 * driver, repeated probe reads only change the AFE (empty block, no segments).
 */
auto acquire(genesys::Protocol& protocol, const std::vector<RegisterWrite>& segments,
             const std::vector<RegisterWrite>& block, std::size_t bytes, bool shading, const MotionTiming& timing)
    -> std::vector<std::uint16_t>
{
    if (!segments.empty()) {
        protocol.write_registers(segments);
    }
    if (!block.empty()) {
        protocol.write_registers(block);
    }
    protocol.write_register(kRegClear, kClearAll);
    const std::uint8_t idle = shading ? kScanIdleShading : kScanIdle;
    protocol.write_register(kRegScanControl, static_cast<std::uint8_t>(idle | kScanStartBit));
    protocol.write_register(kRegStart, 0x01);
    wait_until(protocol, kRegStatus, kStatusBufferEmptyBit, false, timing, "image data");
    const usb::Bytes data = protocol.bulk_read(bytes);
    protocol.write_register(kRegScanControl, idle);
    wait_until(protocol, 0x100, kDataPendingBit, false, timing, "end of the read");
    if (data.size() != bytes) {
        throw ProtocolError("calibration: short read");
    }
    return calib::decode_samples(data);
}

auto level_stats(const std::vector<std::uint16_t>& per_entry, bool lit_only) -> LevelStats
{
    LevelStats stats;
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        double sum = 0;
        double square_sum = 0;
        std::size_t count = 0;
        for (std::size_t i = c; i < per_entry.size(); i += calib::kChannels) {
            const double v = per_entry[i];
            if (lit_only && v <= calib::kLitThreshold) {
                continue;
            }
            sum += v;
            square_sum += v * v;
            ++count;
        }
        if (count == 0) {
            continue;
        }
        const double mean = sum / static_cast<double>(count);
        const double variance = std::max(0.0, (square_sum / static_cast<double>(count)) - (mean * mean));
        stats.mean[c] = mean;
        stats.deviation[c] = mean > 0 ? std::sqrt(variance) / mean : 0.0;
    }
    return stats;
}

auto first_value(const config::Settings& mode, std::string_view name, std::size_t count) -> std::int64_t
{
    const auto values = config::get_int_list(mode, name);
    if (!values || values->size() < count) {
        throw ConfigError("calibration: model file value " + std::string(name) + " is missing or too short");
    }
    return values->front();
}

/**
 * @brief GPIO registers the mode setup changes; restored afterwards, because in the
 * scan configuration 0x101 bit 3 no longer reports the slot entrance.
 */
constexpr std::array<std::uint16_t, 4> kGpioRegisters{0x3A, 0x36, 0x33, 0x32};
using GpioSnapshot = detail::GpioSnapshot;
static_assert(kGpioRegisters.size() == std::tuple_size_v<GpioSnapshot>);

auto save_gpio(genesys::Protocol& protocol) -> GpioSnapshot
{
    GpioSnapshot saved{};
    for (std::size_t i = 0; i < kGpioRegisters.size(); ++i) {
        saved[i] = protocol.read_register(kGpioRegisters[i]);
    }
    return saved;
}

void write_idle_clocks(genesys::Protocol& protocol)
{
    protocol.write_0x8c(k8cIndexClock1, k8cClockIdle);
    protocol.write_0x8c(k8cIndexClock2, k8cClockIdle);
}

void restore_gpio(genesys::Protocol& protocol, const GpioSnapshot& gpio)
{
    for (std::size_t i = 0; i < kGpioRegisters.size(); ++i) {
        protocol.write_register(kGpioRegisters[i], gpio[i]);
    }
}

/**
 * @brief Lamp off, shutter closed; with SessionEnd::Complete also clocks idle and
 * GPIOs restored. While the holder still travels home (AGOHOME after a scan)
 * both stay as they are: the Windows driver never switches the clocks then, and
 * restoring the "no holder" GPIO state that init() leaves stopped the return
 * (NOTES.md, holder return).
 */
void finish(genesys::Protocol& protocol, const GpioSnapshot& gpio, detail::SessionEnd end = detail::SessionEnd::Complete)
{
    protocol.write_register(kRegLamp, kLampOff);
    protocol.write_register(kRegScanControl, kScanIdleShading);
    protocol.write_register(kRegShutter,
                            static_cast<std::uint8_t>(protocol.read_register(kRegShutter) & ~unsigned{kShutterBit}));
    protocol.write_register(kRegLamp, kLampPulse);
    protocol.write_register(kRegLamp, kLampIdle);
    if (end == detail::SessionEnd::Complete) {
        write_idle_clocks(protocol);
        restore_gpio(protocol, gpio);
    }
}

/**
 * @brief `block` with the values of the given registers replaced. Every register
 * must occur in the block (catches template mistakes).
 */
auto with_values(std::string_view block, const std::vector<RegisterWrite>& values) -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> writes = parse_block(block);
    for (const auto& value : values) {
        const auto it = std::find_if(writes.begin(), writes.end(),
                                     [&value](const RegisterWrite& w) { return w.address == value.address; });
        if (it == writes.end()) {
            throw std::logic_error("calibration block has no register " + util::to_hex(value.address, 3));
        }
        it->value = value.value;
    }
    return writes;
}

void append_big_endian(std::vector<RegisterWrite>& out, std::uint16_t first, std::uint32_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; ++i) {
        const unsigned shift = 8U * (bytes - 1 - i);
        out.push_back({static_cast<std::uint16_t>(first + i), static_cast<std::uint8_t>((value >> shift) & 0xFFU)});
    }
}

/** @brief The register blocks of the reads of one mode. */
struct ModeBlocks {
    std::vector<RegisterWrite> segments;
    std::vector<RegisterWrite> offset;
    std::vector<RegisterWrite> gain;
    std::vector<RegisterWrite> offset_again;
    std::vector<RegisterWrite> dark;
    std::vector<RegisterWrite> white;
    std::size_t gain_width{};    ///< pixels of the gain read (the whole CCD line)
    std::size_t shading_width{}; ///< pixels of the shading reads = of the scan
};

/** @brief Line count, line length and 0x2B of a read. */
auto line_values(std::uint32_t lines, std::uint32_t length, std::uint8_t reg_0x2b) -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> values;
    append_big_endian(values, 0x25, lines, 3);
    append_big_endian(values, 0x28, length, 3);
    values.push_back({0x2B, reg_0x2b});
    return values;
}

auto mode_blocks(const genesys::ScanRequest& mode) -> ModeBlocks
{
    const auto* entry = std::find_if(kShadingReadValues.begin(), kShadingReadValues.end(),
                                     [&mode](const ShadingReadValues& v) { return v.dpi == mode.dpi; });
    if (entry == kShadingReadValues.end()) {
        throw std::invalid_argument("calibration: unsupported resolution " + std::to_string(mode.dpi) + " dpi");
    }
    const bool ir = mode.infrared;
    const BlockTemplates& t = ir ? kToggleBlocks : kNoIrBlocks;
    const std::uint32_t exposures = ir ? 2 : 1;
    const genesys::ScanGeometry geometry = genesys::scan_geometry(mode.dpi, mode.film);

    ModeBlocks blocks;
    blocks.shading_width = geometry.transfer_pixels;
    blocks.segments = parse_block(t.segments);
    blocks.offset =
        with_values(t.offset, line_values(exposures, genesys::line_length(mode.dpi, ir, kOffsetReadWidth), kProbe0x2b));
    // The gain read covers the whole CCD line: at 7200 dpi both staggered rows.
    blocks.gain_width = geometry.staggered ? 2 * kGainReadWidth : kGainReadWidth;
    auto gain = line_values(exposures, genesys::line_length(mode.dpi, ir, blocks.gain_width), entry->gain_0x2b);
    if (geometry.staggered) {
        append_big_endian(gain, 0x85, geometry.end_pixel, 3);
    }
    blocks.gain = with_values(t.gain, gain);
    blocks.offset_again = parse_block(t.offset_again);

    std::vector<RegisterWrite> window;
    append_big_endian(window, 0x2C, geometry.dpiset, 2);
    append_big_endian(window, 0x85, geometry.end_pixel, 3);
    window.push_back({0x1D, entry->reg_0x1d});
    const auto shading_values = [&](std::uint8_t reg_0x2b) {
        std::vector<RegisterWrite> values = window;
        const auto lines = line_values(static_cast<std::uint32_t>(kShadingLines * exposures),
                                       genesys::line_length(mode.dpi, ir, geometry.transfer_pixels), reg_0x2b);
        values.insert(values.end(), lines.begin(), lines.end());
        return values;
    };
    blocks.dark = with_values(t.dark, shading_values(ir ? entry->dark_0x2b_ir : entry->dark_0x2b));
    auto white = shading_values(entry->white_0x2b);
    append_big_endian(white, 0xA4, entry->white_acceleration, 2);
    append_big_endian(white, 0xAA, entry->white_acceleration, 2);
    blocks.white = with_values(t.white, white);
    return blocks;
}

void set_gpio_output_bits(genesys::Protocol& protocol, std::uint8_t bits, bool set)
{
    const std::uint8_t now = protocol.read_register(kRegGpioOutputs);
    protocol.write_register(kRegGpioOutputs, static_cast<std::uint8_t>(set ? (now | bits) : (now & ~unsigned{bits})));
}

/** @brief Shading tables of a mode: the visible one and, in toggle mode, the IR one. */
struct ShadingTables {
    std::vector<calib::ShadingEntry> visible;
    std::vector<calib::ShadingEntry> ir;
};

void upload_shading(genesys::Protocol& protocol, const ShadingTables& tables)
{
    if (tables.ir.empty()) {
        protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(tables.visible));
        return;
    }
    protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(tables.ir));
    protocol.ahb_write(kSecondShadingAddress, calib::shading_table_bytes(tables.visible));
}

auto halved(const ShadingTables& tables) -> ShadingTables
{
    ShadingTables half = tables;
    for (auto* table : {&half.visible, &half.ir}) {
        for (auto& entry : *table) {
            entry.gain = static_cast<std::uint16_t>(entry.gain / 2);
        }
    }
    return half;
}

auto run(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup, const CalibrationConstants& k,
         const ModeBlocks& blocks, const MotionTiming& timing) -> CalibrationResult
{
    CalibrationResult result;
    const bool toggle = k.ir_pixel_gain.has_value();
    const std::size_t width = blocks.shading_width;
    // Toggle reads hold two lines per line: IR exposure first, then visible.
    const std::size_t exposures = toggle ? 2 : 1;
    const std::size_t visible = exposures - 1;
    const std::size_t ir = 0;

    // Setup: lamp on, scan clocks, mode registers, initial AFE.
    protocol.write_0x8c(k8cIndexClock1, k8cClockIdle);
    protocol.write_0x8c(k8cIndexClock2, k8cClockIdle);
    protocol.write_register(kRegLamp, kLampOff);
    protocol.write_register(kRegLamp, kLampOn);
    timing.sleep(kLampWarmUp);
    protocol.write_0x8c(k8cIndexClock1, k8cClockScan);
    protocol.write_0x8c(k8cIndexClock2, k8cClockScan);
    protocol.write_registers(setup);
    write_afe(protocol, 0, k.afe_reg0);
    write_afe(protocol, 1, k.afe_reg1);
    write_afe_gains(protocol, {kInitialGain, kInitialGain, kInitialGain});
    write_afe_offsets(protocol, all_channels(calib::kProbeOffsetLow));
    set_gpio_output_bits(protocol, kLoaderGpioBit, false);

    const std::vector<RegisterWrite> no_writes;
    const auto probe_offsets = [&](bool segments, const std::vector<RegisterWrite>& block,
                                   std::array<int, calib::kChannels>& zero, calib::ChannelValues* slopes) {
        std::array<calib::ChannelValues, 2> black{};
        const std::array<int, 2> probes{calib::kProbeOffsetLow, calib::kProbeOffsetHigh};
        for (std::size_t p = 0; p < probes.size(); ++p) {
            write_afe_offsets(protocol, all_channels(probes[p]));
            const bool first = p == 0;
            const auto samples = acquire(protocol, first && segments ? blocks.segments : no_writes,
                                         first ? block : no_writes, kOffsetReadWidth * 6 * exposures, false, timing);
            for (std::size_t c = 0; c < calib::kChannels; ++c) {
                black[p][c] = calib::optical_black(calib::channel_of_line(samples, kOffsetReadWidth, visible, c),
                                                   k.optical_black_first, k.optical_black_last);
            }
        }
        for (std::size_t c = 0; c < calib::kChannels; ++c) {
            zero[c] = calib::black_offset(black[0][c], black[1][c]);
            if (slopes != nullptr) {
                (*slopes)[c] = calib::offset_slope(black[0][c], black[1][c]);
            }
        }
    };

    // 1. offsets at gain 0
    write_afe_gains(protocol, {0, 0, 0});
    probe_offsets(true, blocks.offset, result.first_zero_offsets, nullptr);

    // 2. gains
    write_afe_offsets(protocol, result.first_zero_offsets);
    const auto gain_samples =
        acquire(protocol, blocks.segments, blocks.gain, blocks.gain_width * 6 * exposures, false, timing);
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        result.gain_levels[c] = calib::lit_percentile95(
            calib::channel_of_line(gain_samples, blocks.gain_width, visible, c), calib::kLitThreshold);
        if (result.gain_levels[c] <= 0) {
            throw std::runtime_error("calibration: no light reaches the sensor (gain read is dark)");
        }
        result.gain_codes[c] = calib::gain_code(result.gain_levels[c], k.line_gain);
    }

    // 3. offsets with the final gains
    write_afe_gains(protocol, result.gain_codes);
    probe_offsets(false, blocks.offset_again, result.zero_offsets, &result.offset_slopes);
    write_afe_offsets(protocol, result.zero_offsets);

    // 4. dark shading, lamp (and in toggle mode the IR LED) off
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        result.dark_offsets[c] = calib::pedestal_offset(result.zero_offsets[c], result.offset_slopes[c], k.line_dark);
        result.scan_offsets[c] =
            calib::pedestal_offset(result.zero_offsets[c], result.offset_slopes[c], calib::kScanBlackLevel);
    }
    protocol.write_register(kRegLamp, kLampOff);
    if (toggle) {
        protocol.write_register(kRegToggle, kToggleOff);
        set_gpio_output_bits(protocol, kIrGpioBit, false);
    }
    timing.sleep(kLampCoolDown);
    write_afe_offsets(protocol, result.dark_offsets);
    const std::size_t shading_bytes = width * kShadingLines * 6 * exposures;
    const auto means = [&](const std::vector<std::uint16_t>& samples, std::size_t exposure) {
        return calib::trimmed_means(calib::exposure_lines(samples, width, exposures, exposure), width);
    };
    const auto dark_samples = acquire(protocol, blocks.segments, blocks.dark, shading_bytes, false, timing);
    const auto dark_table = [](const std::vector<std::uint16_t>& darks) {
        std::vector<calib::ShadingEntry> table(darks.size());
        for (std::size_t i = 0; i < darks.size(); ++i) {
            table[i] = {darks[i], calib::kUnityShadingGain};
        }
        return table;
    };
    ShadingTables tables;
    const auto darks = means(dark_samples, visible);
    result.dark = level_stats(darks, false);
    tables.visible = dark_table(darks);
    if (toggle) {
        const auto ir_darks = means(dark_samples, ir);
        result.ir_dark = level_stats(ir_darks, false);
        tables.ir = dark_table(ir_darks);
    }
    upload_shading(protocol, tables);

    // 5. white shading with the dark tables active
    protocol.write_register(kRegLamp, kLampOn);
    if (toggle) {
        protocol.write_register(kRegToggle, kToggleOn);
        set_gpio_output_bits(protocol, kIrGpioBit, true);
    }
    write_afe_offsets(protocol, result.scan_offsets);
    timing.sleep(kLampSettle);
    const auto set_gains = [](std::vector<calib::ShadingEntry>& table, const std::vector<std::uint16_t>& whites,
                              const std::array<std::uint32_t, calib::kChannels>& pixel_gain) {
        for (std::size_t i = 0; i < whites.size(); ++i) {
            table[i].gain = calib::shading_gain(pixel_gain[i % calib::kChannels], whites[i]);
        }
    };
    const auto white_samples = acquire(protocol, blocks.segments, blocks.white, shading_bytes, true, timing);
    const auto whites = means(white_samples, visible);
    result.white = level_stats(whites, true);
    set_gains(tables.visible, whites, k.pixel_gain);
    if (toggle) {
        const auto ir_whites = means(white_samples, ir);
        result.ir_white = level_stats(ir_whites, true);
        set_gains(tables.ir, ir_whites, *k.ir_pixel_gain);
    }
    upload_shading(protocol, tables);
    protocol.write_register(kRegShadingDone, kShadingDoneValue);

    // 6. verification with half the gains: the final table puts white at
    //    PIXELGAIN (> 65535, clipped), half of it is measurable.
    upload_shading(protocol, halved(tables));
    const auto check = acquire(protocol, blocks.segments, blocks.white, shading_bytes, true, timing);
    result.verification = level_stats(means(check, visible), true);
    if (toggle) {
        result.ir_verification = level_stats(means(check, ir), true);
    }
    upload_shading(protocol, tables);
    result.shading = std::move(tables.visible);
    result.ir_shading = std::move(tables.ir);
    return result;
}

/**
 * @brief The scanner state a calibration ends in (run() above) from a stored result:
 * lamp and clocks on, mode registers, AFE gains and scan offsets, the
 * registers of the last read, both shading tables.
 */
void apply(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup, const CalibrationConstants& k,
           const ModeBlocks& blocks, const CalibrationResult& c, const MotionTiming& timing)
{
    protocol.write_0x8c(k8cIndexClock1, k8cClockIdle);
    protocol.write_0x8c(k8cIndexClock2, k8cClockIdle);
    protocol.write_register(kRegLamp, kLampOff);
    protocol.write_register(kRegLamp, kLampOn);
    timing.sleep(kLampWarmUp);
    protocol.write_0x8c(k8cIndexClock1, k8cClockScan);
    protocol.write_0x8c(k8cIndexClock2, k8cClockScan);
    protocol.write_registers(setup);
    write_afe(protocol, 0, k.afe_reg0);
    write_afe(protocol, 1, k.afe_reg1);
    write_afe_gains(protocol, c.gain_codes);
    write_afe_offsets(protocol, c.scan_offsets);
    set_gpio_output_bits(protocol, kLoaderGpioBit, false);
    if (c.infrared()) {
        protocol.write_register(kRegToggle, kToggleOn);
        set_gpio_output_bits(protocol, kIrGpioBit, true);
    }
    protocol.write_registers(blocks.segments);
    protocol.write_registers(blocks.white);
    upload_shading(protocol, ShadingTables{c.shading, c.ir_shading});
    protocol.write_register(kRegShadingDone, kShadingDoneValue);
    timing.sleep(kReuseLampSettle);
}

auto checked_blocks(const CalibrationConstants& constants, const genesys::ScanRequest& mode) -> ModeBlocks
{
    if (constants.ir_pixel_gain.has_value() != mode.infrared) {
        throw std::invalid_argument(mode.infrared ? "calibration: IR needs the constants of a toggle mode"
                                                  : "calibration: toggle mode constants for a mode without IR");
    }
    return mode_blocks(mode);
}

} // namespace

namespace detail {

auto save_gpio_state(genesys::Protocol& protocol) -> GpioSnapshot
{
    return save_gpio(protocol);
}

void finish_session(genesys::Protocol& protocol, const GpioSnapshot& gpio, SessionEnd end)
{
    finish(protocol, gpio, end);
}

void finish_return(genesys::Protocol& protocol, const GpioSnapshot& gpio)
{
    write_idle_clocks(protocol);
    restore_gpio(protocol, gpio);
}

auto run_calibration(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
                     const CalibrationConstants& constants, const genesys::ScanRequest& mode,
                     const MotionTiming& timing) -> CalibrationResult
{
    CalibrationResult result = run(protocol, setup, constants, checked_blocks(constants, mode), timing);
    result.mode = mode;
    return result;
}

void check_calibration(const CalibrationConstants& constants, const CalibrationResult& calibration,
                       const genesys::ScanRequest& mode)
{
    const genesys::ScanRequest& c = calibration.mode;
    if (c.dpi != mode.dpi || c.film != mode.film || c.infrared != mode.infrared) {
        throw std::invalid_argument("calibration: made for another mode (" + std::to_string(c.dpi) + " dpi" +
                                    (c.film == genesys::FilmMode::Negative ? " negative" : " positive") +
                                    (c.infrared ? " with IR" : "") + ")");
    }
    const ModeBlocks blocks = checked_blocks(constants, mode);
    const std::size_t entries = blocks.shading_width * calib::kChannels;
    if (calibration.shading.size() != entries ||
        calibration.ir_shading.size() != (mode.infrared ? entries : std::size_t{0})) {
        throw std::invalid_argument("calibration: shading tables do not fit the mode");
    }
}

void apply_calibration(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
                       const CalibrationConstants& constants, const CalibrationResult& calibration,
                       const MotionTiming& timing)
{
    check_calibration(constants, calibration, calibration.mode);
    apply(protocol, setup, constants, checked_blocks(constants, calibration.mode), calibration, timing);
}

void wait_for(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t mask, bool set,
              const MotionTiming& timing, const char* what)
{
    wait_until(protocol, address, mask, set, timing, what);
}

} // namespace detail

auto calibration_constants(const config::Settings& mode) -> CalibrationConstants
{
    CalibrationConstants k;
    const auto black = config::get_int_list(mode, "opticalblack");
    if (!black || black->size() != 2 || (*black)[0] < 0 || (*black)[1] < (*black)[0]) {
        throw ConfigError("calibration: OPTICALBLACK is missing or malformed");
    }
    k.optical_black_first = static_cast<std::size_t>((*black)[0]);
    k.optical_black_last = static_cast<std::size_t>((*black)[1]);
    k.line_dark = static_cast<double>(first_value(mode, "linedark", calib::kChannels));
    k.line_gain = static_cast<double>(first_value(mode, "linegain", calib::kChannels));
    // Three values, or six in toggle (IR) modes: IR exposure first.
    const auto pixel_gain = config::get_int_list(mode, "pixelgain");
    if (!pixel_gain || (pixel_gain->size() != calib::kChannels && pixel_gain->size() != 2 * calib::kChannels) ||
        std::any_of(pixel_gain->begin(), pixel_gain->end(),
                    [](std::int64_t v) { return v <= 0 || v > std::numeric_limits<std::uint32_t>::max(); })) {
        throw ConfigError("calibration: PIXELGAIN is missing or malformed");
    }
    const std::size_t visible_first = pixel_gain->size() - calib::kChannels;
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        k.pixel_gain[c] = static_cast<std::uint32_t>((*pixel_gain)[visible_first + c]);
    }
    if (visible_first != 0) {
        k.ir_pixel_gain.emplace();
        for (std::size_t c = 0; c < calib::kChannels; ++c) {
            (*k.ir_pixel_gain)[c] = static_cast<std::uint32_t>((*pixel_gain)[c]);
        }
    }
    const auto afe = config::afe_writes(mode);
    for (const auto& write : afe) {
        if (write.address == 0) {
            k.afe_reg0 = write.value;
        }
        if (write.address == 1) {
            k.afe_reg1 = write.value;
        }
    }
    return k;
}

auto calibration_setup_registers(const config::Settings& mode) -> std::vector<RegisterWrite>
{
    genesys::RegisterSet registers = config::asic_registers(mode);
    registers.set(0x0B, 0x8C);
    registers.set(0x7E, 0x36);
    registers.set(0x7F, 0xB0);
    for (std::uint16_t reg = 0x8A; reg <= 0x8F; ++reg) {
        registers.set(reg, 0x00);
    }
    std::vector<RegisterWrite> writes;
    for (const auto& write : registers.to_writes()) {
        if (write.address < 0x100) {
            writes.push_back(write);
        }
    }
    return writes;
}

auto calibrate(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
               const CalibrationConstants& constants, const genesys::ScanRequest& mode, const MotionTiming& timing)
    -> CalibrationResult
{
    const ModeBlocks blocks = checked_blocks(constants, mode); // before touching the device
    const std::uint8_t status = protocol.read_register(kRegStatus);
    if ((status & kStatusPowerBit) == 0) {
        throw ProtocolError("scanner is not initialised (run the power-on sequence first)");
    }
    if ((status & kStatusMotorEnabled) != 0) {
        throw ProtocolError("motor is running");
    }
    const GpioSnapshot gpio = save_gpio(protocol);
    try {
        CalibrationResult result = run(protocol, setup, constants, blocks, timing);
        result.mode = mode;
        finish(protocol, gpio);
        return result;
    }
    catch (...) {
        try {
            finish(protocol, gpio);
        }
        catch (...) { // NOLINT(bugprone-empty-catch): report the original error
        }
        throw;
    }
}

} // namespace scan135::device
