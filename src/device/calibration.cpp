#include "scan135/device/calibration.hpp"

#include "calibration_internal.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"
#include "scan135/util/text.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>
#include <tuple>

namespace scan135::device {

namespace {

using genesys::RegisterWrite;
using std::chrono::milliseconds;

// --- register blocks recorded for 600 dpi colour without IR ----------------------
// (recording01/full_size_no_ir, Windows driver, in the order it wrote them)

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

constexpr std::size_t kOffsetReadWidth = 512;
constexpr std::size_t kGainReadWidth = 5184;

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

constexpr std::uint32_t kShadingAddress = 0x10014000;
constexpr std::uint8_t kStatusBufferEmptyBit = 0x40;
constexpr std::uint8_t kDataPendingBit = 0x01;

constexpr milliseconds kLampWarmUp{300};
constexpr milliseconds kLampCoolDown{300};
constexpr milliseconds kLampSettle{30};
constexpr milliseconds kDataTimeout{5000};

std::vector<RegisterWrite> parse_block(std::string_view text)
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

std::array<int, calib::kChannels> all_channels(int value)
{
    return {value, value, value};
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
            throw ProtocolError(std::string("calibration: timeout waiting for ") + what);
        }
        timing.sleep(timing.poll_interval);
    }
}

/// One acquisition: [segment registers], [the read's block], start, wait for
/// data, read, stop. The caller writes the AFE values before. Like the Windows
/// driver, repeated probe reads only change the AFE (empty block, no segments).
std::vector<std::uint16_t> acquire(genesys::Protocol& protocol, bool segments, std::string_view block,
                                   std::size_t bytes, bool shading, const MotionTiming& timing)
{
    if (segments) {
        protocol.write_registers(parse_block(kSegmentBlock));
    }
    if (!block.empty()) {
        protocol.write_registers(parse_block(block));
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

LevelStats level_stats(const std::vector<std::uint16_t>& per_entry, bool lit_only)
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

std::int64_t first_value(const config::Settings& mode, std::string_view name, std::size_t count)
{
    const auto values = config::get_int_list(mode, name);
    if (!values || values->size() < count) {
        throw ConfigError("calibration: model file value " + std::string(name) + " is missing or too short");
    }
    return values->front();
}

/// GPIO registers the mode setup changes; restored afterwards, because in the
/// scan configuration 0x101 bit 3 no longer reports the slot entrance.
constexpr std::array<std::uint16_t, 4> kGpioRegisters{0x3A, 0x36, 0x33, 0x32};
using GpioSnapshot = detail::GpioSnapshot;
static_assert(kGpioRegisters.size() == std::tuple_size_v<GpioSnapshot>);

GpioSnapshot save_gpio(genesys::Protocol& protocol)
{
    GpioSnapshot saved{};
    for (std::size_t i = 0; i < kGpioRegisters.size(); ++i) {
        saved[i] = protocol.read_register(kGpioRegisters[i]);
    }
    return saved;
}

void finish(genesys::Protocol& protocol, const GpioSnapshot& gpio)
{
    protocol.write_register(kRegLamp, kLampOff);
    protocol.write_register(kRegScanControl, kScanIdleShading);
    protocol.write_register(kRegShutter,
                            static_cast<std::uint8_t>(protocol.read_register(kRegShutter) & ~unsigned{kShutterBit}));
    protocol.write_register(kRegLamp, kLampPulse);
    protocol.write_register(kRegLamp, kLampIdle);
    protocol.write_0x8c(k8cIndexClock1, k8cClockIdle);
    protocol.write_0x8c(k8cIndexClock2, k8cClockIdle);
    for (std::size_t i = 0; i < kGpioRegisters.size(); ++i) {
        protocol.write_register(kGpioRegisters[i], gpio[i]);
    }
}

CalibrationResult run(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
                      const CalibrationConstants& k, const MotionTiming& timing)
{
    CalibrationResult result;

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
    protocol.write_register(kRegGpioOutputs, static_cast<std::uint8_t>(protocol.read_register(kRegGpioOutputs) &
                                                                       ~unsigned{kLoaderGpioBit}));

    const auto probe_offsets = [&](bool segments, std::string_view block, std::array<int, calib::kChannels>& zero,
                                   calib::ChannelValues* slopes) {
        std::array<calib::ChannelValues, 2> black{};
        const std::array<int, 2> probes{calib::kProbeOffsetLow, calib::kProbeOffsetHigh};
        for (std::size_t p = 0; p < probes.size(); ++p) {
            write_afe_offsets(protocol, all_channels(probes[p]));
            const bool first = p == 0;
            const auto samples = acquire(protocol, first && segments, first ? block : std::string_view{},
                                         kOffsetReadWidth * 6, false, timing);
            for (std::size_t c = 0; c < calib::kChannels; ++c) {
                black[p][c] = calib::optical_black(calib::channel_of_line(samples, kOffsetReadWidth, 0, c),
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
    probe_offsets(true, kOffsetReadBlock, result.first_zero_offsets, nullptr);

    // 2. gains
    write_afe_offsets(protocol, result.first_zero_offsets);
    const auto gain_samples = acquire(protocol, true, kGainReadBlock, kGainReadWidth * 6, false, timing);
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        result.gain_levels[c] =
            calib::lit_percentile95(calib::channel_of_line(gain_samples, kGainReadWidth, 0, c), calib::kLitThreshold);
        if (result.gain_levels[c] <= 0) {
            throw std::runtime_error("calibration: no light reaches the sensor (gain read is dark)");
        }
        result.gain_codes[c] = calib::gain_code(result.gain_levels[c], k.line_gain);
    }

    // 3. offsets with the final gains
    write_afe_gains(protocol, result.gain_codes);
    probe_offsets(false, kOffsetReadAgainBlock, result.zero_offsets, &result.offset_slopes);
    write_afe_offsets(protocol, result.zero_offsets);

    // 4. dark shading, lamp off
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        result.dark_offsets[c] = calib::pedestal_offset(result.zero_offsets[c], result.offset_slopes[c], k.line_dark);
        result.scan_offsets[c] =
            calib::pedestal_offset(result.zero_offsets[c], result.offset_slopes[c], calib::kScanBlackLevel);
    }
    protocol.write_register(kRegLamp, kLampOff);
    timing.sleep(kLampCoolDown);
    write_afe_offsets(protocol, result.dark_offsets);
    const std::size_t shading_bytes = kShadingWidth * kShadingLines * 6;
    const auto darks =
        calib::trimmed_means(acquire(protocol, true, kDarkReadBlock, shading_bytes, false, timing), kShadingWidth);
    result.dark = level_stats(darks, false);
    result.shading.resize(darks.size());
    for (std::size_t i = 0; i < darks.size(); ++i) {
        result.shading[i] = {darks[i], calib::kUnityShadingGain};
    }
    protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(result.shading));

    // 5. white shading with the dark table active
    protocol.write_register(kRegLamp, kLampOn);
    write_afe_offsets(protocol, result.scan_offsets);
    timing.sleep(kLampSettle);
    const auto whites =
        calib::trimmed_means(acquire(protocol, true, kWhiteReadBlock, shading_bytes, true, timing), kShadingWidth);
    result.white = level_stats(whites, true);
    for (std::size_t i = 0; i < whites.size(); ++i) {
        result.shading[i].gain = calib::shading_gain(k.pixel_gain[i % calib::kChannels], whites[i]);
    }
    protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(result.shading));
    protocol.write_register(kRegShadingDone, kShadingDoneValue);

    // 6. verification with half the gains: the final table puts white at
    //    PIXELGAIN (> 65535, clipped), half of it is measurable.
    std::vector<calib::ShadingEntry> half = result.shading;
    for (auto& entry : half) {
        entry.gain = static_cast<std::uint16_t>(entry.gain / 2);
    }
    protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(half));
    const auto check =
        calib::trimmed_means(acquire(protocol, true, kWhiteReadBlock, shading_bytes, true, timing), kShadingWidth);
    result.verification = level_stats(check, true);
    protocol.ahb_write(kShadingAddress, calib::shading_table_bytes(result.shading));
    return result;
}

} // namespace

namespace detail {

GpioSnapshot save_gpio_state(genesys::Protocol& protocol)
{
    return save_gpio(protocol);
}

void finish_session(genesys::Protocol& protocol, const GpioSnapshot& gpio)
{
    finish(protocol, gpio);
}

CalibrationResult run_calibration(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
                                  const CalibrationConstants& constants, const MotionTiming& timing)
{
    return run(protocol, setup, constants, timing);
}

void wait_for(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t mask, bool set,
              const MotionTiming& timing, const char* what)
{
    wait_until(protocol, address, mask, set, timing, what);
}

} // namespace detail

CalibrationConstants calibration_constants(const config::Settings& mode)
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
    const auto pixel_gain = config::get_int_list(mode, "pixelgain");
    if (!pixel_gain || pixel_gain->size() != calib::kChannels) {
        throw ConfigError("calibration: PIXELGAIN is missing or malformed");
    }
    for (std::size_t c = 0; c < calib::kChannels; ++c) {
        k.pixel_gain[c] = static_cast<std::uint32_t>((*pixel_gain)[c]);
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

std::vector<RegisterWrite> calibration_setup_registers(const config::Settings& mode)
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

CalibrationResult calibrate(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup,
                            const CalibrationConstants& constants, const MotionTiming& timing)
{
    const std::uint8_t status = protocol.read_register(kRegStatus);
    if ((status & kStatusPowerBit) == 0) {
        throw ProtocolError("scanner is not initialised (run the power-on sequence first)");
    }
    if ((status & kStatusMotorEnabled) != 0) {
        throw ProtocolError("motor is running");
    }
    const GpioSnapshot gpio = save_gpio(protocol);
    try {
        CalibrationResult result = run(protocol, setup, constants, timing);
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
