#ifndef SCAN135_ERROR_HPP
#define SCAN135_ERROR_HPP

#include <cstddef>
#include <stdexcept>
#include <string>

/// Error handling policy (CppCoreGuidelines E.2/E.14): errors are reported by
/// throwing exceptions derived from scan135::Error. Programming errors such as
/// out-of-range register addresses throw the matching std:: exception
/// (std::out_of_range, std::invalid_argument, std::length_error).
namespace scan135 {

/// Base class of all exceptions thrown because of device/configuration problems.
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// The device answered in an unexpected way (short transfer, missing ack, ...).
class ProtocolError : public Error {
public:
    using Error::Error;
};

/// A USB operation failed. code() holds the backend specific error code
/// (for the libusb backend: a libusb_error value).
class UsbError : public Error {
public:
    UsbError(const std::string& message, int code) : Error(message), code_(code) {}

    [[nodiscard]] auto code() const noexcept -> int { return code_; }

private:
    int code_;
};

/// Configuration input is malformed or inconsistent.
class ConfigError : public Error {
public:
    explicit ConfigError(const std::string& message, std::size_t line = 0)
        : Error(line == 0 ? message : "line " + std::to_string(line) + ": " + message), line_(line)
    {
    }

    /// 1-based line number of the offending input, 0 if not applicable.
    [[nodiscard]] auto line() const noexcept -> std::size_t { return line_; }

private:
    std::size_t line_;
};

}  // namespace scan135

#endif  // SCAN135_ERROR_HPP
