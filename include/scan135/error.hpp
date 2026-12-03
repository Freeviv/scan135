#ifndef SCAN135_ERROR_HPP
#define SCAN135_ERROR_HPP

#include <cstddef>
#include <stdexcept>
#include <string>

/**
 * @file
 * @brief Exceptions of the library.
 *
 * Error handling policy (CppCoreGuidelines E.2/E.14): errors are reported by
 * throwing exceptions derived from scan135::Error. Programming errors such as
 * out-of-range register addresses throw the matching std:: exception
 * (std::out_of_range, std::invalid_argument, std::length_error).
 */

namespace scan135 {

/** @brief Base class of all exceptions thrown because of device or configuration problems. */
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/** @brief The device answered in an unexpected way (short transfer, missing ack, timeout, wrong state). */
class ProtocolError : public Error {
public:
    using Error::Error;
};

/** @brief A USB operation failed. */
class UsbError : public Error {
public:
    /**
     * @brief Creates the exception.
     * @param message What failed.
     * @param code Backend specific error code (libusb backend: a libusb_error value).
     */
    UsbError(const std::string& message, int code) : Error(message), code_(code) {}

    /** @return The backend specific error code (libusb backend: a libusb_error value). */
    [[nodiscard]] auto code() const noexcept -> int { return code_; }

private:
    int code_;
};

/** @brief Configuration input (the model file) is malformed or inconsistent. */
class ConfigError : public Error {
public:
    /**
     * @brief Creates the exception.
     * @param message What is wrong.
     * @param line 1-based line of the offending input, 0 if not applicable; prefixed to the message.
     */
    explicit ConfigError(const std::string& message, std::size_t line = 0)
        : Error(line == 0 ? message : "line " + std::to_string(line) + ": " + message), line_(line)
    {
    }

    /** @return The 1-based line number of the offending input, 0 if not applicable. */
    [[nodiscard]] auto line() const noexcept -> std::size_t { return line_; }

private:
    std::size_t line_;
};

/** @brief An input file (e.g. a TIFF to post-process) is malformed or of an unsupported kind. */
class FileFormatError : public Error {
public:
    using Error::Error;
};

}  // namespace scan135

#endif  // SCAN135_ERROR_HPP
