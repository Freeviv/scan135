#include "scan135/usb/libusb_transport.hpp"

#include "scan135/error.hpp"
#include "scan135/util/text.hpp"

#include <libusb.h>

#include <climits>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace scan135::usb {

namespace {

constexpr std::size_t kInterfaceNumber = 0;

// --- RAII wrappers for libusb resources (CppCoreGuidelines R.1) -------------

struct ContextDeleter {
    void operator()(libusb_context* context) const noexcept { libusb_exit(context); }
};
struct HandleDeleter {
    void operator()(libusb_device_handle* handle) const noexcept { libusb_close(handle); }
};
struct ConfigDescriptorDeleter {
    void operator()(libusb_config_descriptor* descriptor) const noexcept
    {
        libusb_free_config_descriptor(descriptor);
    }
};
struct DeviceListDeleter {
    void operator()(libusb_device** list) const noexcept { libusb_free_device_list(list, 1); }
};

using ContextPtr = std::unique_ptr<libusb_context, ContextDeleter>;
using HandlePtr = std::unique_ptr<libusb_device_handle, HandleDeleter>;
using ConfigDescriptorPtr = std::unique_ptr<libusb_config_descriptor, ConfigDescriptorDeleter>;
using DeviceListPtr = std::unique_ptr<libusb_device*, DeviceListDeleter>;

[[noreturn]] void throw_usb_error(const std::string& operation, int code)
{
    std::string message = operation + " failed: " + libusb_error_name(code);
    if (code == LIBUSB_ERROR_ACCESS) {
        message += " (missing permissions? install packaging/udev/60-scan135.rules)";
    }
    throw UsbError(message, code);
}

void check(int result, const char* operation)
{
    if (result < 0) {
        throw_usb_error(operation, result);
    }
}

/** @brief Claimed USB interface; released on destruction. */
class InterfaceClaim {
public:
    InterfaceClaim(libusb_device_handle* handle, int interface_number)
        : handle_(handle), interface_number_(interface_number)
    {
        check(libusb_claim_interface(handle_, interface_number_), "libusb_claim_interface");
    }
    ~InterfaceClaim() { static_cast<void>(libusb_release_interface(handle_, interface_number_)); }

    InterfaceClaim(const InterfaceClaim&) = delete;
    auto operator=(const InterfaceClaim&) -> InterfaceClaim& = delete;
    InterfaceClaim(InterfaceClaim&&) = delete;
    auto operator=(InterfaceClaim&&) -> InterfaceClaim& = delete;

private:
    libusb_device_handle* handle_;
    int interface_number_;
};

[[nodiscard]] auto to_timeout(std::chrono::milliseconds timeout) -> unsigned int
{
    if (timeout.count() < 0 || timeout.count() > std::numeric_limits<unsigned int>::max()) {
        throw std::invalid_argument("USB timeout out of range");
    }
    return static_cast<unsigned int>(timeout.count());
}

[[nodiscard]] auto to_int_length(std::size_t length) -> int
{
    if (length > static_cast<std::size_t>(INT_MAX)) {
        throw std::length_error("USB transfer too large");
    }
    return static_cast<int>(length);
}

[[nodiscard]] auto to_control_length(std::size_t length) -> std::uint16_t
{
    if (length > std::numeric_limits<std::uint16_t>::max()) {
        throw std::length_error("control transfer too large");
    }
    return static_cast<std::uint16_t>(length);
}

[[nodiscard]] auto device_name(std::uint16_t vendor_id, std::uint16_t product_id) -> std::string
{
    return util::to_hex(vendor_id, 4) + ":" + util::to_hex(product_id, 4);
}

/**
 * @brief Bounds-checked access to a C array handed out by libusb (the only place
 * where we index raw C arrays).
 */
template <typename T> [[nodiscard]] auto c_array_at(const T* array, std::size_t index, std::int64_t size) -> const T&
{
    if (array == nullptr || size < 0 || index >= static_cast<std::size_t>(size)) {
        throw ProtocolError("USB descriptor index out of range");
    }
    return array[index];  // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic): checked above
}

[[nodiscard]] auto discover_endpoints(libusb_device* device) -> Endpoints
{
    libusb_config_descriptor* raw = nullptr;
    check(libusb_get_active_config_descriptor(device, &raw), "libusb_get_active_config_descriptor");
    const ConfigDescriptorPtr config(raw);

    const libusb_interface& iface = c_array_at(config->interface, kInterfaceNumber, config->bNumInterfaces);
    const libusb_interface_descriptor& alt = c_array_at(iface.altsetting, 0, iface.num_altsetting);

    Endpoints endpoints;
    bool have_bulk_in = false;
    bool have_bulk_out = false;
    for (std::uint8_t i = 0; i < alt.bNumEndpoints; ++i) {
        const libusb_endpoint_descriptor& ep = c_array_at(alt.endpoint, i, alt.bNumEndpoints);
        const auto type = ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK;
        const bool in = (ep.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_IN;

        if (type == LIBUSB_TRANSFER_TYPE_BULK && in && !have_bulk_in) {
            endpoints.bulk_in = ep.bEndpointAddress;
            have_bulk_in = true;
        }
        else if (type == LIBUSB_TRANSFER_TYPE_BULK && !in && !have_bulk_out) {
            endpoints.bulk_out = ep.bEndpointAddress;
            have_bulk_out = true;
        }
        else if (type == LIBUSB_TRANSFER_TYPE_INTERRUPT && in && !endpoints.interrupt_in) {
            endpoints.interrupt_in = ep.bEndpointAddress;
        }
    }
    if (!have_bulk_in || !have_bulk_out) {
        throw ProtocolError("device lacks the expected bulk endpoints");
    }
    return endpoints;
}

[[nodiscard]] auto open_device(libusb_context* context, std::uint16_t vendor_id, std::uint16_t product_id) -> HandlePtr
{
    libusb_device** raw_list = nullptr;
    const ssize_t count = libusb_get_device_list(context, &raw_list);
    check(static_cast<int>(count), "libusb_get_device_list");
    const DeviceListPtr list(raw_list);

    for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i) {
        libusb_device* device = c_array_at(raw_list, i, count);
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(device, &descriptor) != LIBUSB_SUCCESS) {
            continue;
        }
        if (descriptor.idVendor == vendor_id && descriptor.idProduct == product_id) {
            libusb_device_handle* raw_handle = nullptr;
            check(libusb_open(device, &raw_handle), "libusb_open");
            return HandlePtr(raw_handle);
        }
    }
    throw UsbError("USB device " + device_name(vendor_id, product_id) + " not found", LIBUSB_ERROR_NOT_FOUND);
}

}  // namespace

struct LibusbTransport::Impl {
    // Declaration order matters: members are destroyed in reverse order, so
    // the interface is released before the handle is closed, and the handle
    // is closed before the context is torn down.
    ContextPtr context;
    HandlePtr handle;
    std::unique_ptr<InterfaceClaim> claim;
    Endpoints endpoints;
    unsigned int timeout_ms{};
};

auto LibusbTransport::open(std::uint16_t vendor_id, std::uint16_t product_id, std::chrono::milliseconds timeout)
    -> std::unique_ptr<LibusbTransport>
{
    auto impl = std::make_unique<Impl>();
    impl->timeout_ms = to_timeout(timeout);

    libusb_context* raw_context = nullptr;
    check(libusb_init(&raw_context), "libusb_init");
    impl->context.reset(raw_context);

    impl->handle = open_device(impl->context.get(), vendor_id, product_id);

    // Detach a kernel driver if one is bound (Linux only); not supported elsewhere.
    const int detach = libusb_set_auto_detach_kernel_driver(impl->handle.get(), 1);
    if (detach != LIBUSB_SUCCESS && detach != LIBUSB_ERROR_NOT_SUPPORTED) {
        throw_usb_error("libusb_set_auto_detach_kernel_driver", detach);
    }

    impl->endpoints = discover_endpoints(libusb_get_device(impl->handle.get()));
    impl->claim = std::make_unique<InterfaceClaim>(impl->handle.get(), static_cast<int>(kInterfaceNumber));

    return std::make_unique<LibusbTransport>(PrivateTag{}, std::move(impl));
}

LibusbTransport::LibusbTransport(PrivateTag /*tag*/, std::unique_ptr<Impl> impl) noexcept
    : impl_(std::move(impl))
{
}

LibusbTransport::~LibusbTransport() = default;

auto LibusbTransport::endpoints() const noexcept -> const Endpoints&
{
    return impl_->endpoints;
}

void LibusbTransport::control_out(const ControlSetup& setup, const Bytes& data)
{
    if ((setup.request_type & kDirectionIn) != 0U) {
        throw std::invalid_argument("control_out with IN request type");
    }
    // libusb takes a non-const buffer; copy instead of const_cast (ES.50).
    Bytes buffer(data);
    const int result = libusb_control_transfer(impl_->handle.get(), setup.request_type, setup.request, setup.value,
                                               setup.index, buffer.empty() ? nullptr : buffer.data(),
                                               to_control_length(buffer.size()), impl_->timeout_ms);
    check(result, "control OUT transfer");
    if (static_cast<std::size_t>(result) != data.size()) {
        throw ProtocolError("short control OUT transfer");
    }
}

auto LibusbTransport::control_in(const ControlSetup& setup, std::size_t length) -> Bytes
{
    if ((setup.request_type & kDirectionIn) == 0U) {
        throw std::invalid_argument("control_in with OUT request type");
    }
    Bytes buffer(length);
    const int result =
        libusb_control_transfer(impl_->handle.get(), setup.request_type, setup.request, setup.value, setup.index,
                                buffer.empty() ? nullptr : buffer.data(), to_control_length(length), impl_->timeout_ms);
    check(result, "control IN transfer");
    buffer.resize(static_cast<std::size_t>(result));
    return buffer;
}

void LibusbTransport::bulk_out(const Bytes& data)
{
    Bytes buffer(data);
    int transferred = 0;
    const int result = libusb_bulk_transfer(impl_->handle.get(), impl_->endpoints.bulk_out, buffer.data(),
                                            to_int_length(buffer.size()), &transferred, impl_->timeout_ms);
    check(result, "bulk OUT transfer");
    if (static_cast<std::size_t>(transferred) != data.size()) {
        throw ProtocolError("short bulk OUT transfer");
    }
}

auto LibusbTransport::bulk_in(std::size_t length) -> Bytes
{
    Bytes buffer(length);
    int transferred = 0;
    const int result = libusb_bulk_transfer(impl_->handle.get(), impl_->endpoints.bulk_in, buffer.data(),
                                            to_int_length(length), &transferred, impl_->timeout_ms);
    check(result, "bulk IN transfer");
    buffer.resize(static_cast<std::size_t>(transferred));
    return buffer;
}

auto LibusbTransport::interrupt_in(std::size_t length, std::chrono::milliseconds timeout) -> Bytes
{
    if (!impl_->endpoints.interrupt_in) {
        throw ProtocolError("device has no interrupt endpoint");
    }
    Bytes buffer(length);
    int transferred = 0;
    const int result = libusb_interrupt_transfer(impl_->handle.get(), *impl_->endpoints.interrupt_in, buffer.data(),
                                                 to_int_length(length), &transferred, to_timeout(timeout));
    if (result == LIBUSB_ERROR_TIMEOUT) {
        return {};
    }
    check(result, "interrupt IN transfer");
    buffer.resize(static_cast<std::size_t>(transferred));
    return buffer;
}

}  // namespace scan135::usb
