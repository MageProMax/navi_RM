#include "usb_can_transport/can_card.hpp"
#include "usb_can_transport/fdcan_transport.hpp"
#include "usb_can_transport/transport.hpp"
#include "usb_can_transport/socketcan.hpp"

#include <libusb-1.0/libusb.h>

namespace usb_can_transport {
namespace {

// Enumerates the bus without opening any device: no udev rules or root
// privileges are required to read descriptors, and the cards stay untouched.
bool card_present(uint16_t vendor_id, uint16_t product_id)
{
    libusb_context *context = nullptr;
    if (libusb_init(&context) != LIBUSB_SUCCESS) return false;
    bool found = false;
    libusb_device **list = nullptr;
    const ssize_t count = libusb_get_device_list(context, &list);
    for (ssize_t i = 0; count >= 0 && i < count; ++i) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(list[i], &descriptor) == LIBUSB_SUCCESS &&
            descriptor.idVendor == vendor_id && descriptor.idProduct == product_id) {
            found = true;
            break;
        }
    }
    if (count >= 0) libusb_free_device_list(list, 1);
    libusb_exit(context);
    return found;
}

}  // namespace

std::unique_ptr<CanCard> open_can_card(const std::string & type, const std::string & interface)
{
    if (type == "socketcan") return std::make_unique<SocketCan>(interface);
    if (type == "usb_fdcan") return std::make_unique<UsbFdcan>();
    if (type == "usb_can_v2") {
        return std::make_unique<CanCardAdapter<UsbCan>>(std::make_unique<UsbCan>());
    }
    if (type == "auto") {
        // The 2025 card is preferred when both are plugged in.
        if (card_present(0x0483, 0x5740)) return std::make_unique<UsbFdcan>();
        return std::make_unique<CanCardAdapter<UsbCan>>(std::make_unique<UsbCan>());
    }
    return nullptr;
}

}  // namespace usb_can_transport
