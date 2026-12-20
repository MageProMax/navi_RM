#pragma once
#include "usb_can_transport/can_card.hpp"
#include "usb_can_transport/shared_socketcan.hpp"

namespace usb_can_transport {
class SocketCan final : public CanCard {
public:
    explicit SocketCan(const std::string& interface) : client_(interface) {}
    int transmit(uint16_t id, const uint8_t* data, int length) override {
        return client_.transmit(id, data, length);
    }
    int listen(uint16_t id, Callback callback) override {
        return client_.listen(id, std::move(callback));
    }
    // Physical termination belongs to the bridge, never to an individual client.
    int set_termination(bool) override { return LIBUSB_ERROR_NOT_SUPPORTED; }
    bool ready() const override { return client_.ready(); }
    void close() override { client_.close(); }
private:
    bngu_can::Client client_;
};
}  // namespace usb_can_transport
