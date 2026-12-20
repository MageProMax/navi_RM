#pragma once

#include "usb_can_transport/transport.hpp"

#include <functional>
#include <memory>
#include <string>

namespace usb_can_transport {

// Card-independent transport interface. Implementations keep the exact
// operation set of UsbCan (transmit/listen/ready/close) so callers can treat
// every backend uniformly.
class CanCard {
public:
    using Callback = Decoder::Callback;

    virtual ~CanCard() = default;
    CanCard(const CanCard &) = delete;
    CanCard & operator=(const CanCard &) = delete;

    virtual int transmit(uint16_t id, const uint8_t *data, int length) = 0;
    virtual int listen(uint16_t id, Callback callback) = 0;
    // Onboard 120 ohm terminating resistor. Backends without software control
    // report success without acting.
    virtual int set_termination(bool enable) = 0;
    virtual bool ready() const = 0;
    virtual void close() = 0;

protected:
    CanCard() = default;
};

// Adapts a concrete card (for example UsbCan) to the CanCard interface
// without modifying its definition.
template <typename Card>
class CanCardAdapter final : public CanCard {
public:
    explicit CanCardAdapter(std::unique_ptr<Card> card) : card_(std::move(card)) {}

    int transmit(uint16_t id, const uint8_t *data, int length) override
    {
        return card_->transmit(id, data, length);
    }
    int listen(uint16_t id, Callback callback) override
    {
        return card_->listen(id, std::move(callback));
    }
    int set_termination(bool enable) override
    {
        (void)enable;
        return USB_CAN_OK;  // the 2023 card exposes no software switch
    }
    bool ready() const override { return card_->ready(); }
    void close() override { card_->close(); }

private:
    std::unique_ptr<Card> card_;
};

// Opens a CAN card by type: "usb_can_v2" (2023 card), "usb_fdcan" (2025
// card), "socketcan" (shared bridge), or "auto" (preferring the 2025 one). Returns
// nullptr only for an unknown type; a card that fails to open is returned
// unready, matching UsbCan semantics. Callers should check ready().
std::unique_ptr<CanCard> open_can_card(const std::string & type,
                                      const std::string & interface = "vcan0");

}  // namespace usb_can_transport
