#define main can_twist_application_main
#include "../src/can_twist_node.cc"
#undef main

#include <bit>
#include <iostream>
#include <string_view>
#include <thread>

class TestCanNode : public CanTwistNode {
public:
    int result = USB_CAN_OK;
    bool available = true, reconnect_succeeds = false;
    int reconnect_attempts = 0;
protected:
    bool transportAvailable() const override {return available;}
    bool reconnectTransport() override {
        ++reconnect_attempts;
        available = reconnect_succeeds;
        return available;
    }
    int transmitCommand(const std::array<uint8_t, 8> &) override {
        if (result == LIBUSB_ERROR_NO_DEVICE) available = false;
        return result;
    }
};

int main(int argc, char **argv)
{
    const char *domain = std::getenv("ROS_DOMAIN_ID");
    if (!domain || std::stoi(domain) < 100) throw std::runtime_error("Require isolated ROS domain");
    const std::string_view mode = argc > 1 ? argv[1] : "";
    const bool moving_spin = mode == "--moving-spin";
    const bool continuous_spin = mode == "--continuous-spin";
    const bool automatic_spin = moving_spin || continuous_spin;
    // Exercise the actual node's published CAN payload without opening USB.
    const char *args[] = {"can_twist_direction_test", "--ros-args",
        "-p", "dry_run:=true", "-p", "allow_rotation:=true",
        "-p", "linear_limit:=2.0",
        "-p", automatic_spin ? "spin_enabled:=true" : "spin_enabled:=false",
        "-p", continuous_spin ? "spin_continuous:=true" : "spin_continuous:=false",
        "-p", continuous_spin ? "spin_speed:=10.0" : "spin_speed:=1.0",
        "-p", moving_spin ? "spin_while_moving:=true" : "spin_while_moving:=false",
        "-p", automatic_spin ? "require_spin_permission:=true" : "require_spin_permission:=false",
        "-p", "spin_duration:=0.1", "-p", "usb_reconnect_interval:=0.1"};
    rclcpp::init(sizeof(args) / sizeof(args[0]), args);
    auto controller = std::make_shared<TestCanNode>();
    auto driver = std::make_shared<rclcpp::Node>("can_twist_direction_driver");
    auto commands = driver->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
    auto stops = driver->create_publisher<std_msgs::msg::Bool>("emergency_stop", 1);
    std::vector<uint8_t> frame;
    bool transport_ready = false;
    auto health = driver->create_subscription<std_msgs::msg::Bool>(
        "can_twist/transport_ready", 1,
        [&](std_msgs::msg::Bool::ConstSharedPtr msg) {transport_ready = msg->data;});
    auto frames = driver->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "can_twist/command_frame", 1,
        [&frame](std_msgs::msg::UInt8MultiArray::ConstSharedPtr msg) { frame = msg->data; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(controller);
    executor.add_node(driver);
    const auto spin = [&](double seconds) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (std::chrono::steady_clock::now() < end) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    };
    const auto expect = [&](std::array<int16_t, 4> wanted, const char *label) {
        if (frame.size() != 8) throw std::runtime_error("Missing 8-byte CAN payload");
        for (std::size_t i = 0; i < wanted.size(); ++i) {
            const uint16_t raw = static_cast<uint16_t>(frame[2*i]) |
                                 (static_cast<uint16_t>(frame[2*i+1]) << 8);
            if (std::bit_cast<int16_t>(raw) != wanted[i]) throw std::runtime_error(label);
        }
    };
    const auto send = [&](double forward, double left, double yaw) {
        geometry_msgs::msg::Twist msg;
        msg.linear.x = forward;
        msg.linear.y = left;
        msg.angular.z = yaw;
        for (int i = 0; i < 4; ++i) { commands->publish(msg); spin(.03); }
    };
    spin(.5);
    expect({0, 0, 0, 100}, "Startup must remain stopped");
    if (automatic_spin) {
        auto permissions = driver->create_publisher<std_msgs::msg::Bool>("spin_motion_permitted", 1);
        spin(.1);
        const auto permit = [&](bool value) {
            std_msgs::msg::Bool msg;
            msg.data = value;
            permissions->publish(msg);
            spin(.06);  // Allow permission, arbiter tick, and frame delivery to complete.
        };
        if (continuous_spin) {
            send(0., 0., 0.);
            expect({0, 0, 0, 100}, "Idle yaw requires spin permission");
            permit(true);
            send(0., 0., 0.);
            expect({0, 0, 5000, 100}, "Idle command must encode 10 rad/s without a hit or translation");
            permit(true);
            send(.2, -.1, 0.);
            expect({50, 100, 5000, 100}, "Continuous yaw must preserve both navigation translation fields");
            permit(true);
            send(.2, -.1, -.35);
            expect({50, 100, 5000, 100}, "Continuous yaw must take priority over an explicit turn");
            permit(false);
            send(.2, -.1, 2.0);
            expect({50, 100, 500, 100}, "Explicit yaw remains limited to 1 rad/s without automatic spin permission");
            permit(true);
            send(.2, -.1, 0.);
            permit(false);
            expect({50, 100, 0, 100}, "Revoking spin permission must leave translation intact");
            permit(true);
            for (int i = 0; i < 3; ++i) send(.2, -.1, 0.);
            expect({50, 100, 0, 100}, "A fresh command cannot reuse stale spin permission");
            permit(true);
            send(0., 0., 0.);
            spin(.28);
            expect({0, 0, 0, 100}, "Expired command must stop continuous spin");
            permit(true);
            send(0., 0., 0.);
            std_msgs::msg::Bool stopped;
            stopped.data = true;
            stops->publish(stopped);
            spin(.05);
            permit(true);
            send(.2, -.1, 0.);
            expect({0, 0, 0, 100}, "Emergency stop must hold with renewed spin permission and commands");
            stopped.data = false;
            stops->publish(stopped);
            spin(.05);
            send(0., 0., 0.);
            expect({0, 0, 0, 100}, "Stop release must require a new spin permission");
            rclcpp::shutdown();
            return 0;
        }
        send(.2, 0, 0);
        expect({0, 100, 0, 100}, "Translation must not start spin without permission");
        permit(true);
        send(.2, 0, 0);
        expect({0, 100, 500, 100}, "Translation must add CAN yaw beyond the hit duration");
        permit(true);
        send(0, -.2, 0);
        expect({100, 0, 500, 100}, "Lateral motion must keep spin active");
        permit(true);
        send(.0005, 0, 0);
        expect({0, 0, 0, 100}, "Sub-resolution translation must not start spin");
        permit(true);
        send(0, 0, 0);
        expect({0, 0, 0, 100}, "Stopping translation must stop automatic spin");
        permit(true);
        send(-.2, 0, 0);
        expect({0, -100, 500, 100}, "Reverse translation must also spin");
        permit(false);
        expect({0, -100, 0, 100}, "Spin permission loss must suppress automatic yaw");
        permit(true);
        send(.2, 0, 0);
        spin(.28);
        expect({0, 0, 0, 100}, "Expired translation must stop automatic spin");
        permit(true);
        send(.2, 0, 0);
        std_msgs::msg::Bool stopped;
        stopped.data = true;
        stops->publish(stopped);
        spin(.05);
        expect({0, 0, 0, 100}, "Emergency stop must suppress automatic spin");
        rclcpp::shutdown();
        return 0;
    }
    send(.2, 0, 0); expect({0, 100, 0, 100}, "Forward must use the second field");
    send(-.2, 0, 0); expect({0, -100, 0, 100}, "Reverse sign is wrong");
    send(0, .2, 0); expect({-100, 0, 0, 100}, "Left must negate the first field");
    send(0, -.2, 0); expect({100, 0, 0, 100}, "Right sign is wrong");
    send(0, 0, .3); expect({0, 0, 150, 100}, "Positive yaw changed");
    send(0, 0, -.3); expect({0, 0, -150, 100}, "Negative yaw changed");
    send(.2, -.1, .4); expect({50, 100, 200, 100}, "Combined axes are coupled");
    send(2., 1.2, 0.); expect({-600, 1000, 0, 100}, "In-range translation was clipped");
    send(-3., -3., 1.2); expect({1000, -1000, 500, 100}, "Configured CAN limits were not enforced");
    spin(.35); expect({0, 0, 0, 100}, "Command timeout must stop motion");
    std_msgs::msg::Bool stopped;
    stopped.data = true;
    stops->publish(stopped); spin(.05);
    send(.2, 0, 0); expect({0, 0, 0, 100}, "Emergency stop must discard commands");
    stopped.data = false;
    stops->publish(stopped); spin(.05);
    expect({0, 0, 0, 100}, "Stop release must not replay commands");
    send(.2, 0, 0); expect({0, 100, 0, 100}, "Fresh command did not resume");
    if (!transport_ready) throw std::runtime_error("Successful transmit not reported ready");
    controller->result = LIBUSB_ERROR_NO_DEVICE;
    spin(.08);
    if (transport_ready) throw std::runtime_error("Failed transmit incorrectly reported ready");
    expect({0, 0, 0, 100}, "Failed transmit did not discard old command");
    controller->result = USB_CAN_OK;
    controller->reconnect_succeeds = true;
    spin(.25);
    if (!transport_ready) throw std::runtime_error("Transport recovery not reported");
    if (controller->reconnect_attempts<2) throw std::runtime_error("Disconnected USB was not retried");
    expect({0, 0, 0, 100}, "Transport recovery replayed old motion");
    send(.2, 0, 0); expect({0, 100, 0, 100}, "Fresh command after transport recovery failed");
    controller->result = LIBUSB_ERROR_NO_DEVICE;
    controller->reconnect_succeeds = false;
    spin(.05);
    stopped.data = true;stops->publish(stopped);spin(.05);
    controller->result = USB_CAN_OK;
    controller->reconnect_succeeds = true;
    spin(.25);
    send(.2, 0, 0);expect({0, 0, 0, 100}, "USB reconnect overrode emergency stop");
    stopped.data = false;stops->publish(stopped);spin(.05);
    expect({0, 0, 0, 100}, "Stop release after reconnect replayed an old command");
    send(.2, 0, 0);expect({0, 100, 0, 100}, "Fresh command after second reconnect failed");
    std::cout << "PASS transport failure health and no stale command replay\n";
    executor.remove_node(controller);
    controller.reset();
    executor.remove_node(driver);
    driver.reset();
    rclcpp::shutdown();
    std::cout << "PASS four directions, signed little-endian fields, yaw, timeout and emergency stop\n";
}
