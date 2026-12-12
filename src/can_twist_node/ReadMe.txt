需要安装 libusb-1.0-0-dev
命令如下:
sudo apt install libusb-1.0-0-dev ros-humble-rclcpp ros-humble-geometry-msgs
can_card 参数（can_twist_node）:
  usb_can_v2  2023 款 CAN 卡（默认，行为与旧版完全一致）
  usb_fdcan   2025 款 CAN 卡（STM32G431, VID:PID 0483:5740）
  auto        自动探测在位卡片（2025 款优先）

V3 通信修复说明：
- 接收头的 DLC 位于 byte[6]；byte[7] 是错误状态标志，不能作为长度。
- 仅向业务节点分发标准 ID、经典 CAN 数据帧，校验长度和完整帧边界。
- 0x153 中的 RFID、剩余弹量及处罚信息通过 game_ 缓存发布。
- V3 每次仅允许一条待完成发送，等待固件 ACK（最多 100 ms）。
  USB 写入或 ACK 超时返回错误，不自动重发旧的运动指令。
- USB 断开或端点异常后每 500 ms 尝试重新打开，保留订阅回调，
  并恢复通过 set_termination 显式设置过的终端电阻状态。
- ACK 来自 CAN 卡固件的发送完成/错误回调，不代表目标 MCU 已执行。
  参考固件将 32 位 CAN 错误标志转为 8 位 ACK，可能截断成 0；
  因而收到零状态 ACK 也不能证明总线无错误，这需要配套固件修正。
  当前 ACK 不带指令序号；总线异常下的迟到 ACK 仍需实卡验证。
- 默认 launch 和 can_card 默认值保持不变，请通过部署配置显式选择。

驱动回归测试（Linux，安装 libusb 开发头文件后）：
g++ -std=c++17 -Wall -Wextra -Wpedantic -pthread -Isrc/usb_can_transport/include src/usb_can_transport/test/fdcan_transport_test.cpp src/usb_can_transport/src/fdcan_transport.cpp src/usb_can_transport/src/can_card.cpp src/usb_can_transport/src/transport.cpp -o /tmp/fdcan_transport_test
/tmp/fdcan_transport_test
