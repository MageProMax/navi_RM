需要安装 libusb-1.0-0-dev
命令如下:
sudo apt install libusb-1.0-0-dev ros-humble-rclcpp ros-humble-geometry-msgs
can_card 参数（can_twist_node）:
  usb_can_v2  2023 款 CAN 卡（默认，行为与旧版完全一致）
  usb_fdcan   2025 款 CAN 卡（STM32G431, VID:PID 0483:5740）
  auto        自动探测在位卡片（2025 款优先）
