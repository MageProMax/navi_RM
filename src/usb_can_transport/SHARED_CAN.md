# 单张 USB-CAN 卡共享（支持老卡和 V3，显式启用）

视觉和导航访问同一 `vcan` 接口，只有 `usb_can_bridge` 打开实体卡。
不依赖 ROS；保留旧卡/V3 直连及现有 launch 默认值。仅支持经典标准数据帧（11 位 ID，0..8 字节）。
共享模式下，视觉和导航都固定选择socketcan，物理卡只在桥接程序选择：

| 桥接配置 | 物理卡 | USB发送/接收端点 | 发送完成语义 |
| --- | --- | --- | --- |
| `--card usb_can_v2` | 老卡1a86:55d3 | OUT 0x02 / IN 0x82 | 完整USB写入，不等待V3 ACK |
| `--card usb_fdcan` | V3卡0483:5740 | OUT 0x01 / IN 0x81 | 完整USB写入并收到合法A5回执 |
| `--card auto` | 自动枚举上述两种卡 | 根据选中卡切换 | 沿用选中卡的发送语义 |

省略`--card`仍选择V3，兼容首版共享桥接命令。使用`--card auto`时：
- 无卡时等待，每500ms重试枚举；枚举失败不猜测卡型。
- 只插老卡/新卡时选择对应卡；启动或断线重选时两种都在则优先V3。
- 正常工作期间插入另一种卡，不抢占当前健康连接。
- 当前卡断线后重新枚举，允许老卡与V3之间更换，恢复接收回调并更新会话、拒绝旧命令。
- 优先卡已枚举但打开失败（例如权限或占用）时保持离线重试，不悄悄改用次优卡。
- 目前按卡型VID/PID选择，不按序列号区分多张相同卡型；同型多卡需只保留目标卡，或另行增加序列号选择。

## 编译与启动

无需编译完整导航：

```bash
cmake -S src/usb_can_transport/standalone -B build-can
cmake --build build-can -j
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set dev vcan0 up
```

物理 CAN 的速率仍由对应卡的固件/现有协议配置；给 vcan 设置速率不会改变实体卡。
只允许把桥接绑定到专用虚拟 CAN 接口，不能绑定物理 can0。
启动者须具有实体 USB 设备访问权限（udev 规则）；正常收发不需要 root。

所有允许下发的 ID 必须显式列出。每项是 `ID:latest|fifo:TTL毫秒`。
TTL 允许 1..2047ms；按业务协议确定，不是保证送达时间。

```bash
# 老卡，示例仅放行导航控制，期限100ms需按控制周期验证。
./build-can/usb_can_bridge --card usb_can_v2 vcan0 0x120:latest:100
# 或换成V3；两条命令二选一，不可同时占用同一vcan接口。
./build-can/usb_can_bridge --card usb_fdcan vcan0 0x120:latest:100
# 或自动识别；视觉、导航配置不需要改。
./build-can/usb_can_bridge --card auto vcan0 0x120:latest:100
```

`latest` 只替换同 ID 尚未发送的值，`fifo` 保留事件顺序。总队列上限64帧。
新会话之前、超期和断线时的待发帧被丢弃，不自动重发。已进入控制器的帧不能撤回。
USB接收直接非阻塞注入vcan，无无限接收队列；注入失败计入dropped。

当前视觉 standard 使用0x123角度、0x127带射击、0x121退出增量清零。
开启这些ID前需电控确认事件语义、允许频率和TTL，尤其不能随意把开火指令当可覆盖角度。
例如经确认后可在导航命令后追加 `0x123:latest:50 0x127:fifo:50 0x121:fifo:100`。
这仅为配置语法示例，不是已实卡验证的推荐频率/期限。
禁止其他程序使用同一控制ID写入冲突命令。上层成功返回仅代表本机提交。

导航通过显式参数启用（原 launch 不变）：

```bash
ros2 run can_twist can_twist_node --ros-args -p can_card:=socketcan -p can_interface:=vcan0
```

视觉依然使用原 `usb_can_v2` 类，构建时开启共享后端，运行时通过环境变量选择。
在视觉仓库中执行：

```bash
cmake -S . -B build -DBNGU_SHARED_CAN_INCLUDE_DIR=/绝对路径/navi_rm_read/src/usb_can_transport/include
cmake --build build --target standard -j
BNGU_CAN_INTERFACE=vcan0 ./build/standard configs/standard3.yaml
```

也可以把通信包 `include` 整个目录安装到公共位置，显式指定它；无需链接导航的ROS库。
未设置该环境变量时视觉仍走旧USB路径；配置环境变量却未启用构建支持时直接报错，不悄悄回退占用实体卡。
改动了类布局，开启/关闭功能后需重新编译视觉所有依赖该头文件的目标。

## 健康、回环和时序

- 同一CAN socket收发且关闭接收自身消息，避免实体上行重新发回USB。
- 独立Linux抽象Unix socket `bngu-can-bridge-接口名` 提供健康，绑定同时阻止同一接口启动第二个桥接。
- 客户端每100ms请求健康；响应携带生成时间与USB会话，超过350ms即离线。
  `ready()`同时要求运行中、实体卡在线与新鲜健康；非物理发送确认，仍有有限检测窗口。
- 新卡ACK仅在桥接内处理，最多等待100ms。错误ACK信息仍受现有固件限制。
  老卡沿用ID大端两字节+载荷的USB发送格式，没有该ACK等待。
- BridgeDevice屏蔽两种物理驱动差异。V3沿用驱动内重连；老卡由桥接每500ms重建失效驱动，
  恢复接收回调，并更新会话时间。旧卡直连路径没有被改成自动重连。
  两种模式的tx成功计数均不代表目标电控执行成功，且具体卡端确认强度不同。
- 命令使用内核入队时间判定过期；墙上时钟转换到单调时钟，时钟突变时保守丢弃。
- 接收拒绝旧USB会话之前的socket积压，但不改变现有视觉IMU采样/时间对齐算法。
  视觉仍按业务回调到达时间打姿态时间戳：共享路径新增的USB回调到业务回调延迟尚未补偿。
  因此必须在相机/雷达高负载下对照直连测姿态延迟、P99及图像插值情况后再正式上车。
- 低速客户端有自己的内核接收缓冲；本方案不保证零丢帧或硬实时，不把无限扩容当成可靠性。
- 桥接退出/卡掉线，vcan仍可能存在，candump看到本机发送不能证明MCU收到。
- 退出时桥接不猜测电控停车/停火帧，电控侧必须具备控制超时处理。

```bash
candump vcan0
```

## 可重复软件验证

新增分段延迟、CPU 竞争和慢回调测试，以及管理锁优化的测量结果，见 [PERFORMANCE.md](PERFORMANCE.md)。

```bash
cmake -S src/usb_can_transport/standalone -B build-can -DBNGU_BUILD_TESTS=ON
cmake --build build-can -j
ctest --test-dir build-can --output-on-failure
bash src/usb_can_transport/test/run_socketcan_test.sh ./build-can/bridge_mock ./build-can/socketcan_test usb_can_v2
bash src/usb_can_transport/test/run_socketcan_test.sh ./build-can/bridge_mock ./build-can/socketcan_test usb_fdcan
```

集成测试使用真实内核vcan和生产桥接代码，只有USB被链接期替换：双客户端交替发64帧，
MCU模拟返回0x153，两边分别检查序号/载荷/重复，桥接退出且客户端暂停后检查健康失效。
脚本需要sudo免密配置vcan，退出删除本次创建的唯一测试接口，日志保留在输出的临时目录。
新增bridge_device_test验证老卡启动缺卡、重连、会话/期限拒绝和回调恢复；
双卡分别运行同一vcan客户端测试，mock校验两种不同USB报文格式，老卡不返回A5。
mock不是实体CAN时序/带宽证明。实卡还需两程序并行、高IO、拔插、控制超时与延迟对照测试。
