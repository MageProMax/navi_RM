# 视觉与导航单卡共享：完整通信代码阅读说明

本文介绍本次共享通信涉及的完整代码链路，不是整套视觉识别/导航规划算法的说明。
这些算法、CAN业务字段及默认launch没有因共享模式而改变。

## 1. 三个进程与两种物理卡

```text
导航can_twist_node → SocketCan → bngu_can::Client ─┐
                                                ├→ vcan0 ↔ usb_can_bridge ↔ BridgeDevice → 实体卡
视觉standard → io::usb_can_v2 → bngu_can::Client ─┘
```

上层固定使用socketcan；桥接通过`--card`选择UsbCan（老卡）、UsbFdcan（新卡）或auto自动枚举。
两个业务程序不需要知道实体USB的端点、报文头或ACK，也不通过ROS互相转发。

| 名称 | 在哪里运行 | 负责什么 |
| --- | --- | --- |
| `RawSocket` | 三个进程各有实例 | Linux原始CAN帧读写、绑定接口及内核时间戳 |
| `Client` | 视觉和导航各有实例 | ID订阅、接收线程、桥接健康检查、本机发送 |
| `SocketCan` | 导航 | 将Client包装成已有CanCard接口 |
| `usb_can_v2` | 视觉 | 保留旧类名，在内部选择原直连或Client |
| `BridgeQueue` | 桥接 | 发送白名单之后的有界排队/同ID最新值覆盖 |
| `BridgeDevice` | 桥接 | 唯一持有实体卡、隐藏两代驱动差异 |

## 2. 导航仓库逐文件

### `include/usb_can_transport/can_card.hpp` 与 `src/can_card.cpp`

`CanCard`定义transmit/listen/ready/close/set_termination。
`open_can_card(type, interface)`根据配置创建具体实现：

```cpp
if (type == "socketcan") return std::make_unique<SocketCan>(interface);
if (type == "usb_fdcan") return std::make_unique<UsbFdcan>();
```

旧卡通过原CanCardAdapter包装；导航工厂的auto仍指直连探测，独立桥接的`--card auto`由BridgeDevice实现。
共享时一定选socketcan；不能让导航选auto又让桥接抢同一USB卡。

### `include/usb_can_transport/socketcan.hpp`

该类很薄，只把CanCard调用交给Client：

```cpp
int transmit(uint16_t id, const uint8_t* data, int length) override {
    return client_.transmit(id, data, length);
}
```

ready同样转发给Client。set_termination返回不支持，避免某个上层客户端改变共享实体卡状态。

### `include/usb_can_transport/shared_socketcan.hpp`

公共实现只依赖Linux接口和C++标准库，不依赖ROS、yaml或libusb。
视觉通过CMake include路径复用同一份头文件，不需要链接导航程序。

RawSocket构造时创建PF_CAN/SOCK_RAW/CAN_RAW socket，按接口名获取ifindex并bind，
设置非阻塞、close-on-exec和SO_TIMESTAMPNS。关闭CAN_RAW_RECV_OWN_MSGS，但保留默认本地回环，
这样其他socket仍能收到本机发送，而桥接不会收到自己注入的物理上行帧。

RawSocket发送完整can_frame；有效载荷仍然是0..8字节。
接收检查结构长度、标准ID及DLC，并将内核CLOCK_REALTIME入队时间转换为本机单调时间。
这不是传感器采样时间，也不是跨机器同步时钟。

Client构造后启动接收线程。listen将回调存进map，并更新CAN_RAW_FILTER，
让内核只分发注册的ID。收到帧时取出对应回调，在锁外调用。

Client每100ms通过独立的抽象Unix datagram socket查询桥接健康。
响应包含协议magic、ready、USB session、生成时刻和统计。
超过350ms的旧响应不会刷新在线状态；没有新鲜健康时transmit返回失败。
线程还会丢弃USB会话之前的接收积压。

Client::transmit的0返回值仅代表写入本机vcan成功：白名单、TTL、实体USB发送等发生在其后。
该语义与直连驱动的同步返回值不同，不能当成电控执行确认。

### `include/usb_can_transport/bridge_queue.hpp`

Pending包含can_frame、内核入队单调时间stamp和Rule（latest/ttl_ms）。
队列最多64条，mutex+condition_variable保证接收主线程和发送线程同步。

- latest：移除同ID的尚未发送值，将新值放到队尾，避免固定占头造成其他ID饥饿。
- fifo：按顺序保留，队列满则拒绝新值。
- clear：断线/发送失败时清除待发数据。
- stop：退出时清队列并唤醒等待线程。

latest不是所有报文通用策略。事件、开火、多帧组合必须按协议选择，不能按ID盲目覆盖。

### `include/usb_can_transport/bridge_device.hpp`

这是本次补齐两代卡的关键。桥接只有这一处选择物理驱动：

```cpp
if (card == "usb_fdcan") modern_ = std::make_unique<UsbFdcan>();
else if (legacy_) reopen_legacy();
```

两种实现向桥接提供相同方法：listen_all、ready、session_ns、tick、transmit_before、close。

auto首先按USB描述符枚举VID/PID，只有老卡选UsbCan，存在V3则优先选UsbFdcan；
没有卡或枚举失败则等待下一轮。健康连接保持不抢占，断线后停止旧驱动后台线程再重新选择。
切换卡型同样恢复接收回调并更新会话。显式卡型不受auto影响，省略参数仍沿用V3默认。

V3直接委托原驱动，其内部已经负责ACK超时和重连。
老卡没有该ACK协议：transmit_before校验会话和期限后调用原UsbCan::transmit，
完整USB写入就返回该驱动的结果，不伪造CAN发送完成确认。

老卡失效后由tick每500ms尝试重建：销毁旧对象（先停止接收线程），新建驱动，
恢复listen_all，再生成新的session。tick只由桥接主循环调用，不改变老卡直连的重连行为。
发送和重建使用同一个wrapper mutex，避免设备释放时发送线程仍使用旧句柄。
卡的回调只向vcan写数据，不调用wrapper，因此关闭时join接收线程不会形成wrapper锁循环。

### `src/transport.cpp` 与 `src/fdcan_transport.cpp`

| 内容 | 老卡UsbCan | 新卡UsbFdcan |
| --- | --- | --- |
| VID:PID | 1a86:55d3 | 0483:5740 |
| 初始化 | 声明接口0/1，7字节CDC line coding | 声明接口1，自定义0x40队列复位 |
| USB发送 | ID高字节、低字节，再接载荷 | 12字节小端头部，再接载荷 |
| OUT/IN | 0x02 / 0x82 | 0x01 / 0x81 |
| USB接收 | 连续FF头+长度/ID的状态机，支持分片 | 12字节头部，DLC位于byte[6] |
| A5 ACK | 不使用 | 仅在驱动内部识别、等待发送额度 |

两个驱动都支持listen_all兜底：优先调用具体ID回调，没有则调用兜底回调。
桥接只注册兜底，避免为所有11位ID创建2048个回调。
老卡驱动除此兜底入口外没有为共享模式重写原收发逻辑。

V3额外有transmit_before(expected_session, deadline)，在发送锁内再次校验，
防止排队和重连间隙导致旧指令进入新USB会话；原transmit委托此入口但不附加期限。

### `src/usb_can_bridge.cpp`

main解析接口、卡型和发送规则；通过rtnetlink只接受内核kind=vcan，避免误绑定物理can0形成反射。
绑定`bngu-can-bridge-接口名`抽象Unix socket，也防止同一接口启动第二个桥接。

上行：物理驱动listen_all回调构造can_frame，非阻塞写vcan，失败计入dropped。
没有无限增长的上行用户队列。

下行：主循环从vcan读取帧，检查ID白名单、实体在线、会话时间，入BridgeQueue。
发送线程pop后再次检查期限/会话，再调用BridgeDevice::transmit_before。
发送失败计数并清除积压，不自动重放旧运动指令。

主循环同时回复健康请求和执行旧卡tick。Shutdown guard确保退出或异常时先stop队列、
join发送线程、close物理驱动，再销毁回调捕获的计数器和socket。
统计tx/failure/drop/rx在健康响应中携带，进程退出也打印汇总。

### `src/can_twist_node/src/can_twist_node.cc`

只在创建驱动处增加can_interface参数并传给工厂：

```cpp
const auto interface = declare_parameter<std::string>("can_interface", "vcan0");
usb_can_ = usb_can_transport::open_can_card(can_card, interface);
```

原listen(0x153/0x155)、字段解析、ROS发布和transmit(0x120)不因为共享而改写。
导航仍按原逻辑订阅cmd_vel，打包8字节控制量后调用同一接口。

## 3. 视觉仓库逐文件

### `io/usb-can-v2/usb_can_v2.hpp`

只有在BNGU_WITH_SOCKETCAN宏启用时包含公共头文件，增加
`std::unique_ptr<bngu_can::Client> socket_can_`成员。
保留类名及listen/transmit签名，避免修改DM_IMU_CAN、angle_sent、SentryReady等调用者。

### `io/usb-can-v2/usb_can_v2.cc`

构造函数先检查环境变量：

```cpp
if (const char* interface = std::getenv("BNGU_CAN_INTERFACE")) {
#ifdef BNGU_WITH_SOCKETCAN
    socket_can_ = std::make_unique<bngu_can::Client>(interface);
    return;
#else
    throw std::runtime_error("BNGU_CAN_INTERFACE requires BNGU_SHARED_CAN_INCLUDE_DIR at build time");
#endif
}
```

共享模式创建Client后立即返回，不初始化libusb、不声明实体USB接口。
未设置变量则继续原老卡直连逻辑。构建未启用却配置了变量时明确报错，不回退去抢卡。

transmit/listen各增加一个分支：

```cpp
if (socket_can_) return socket_can_->transmit(id, data, length);
if (socket_can_) return socket_can_->listen(id, callback);
```

析构时共享模式关闭Client并返回；直连模式仍执行原来的libusb清理。
类名usb_can_v2是历史名称，共享模式实际可以由老卡或V3桥接，不代表只支持老卡。

### `io/usb-can-v2/CMakeLists.txt`

BNGU_SHARED_CAN_INCLUDE_DIR默认空；只有显式指定包含公共头文件的目录时，
增加PUBLIC include和宏、C++17及Threads依赖。PUBLIC保证调用者看到的类布局和库一致。
既有bundled libusb链接、相机SDK解析策略保持不变。
可选BNGU_CAN_SMOKE_TEST单独编译测试，不要求整套视觉/相机依赖。

### 业务模块调用链（本次不改）

```text
standard构造usb_can_v2
  → DM_IMU_CAN注册配置中的imu_id（当前standard3为0x233）
  → 收到四元数后进入原姿态队列与图像时间插值
  → 原检测、估计、预测、弹道算法生成Command
  → angle_sent打包yaw/pitch两个float
  → usb_can_v2::transmit
  → Client → vcan → 桥接 → 选定物理卡
```

standard当前用0x123发绝对角、0x127发带开火语义帧、退出用0x121增量清零；
SentryReady仍监听0x161，不在这次改协议。angle_sent仍保留原ky/kp与pitch限位。
这些业务载荷没有被桥接重新编码，只有最外层USB包装随卡型改变。

IMU时间戳仍在原业务回调中生成，共享新增转发延迟未补偿，需要实卡高负载对照。

## 4. 换卡只改桥接，启用共享仍要两端显式配置

```bash
# 老卡 / 新卡二选一
./build-can/usb_can_bridge --card usb_can_v2 vcan0 0x120:latest:100
./build-can/usb_can_bridge --card usb_fdcan vcan0 0x120:latest:100
# 也可以自动识别两代卡
./build-can/usb_can_bridge --card auto vcan0 0x120:latest:100

# 导航两种卡都使用同一条命令
ros2 run can_twist can_twist_node --ros-args -p can_card:=socketcan -p can_interface:=vcan0

# 视觉构建已启用公共头文件后，两种卡同样都使用这个变量
BNGU_CAN_INTERFACE=vcan0 ./build/standard configs/standard3.yaml
```

上面桥接只放行0x120用于导航演示。实际联动必须按电控协议补齐视觉TX白名单及相应队列规则，
完整编译与规则解释见同目录SHARED_CAN.md，不能直接把演示当成正式视觉部署配置。

## 5. 验证边界

transport_test保留旧卡回归；fdcan_transport_test覆盖V3；bridge_device_test覆盖旧卡共享恢复。
bridge_mock用两套不同USB报文、端点和初始化替身运行生产桥接；socketcan_test使用真实vcan验证双客户端。
视觉shared_can_smoke直接用现有类和函数指针回调验证可选后端。

本地已通过3项驱动/物理层测试；两种卡分别64帧双客户端及16帧视觉适配层测试通过。
这些是软件测试，不证明实体卡时序、实际带宽、视觉姿态时间对齐和高IO下延迟。
Windows检出的bundled libusb链接有文本占位问题，视觉烟雾运行采用系统libusb编译同一源码；
完整视觉应用未在此环境运行，不声称已完成双程序实卡验收。
