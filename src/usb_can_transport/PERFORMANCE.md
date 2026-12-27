# 桥接延迟测试与本轮优化

后续纯 vcan、三轮 CPU 分核与调度配对实验见 [SCHEDULING.md](SCHEDULING.md)。

## 修改内容

`BridgeDevice` 原来在整个 USB 发送及 V3 ACK 等待期间持有管理锁。
主循环的 `tick()`、`ready()`、`session_ns()` 会被这把锁阻塞，影响健康响应及后续命令接纳。
现在用操作锁保护驱动生命周期与会话切换，短状态锁只保护管理状态；发送等待期间释放状态锁，
`tick()` 取不到操作锁时立即返回。断线、TTL、旧会话拒收和 ACK 超时处理保留。

这项修改解决管理路径阻塞，不等于消除 USB 接收转发的调度峰值。
RX 原本就在 USB 回调中直接写入 vcan，不需要绕过 TX 队列，也没有加入新的 RX 工作线程。
没有修改默认卡型、auto 选择、启动配置或业务协议。

## 无硬件测试

视觉仓库构建：

```bash
cmake -S io/can-bridge -B build-can -DBNGU_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-can -j4
ctest --test-dir build-can --output-on-failure
```

导航仓库构建对应 ROS 包：

```bash
colcon build --packages-select usb_can_transport --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ctest --test-dir build/usb_can_transport --output-on-failure
```

导航也可不依赖 ROS 构建：

```bash
cmake -S src/usb_can_transport/standalone -B build-can -DBNGU_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-can -j4
ctest --test-dir build-can --output-on-failure
```

下文 `BUILD` 在视觉中为 `build-can`，在导航中为 `build/usb_can_transport`。
`TEST` 分别为 `io/can-bridge/test` 和 `src/usb_can_transport/test`。
需要 Linux 的 vcan、iproute2、taskset、Python3，以及创建测试接口的权限；普通用户需可执行 `sudo -n ip`。
脚本只启动链接了模拟 libusb 的 `bridge_mock`，不会打开实体卡、相机或串口。
只创建随机命名的新 vcan，退出删除自己创建的接口，不操作已有 vcan0。

```bash
# 双客户端，老卡和新卡各 4000 帧，200 Hz；输出目录每次使用新名字。
python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-normal

# 桥接、两个客户端和两个计算负载线程共用两核。
# 核心编号必须存在于当前进程允许使用的 CPU 列表中。
python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-cpu \
  --cpu-workers 2 --cpus 0,1

# 仅第一个客户端模拟 4 ms 业务回调，观察对另一客户端的影响。
python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-callback --callback-us 4000

# 独立的缺 ACK / 旧卡慢 USB OUT 管理阻塞回归。
"$BUILD/bridge_contention_test" --check
```

`latency_probe` 使用测试协议 `0x120 -> 0x153`，8 字节载荷为本机单调时钟标记。
它不是实际电控业务协议，不能直接对正在工作的机器人发送这些测试载荷。
脚本的模拟器入口固定为 `bridge_mock`，不提供隐式连接实体 USB 的选项。

支持 `--baseline-build OLD_BUILD` 使用同一个客户端探针比较两个桥接二进制。
基线与候选应编译为相同优化等级、使用相同追踪代码，只保留待比较的实现差异。
不能直接拿不带追踪的旧二进制对比开启追踪的候选，宣称差异全是优化收益。
本轮基线通过优先 include 原提交的 `bridge_device.hpp`，其余源码、追踪和探针相同。

## 分段观测

设置 `BNGU_CAN_TRACE=/path/to/rx.csv` 可在生产桥接中启用 RX 追踪。
追踪默认关闭；开启时预分配最多 100000 条记录，只在 USB RX 线程追加内存记录，
正常退出、USB 线程停止后写 CSV。满额后增加 overflow 计数，不逐帧写盘。
请用 SIGTERM/SIGINT 正常退出；强杀进程可能来不及保存。
追踪会带来计时及内存写入开销，因此对照必须保持一致。

| 区间 | 含义 |
| --- | --- |
| usb_return → bridge_callback | USB 读取返回后的解析、分发及调度等待 |
| bridge_callback → write_begin | 构造 CAN 帧的耗时及可能的线程抢占 |
| write_begin → write_end | vcan 写入调用的墙钟耗时，包含被调度出去的时间 |
| kernel → client receive | 内核入队至客户端 recvmsg 返回，含缓冲排队和调度 |
| client receive → callback begin | 客户端筛选、查找回调等处理 |
| callback begin → callback end | 业务回调耗时 |

所有应用计时点使用单调时钟；内核 SO_TIMESTAMPNS 来自实时时钟并在接收时换算，
可能受系统校时和换算误差影响，报告保留负值计数，不静默删除。
旧卡的 usb_return 指完成该帧的最后一次读取；不是物理 CAN 到达时间。
CSV 记录不能测出 MCU 采样、固件排队、物理 CAN 传输、USB 主机交付之前的延迟。
真实业务帧没有唯一标记时，不能仅凭相同载荷把多个进程的记录可靠配对。

探针可选 Observer 在业务回调结束后记录接收时刻和回调起止。
生产默认不设置 Observer；启用后 Observer 自身耗时可能影响下一帧，应只做有界内存记录。

输出包含发送、桥接、两客户端原始 CSV、每核/每线程 CPU 原始采样、日志及 `summary.json`。
摘要给出 P50、P99、P99.9、最大值、超过 1/5 ms 次数、缺失、重复、乱序及载荷异常。
CPU 为 100 ms 采样窗口，线程百分比以单核为 100%，不是逐帧瞬时占用。
CPU 采样异常会写入报告并使测试失败，不把空统计当成功。
丢帧或发送失败同样返回非零；百分位只描述收到的有效样本，必须同时查看缺失计数。
输入发送迟到也单独记录，不能把发送速度不足当成高吞吐。

## 本轮软件测量

环境：WSL2 Linux 6.18.58.1，4 个可用逻辑 CPU，Release，模拟 libusb、真实 vcan、真实 Client。
普通与 CPU 竞争对照每种卡、每个版本发送 2000 帧，200 Hz，两客户端同时接收。
CPU 竞争组使用 taskset 将桥接、探针及两个负载线程限定到 CPU 0、1，两核采样占用接近 100%。
每组只运行一次，顺序为基线两种卡、候选两种卡；属于探索性测量，不能据此宣称稳定的尾延迟收益。

管理阻塞回归单次结果：

| 场景 | 原管理查询耗时 | 修改后 | 修改后查询完成时 |
| --- | ---: | ---: | --- |
| V3 不回 ACK | 99.149 ms | 1.552 μs | TX 仍在等待 ACK |
| 旧卡 USB OUT 延迟 100 ms | 99.245 ms | 5.683 μs | TX 仍在发送 |

V3 仍以超时失败并转离线，旧卡仍以 USB 完整写入成功为准。
此测试在正常调度环境检查并发关系，不作为满载机器的微秒级硬门限；若测试线程被暂停超过 100 ms，也可能失败。

USB 读取返回 → 客户端回调开始，单位 ms；每格为 P99 / 最大值：

| 负载 | 卡型 | 版本 | 客户端 0 | 客户端 1 |
| --- | --- | --- | ---: | ---: |
| 普通 | 旧卡 | 基线 | 0.288 / 0.616 | 0.211 / 0.802 |
| 普通 | 旧卡 | 候选 | 0.245 / 1.532 | 0.210 / 4.618 |
| 普通 | V3 | 基线 | 0.257 / 0.931 | 0.216 / 0.866 |
| 普通 | V3 | 候选 | 0.244 / 0.699 | 0.221 / 0.989 |
| 两核竞争 | 旧卡 | 基线 | 0.328 / 3.836 | 0.691 / 8.179 |
| 两核竞争 | 旧卡 | 候选 | 0.442 / 3.539 | 0.766 / 3.565 |
| 两核竞争 | V3 | 基线 | 0.665 / 2.723 | 0.633 / 5.543 |
| 两核竞争 | V3 | 候选 | 0.342 / 3.320 | 0.607 / 5.625 |

上述各组两个客户端均收齐 2000 帧，无重复、乱序或无效载荷。
候选的普通接收峰值没有一致下降，部分还上升，不能声称已解决截图中的毫秒级峰值。
竞争组候选解析分发 P99 为旧卡 7.142 μs / V3 4.732 μs；
vcan 写入调用墙钟最大为 8.963 ms / 6.612 ms。后者包含调度等待，不等于内核计算耗时。
多核下客户端可能在写入调用返回之前已开始执行，不能简单相加各段百分位或最大值。

慢回调组每种卡 600 帧，第一个客户端回调目标为 4 ms：
其回调 P99 分别约 4.126 ms / 4.123 ms；第二客户端约 0.110 μs / 0.131 μs；两侧均收齐。
这是受控假负载，不是实际视觉算法或导航栈成绩。

验证包括两边各 5 项 CTest（报告统计测试内含 3 个单测）、两代卡 auto 双客户端持续收发，
以及本轮负载与分段测量。整机视觉/导航硬件运行、实卡 CAN 总线和现场峰值改善仍待验证。
