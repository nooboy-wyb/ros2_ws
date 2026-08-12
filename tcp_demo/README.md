# C++ TCP Demo —— 参数指标可视化示例

一个不依赖 ROS2 的独立 TCP 演示程序，用 **吞吐量 / 延迟(RTT) / 校验 / 包序** 四个指标，
直观展示 TCP 协议“可靠、有序、面向字节流”的实际好处。

## 目录结构

```
tcp_demo/
├── CMakeLists.txt
├── src/
│   ├── common.h      # 协议头 + 通用收发/格式化工具
│   ├── server.cpp    # TCP 回显服务器 (统计每路连接的吞吐/校验/包序)
│   └── client.cpp    # 测试客户端 (echo 测延迟 / bulk 测吞吐)
└── README.md
```

## 一、编译

```bash
cd ~/ros2_ws/tcp_demo
cmake -B build && cmake --build build -j
```

产物在 `build/tcp_server` 和 `build/tcp_client`。

## 二、操作步骤

### 第 1 步：启动服务器（终端 1）

```bash
./build/tcp_server            # 默认监听 0.0.0.0:9000
./build/tcp_server -p 9001    # 可指定端口
```

看到 `TCP 回显服务器已启动` 即成功。

### 第 2 步：跑延迟测试（终端 2）

```bash
./build/tcp_client -m echo -n 1000 -s 1024
```

关注：**RTT 最小/平均/最大**，以及吞吐量。

### 第 3 步：跑吞吐测试（终端 2）

```bash
./build/tcp_client -m bulk -n 20000 -s 8192
```

关注：**平均吞吐 (MB/s)**，以及“0 丢失 / 0 损坏 / 0 乱序”。

### 第 4 步：对比参数，直观看出好处

**延迟调优实验**（先在终端 1 启动服务器，再换不同服务器参数跑同一个客户端命令）：

| 你想看什么 | 终端 1（服务器） | 终端 2（客户端） | 预期 RTT |
|---|---|---|---|
| ① 默认配置（复现小包延迟坑） | `./build/tcp_server` | `./build/tcp_client -m echo -n 200 -s 512` | ~41 ms |
| ② 服务器开 NODELAY（修复发送端 Nagle） | `./build/tcp_server -n` | 同上 | **~0.07 ms** |
| ③ 只开 QUICKACK（对照，无效） | `./build/tcp_server -q` | 同上 | 仍 ~41 ms |
| ④ 双向都开 NODELAY | `./build/tcp_server -n` | `... -m echo -n 200 -s 512 -N` | ~0.05 ms |

**吞吐对比实验**（服务器用 `-n` 启动，消除 Nagle 干扰，让对比纯粹反映流水线收益）：

```bash
./build/tcp_server -n
```

| 你想看什么 | 命令 | 预期吞吐 |
|---|---|---|
| 流水线窗口 1（同一时刻只 1 个包在途） | `./build/tcp_client -m bulk -n 2000 -s 4096 -w 1 -N` | ~200 MB/s（受 RTT 限制） |
| 流水线窗口 64 | `./build/tcp_client -m bulk -n 20000 -s 8192 -w 64 -N` | ~500 MB/s |
| 不配合 NODELAY（默认 Nagle 会拖慢逐包模式） | `./build/tcp_client -m bulk -n 200 -s 4096 -w 1` | ~195 KB/s（每包 40ms） |
| 加大包负载 | `./build/tcp_client -m bulk -n 2000 -s 65536 -w 64 -N` | 更高 |
| 跨机器测试（同一局域网） | 服务端 `./build/tcp_server -n`，客户端 `./build/tcp_client -h <服务器IP>` | 视网络而定 |

> 本机回环实测：窗口 1 → 214 MB/s，窗口 64 → 508 MB/s（约 2.4 倍）。
> 回环 RTT 只有 0.05ms，收益不夸张；在 **高 RTT 的真实网络**（跨机房 ~10ms）里，
> 流水线窗口的收益可达几十倍 —— 这正是 TCP 滑动窗口存在的意义。

> 本机实测（Linux 回环）：默认 RTT ≈ 41ms，服务器加 `-n` 后降到 ≈ 0.07ms，**约 600 倍**提升。

### 为什么默认会慢 41ms？（真实的 TCP 知识点）

服务器回显时把 **header(12B) 和 payload 分两次 send()** —— 这正是很多真实协议的写法。
这触发了两个 TCP 机制的“握手死锁”：

1. **Nagle 算法**（发送端）：已有未 ACK 的数据在途时，小包会被攒着等拼包；
2. **Delayed ACK**（接收端）：收到小包后不立即确认，最多拖 40ms 等捎带。

于是每个回显的第二段都等 40ms 才被 ACK 放行，RTT 被拉满到 41ms。
`TCP_NODELAY` 关闭 Nagle 后立竿见影；而 `TCP_QUICKACK` 只管接收端确认、
不解发送端的 Nagle，所以单独开无效——**调优要对症下药**。

## 三、指标含义

| 指标 | 含义 | 说明 TCP 的什么好处 |
|---|---|---|
| 平均吞吐 | 每秒传输字节数 | TCP 大缓冲区 + 流水线，传输效率高 |
| RTT 最小/平均/最大 | 单包往返时延 | 面向连接、低抖动；Nagle / Delayed ACK 直接决定小包延迟 |
| 数据校验 | 回显数据与原始模式逐字节比对 | TCP 校验和 + 重传保证 **可靠** |
| 包序校验 | 序号是否严格递增 | TCP 保证 **有序字节流**，应用层免排序 |

测试结束后，**服务器终端**也会打印该连接的接收包数、字节数和平均吞吐，方便两端对账。

## 四、参数总览

### 服务器 `tcp_server`
| 参数 | 说明 |
|---|---|
| `-p <端口>` | 监听端口 (默认 9000) |
| `-n` | 对每个连接开 TCP_NODELAY（关闭 Nagle，消除小包延迟） |
| `-q` | 对每个连接开 TCP_QUICKACK（对照项，此处无效） |

### 客户端 `tcp_client`
| 参数 | 说明 |
|---|---|
| `-h <主机>` | 服务器地址 (默认 127.0.0.1) |
| `-p <端口>` | 端口 (默认 9000) |
| `-m <echo\|bulk>` | 模式：echo 测延迟，bulk 测吞吐 |
| `-n <包数>` | 发包数量 |
| `-s <字节>` | 每包负载大小 |
| `-w <数量>` | bulk 在途窗口（流水线并发） |
| `-N` | 开启 TCP_NODELAY（禁用 Nagle） |

## 五、停止

任一终端 `Ctrl+C` 即可，服务器会打印退出前的所有连接统计。
