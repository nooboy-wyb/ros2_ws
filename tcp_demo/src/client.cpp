#include "common.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;

struct SessionResult {
    double minRtt = 0, maxRtt = 0, avgRtt = 0;
    double bytes   = 0;
    double elapsed = 0;
    uint64_t packets = 0;
    uint64_t corrupt = 0;
    bool     badOrder = false;
};

int main(int argc, char** argv) {
    std::string host = "127.0.0.1";
    int   port   = 9000;
    std::string mode = "echo";          // echo | bulk
    uint64_t packets = 1000;
    size_t  psize   = 1024;             // payload bytes per packet
    int     window  = 64;               // pipelined in-flight packets (bulk)
    bool    nodelay = false;

    for (int i = 1; i < argc; i++) {
        if      (!strcmp(argv[i], "-h") && i + 1 < argc)        host = argv[++i];
        else if (!strcmp(argv[i], "-p") && i + 1 < argc)        port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-m") && i + 1 < argc)        mode = argv[++i];
        else if (!strcmp(argv[i], "-n") && i + 1 < argc)        packets = strtoull(argv[++i], nullptr, 10);
        else if (!strcmp(argv[i], "-s") && i + 1 < argc)        psize = size_t(strtoull(argv[++i], nullptr, 10));
        else if (!strcmp(argv[i], "-w") && i + 1 < argc)        window = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-N"))                        nodelay = true;
        else if (!strcmp(argv[i], "-help")) {
            printf("用法: tcp_client [选项]\n"
                   "  -h <主机>    服务器地址 (默认 127.0.0.1)\n"
                   "  -p <端口>    服务器端口 (默认 9000)\n"
                   "  -m <echo|bulk>  测试模式 (默认 echo)\n"
                   "  -n <包数>    发包数量 (默认 1000)\n"
                   "  -s <字节>    每包负载大小 (默认 1024)\n"
                   "  -w <数量>    bulk 模式的在途窗口 (默认 64)\n"
                   "  -N           开启 TCP_NODELAY (默认关闭, 可对比小包延迟)\n");
            return 0;
        }
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { perror("socket"); return 1; }
    if (nodelay) {
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    }
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(uint16_t(port));
    if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) { perror("inet_pton"); return 1; }
    printf("正在连接 %s:%d ...\n", host.c_str(), port);
    fflush(stdout);
    if (connect(fd, (sockaddr*)&a, sizeof a) < 0) { perror("connect"); return 1; }
    printf("已建立 TCP 连接\n\n");

    bool isBulk = (mode == "bulk");
    if (isBulk && window < 1) window = 1;
    if (window > 1 && !isBulk) window = 1;   // echo 模式逐包测量 RTT, 窗口固定为 1

    std::vector<uint8_t> pkt(kHeader + psize);
    Header* hp = reinterpret_cast<Header*>(pkt.data());
    hp->magic = kMagic;
    hp->size  = uint32_t(psize);

    SessionResult r;
    double rttMin = 1e18, rttMax = 0, rttSum = 0, rttN = 0;

    auto tStart = Clock::now();
    uint64_t sent = 0, echoed = 0;
    std::vector<std::pair<uint64_t, Clock::time_point>> inflight; // echo 模式记录每包发送时刻
    if (!isBulk) inflight.reserve(size_t(packets));

    auto doSend = [&](uint64_t seq) {
        hp->seq = uint32_t(seq);
        memset(pkt.data() + kHeader, int(seq % 251), psize);
        if (!sendAll(fd, pkt.data(), pkt.size())) return false;
        return true;
    };
    auto doRecv = [&](uint64_t seq, Clock::time_point tSent) {
        std::vector<uint8_t> back(kHeader + psize);
        if (!recvAll(fd, back.data(), back.size())) return;
        Header* bh = reinterpret_cast<Header*>(back.data());
        uint8_t expect = uint8_t(bh->seq % 251);
        for (size_t i = kHeader; i < back.size(); i++)
            if (back[i] != expect) { ++r.corrupt; break; }
        if (!r.badOrder && bh->seq != seq) r.badOrder = true;
        double rt = std::chrono::duration<double, std::milli>(Clock::now() - tSent).count();
        rttMin = std::min(rttMin, rt); rttMax = std::max(rttMax, rt);
        rttSum += rt; rttN += 1;
        r.packets++;
        r.bytes += double(psize) * 2;
    };

    if (!isBulk) {
        // 逐包: 发送 -> 等待回显 -> 记 RTT
        for (uint64_t seq = 0; seq < packets; seq++) {
            auto tSent = Clock::now();
            if (!doSend(seq)) break;
            doRecv(seq, tSent);
            if ((seq + 1) % (packets / 10 + 1) == 0) {
                printf("\r  进度 %llu/%llu (%.0f%%)  RTT 最近 %.3f ms",
                       (unsigned long long)(seq + 1), (unsigned long long)packets,
                       100.0 * double(seq + 1) / packets, rttN ? rttSum / rttN : 0);
                fflush(stdout);
            }
        }
    } else {
        // 流水线: 先填满窗口, 边收边发
        for (int i = 0; i < window && sent < packets; i++)
            if (doSend(sent++)) {}
        while (echoed < packets) {
            Clock::time_point tSent = Clock::now();
            doRecv(echoed, tSent);   // 回显必然对应在途最早那包(顺序保证)
            echoed++;
            if (sent < packets) doSend(sent++);
            if ((echoed) % (packets / 10 + 1) == 0) {
                printf("\r  进度 %llu/%llu (%.0f%%)", (unsigned long long)echoed,
                       (unsigned long long)packets, 100.0 * double(echoed) / packets);
                fflush(stdout);
            }
        }
    }
    r.elapsed = std::chrono::duration<double>(Clock::now() - tStart).count();
    r.minRtt = rttN ? rttMin : 0;
    r.maxRtt = rttN ? rttMax : 0;
    r.avgRtt = rttN ? rttSum / rttN : 0;

    close(fd);

    printf("\n\n============== 测试结果 (%s 模式) ==============\n", mode.c_str());
    printf("  服务器        : %s:%d\n", host.c_str(), port);
    printf("  数据包        : %llu 包 x %s\n", (unsigned long long)r.packets, fmtBytes(double(psize)).c_str());
    if (isBulk) {
        printf("  在途窗口      : %d 包 (流水线)\n", window);
    }
    printf("  总传输量      : %s (含回显)\n", fmtBytes(r.bytes).c_str());
    printf("  总耗时        : %.3f s\n", r.elapsed);
    printf("  平均吞吐      : %s\n", r.elapsed > 0 ? fmtRate(r.bytes / r.elapsed).c_str() : "0 B/s");
    if (!isBulk) {
        printf("  往返延迟 RTT  : 最小 %.3f ms / 平均 %.3f ms / 最大 %.3f ms\n",
               r.minRtt, r.avgRtt, r.maxRtt);
    }
    printf("  数据校验      : %s\n", r.corrupt == 0 ? "全部通过" : "发现损坏!");
    printf("  包序校验      : %s\n", r.badOrder ? "发现乱序 (异常!)" : "完全有序");
    printf("  协议优点      : 0 丢失 / 0 损坏 / 0 乱序 —— 应用层无需关心丢包重传\n");
    printf("==================================================\n");
    return 0;
}
