#include "common.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

static volatile std::sig_atomic_t g_stop = 0;
static void onSignal(int) { g_stop = 1; }

static std::string peerName(const sockaddr_in& a) {
    char ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &a.sin_addr, ip, sizeof ip);
    char buf[64];
    snprintf(buf, sizeof buf, "%s:%d", ip, ntohs(a.sin_port));
    return std::string(buf);
}

struct ConnStats {
    uint64_t packets = 0;
    uint64_t bytes   = 0;
    uint64_t corrupt = 0;
    bool     badOrder = false;
    uint32_t lastSeq  = 0;
    bool     first    = true;
};

static void handleClient(int fd, sockaddr_in addr) {
    auto t0 = std::chrono::steady_clock::now();
    ConnStats s;
    std::vector<uint8_t> payload;
    Header h;
    while (!g_stop) {
        if (!recvAll(fd, &h, kHeader)) break;
        if (h.magic != kMagic) { std::cerr << "[server] bad magic, 连接异常中断\n"; break; }
        payload.resize(h.size);
        if (!recvAll(fd, payload.data(), h.size)) break;

        uint8_t expect = uint8_t(h.seq % 251);
        for (auto b : payload) if (b != expect) { ++s.corrupt; break; }

        if (s.first) s.first = false;
        else if (h.seq != s.lastSeq + 1) s.badOrder = true;
        s.lastSeq = h.seq;
        s.packets++;
        s.bytes += h.size;

        if (!sendAll(fd, &h, kHeader)) break;
        if (!sendAll(fd, payload.data(), h.size)) break;
    }
    close(fd);
    double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    printf("\n---- 客户端 %s 连接关闭 ----\n", peerName(addr).c_str());
    printf("  连接时长 : %.3f s\n", dt);
    printf("  接收包数 : %llu\n", (unsigned long long)s.packets);
    printf("  接收字节 : %s\n", fmtBytes(double(s.bytes)).c_str());
    printf("  平均吞吐 : %s\n", dt > 0 ? fmtRate(double(s.bytes) / dt).c_str() : "0 B/s");
    printf("  数据校验 : %s\n", s.corrupt == 0 ? "全部通过 (TCP 校验和 + 重传保证)" : "发现损坏!");
    printf("  包序校验 : %s\n", s.badOrder ? "发现乱序 (异常!)" : "完全有序 (TCP 保证有序字节流)");
    fflush(stdout);
}

int main(int argc, char** argv) {
    int port = 9000;
    bool nodelay = false, quickack = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-p") && i + 1 < argc) port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-n")) nodelay = true;
        else if (!strcmp(argv[i], "-q")) quickack = true;
        else if (!strcmp(argv[i], "-h")) { printf("用法: tcp_server [-p 端口] [-n] [-q]\n"); return 0; }
    }
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) { perror("socket"); return 1; }
    int one = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(uint16_t(port));
    if (bind(lfd, (sockaddr*)&a, sizeof a) < 0) { perror("bind"); return 1; }
    if (listen(lfd, 8) < 0) { perror("listen"); return 1; }
    signal(SIGINT, onSignal);
    printf("TCP 回显服务器已启动  (Ctrl+C 退出)\n");
    printf("  监听地址 : 0.0.0.0:%d\n", port);
    printf("  协议特性 : TCP 传输层, 可靠 / 有序 / 面向字节流\n");
    printf("  说明     : 收到数据后原样回显, 并统计校验与吞吐\n");
    if (nodelay)  printf("  低延迟   : TCP_NODELAY 已开启 (发送不等待拼包, 消除 Nagle)\n");
    if (quickack) printf("  低延迟   : TCP_QUICKACK 已开启 (收到即 ACK, 消除延迟确认)\n");
    printf("\n");
    fflush(stdout);

    std::vector<std::thread> threads;
    while (!g_stop) {
        sockaddr_in c{};
        socklen_t l = sizeof c;
        int cfd = accept(lfd, (sockaddr*)&c, &l);
        if (cfd < 0) { if (g_stop) break; perror("accept"); continue; }
        if (nodelay) {
            int nd = 1;
            setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof nd);
        }
        if (quickack) {
            int qa = 1;
            setsockopt(cfd, IPPROTO_TCP, TCP_QUICKACK, &qa, sizeof qa);
        }
        threads.emplace_back(handleClient, cfd, c);
    }
    close(lfd);
    for (auto& t : threads) if (t.joinable()) t.join();
    printf("服务器已退出\n");
    return 0;
}
