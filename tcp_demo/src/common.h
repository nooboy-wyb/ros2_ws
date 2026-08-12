#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/socket.h>

constexpr uint32_t kMagic = 0x54435031;   // "TCP1"
constexpr size_t   kHeader = 12;          // magic(4) + seq(4) + size(4)

struct __attribute__((packed)) Header {
    uint32_t magic;
    uint32_t seq;
    uint32_t size;
};

inline std::string fmtBytes(double b) {
    char buf[64];
    const char* u[] = {"B", "KB", "MB", "GB", "TB"};
    int i = 0;
    while (b >= 1024.0 && i < 4) { b /= 1024.0; ++i; }
    snprintf(buf, sizeof buf, "%.2f %s", b, u[i]);
    return std::string(buf);
}

inline std::string fmtRate(double bps) { return fmtBytes(bps) + "/s"; }

inline bool recvAll(int fd, void* buf, size_t n) {
    char* p = static_cast<char*>(buf);
    while (n > 0) {
        ssize_t r = recv(fd, p, n, 0);
        if (r <= 0) return false;
        p += r; n -= size_t(r);
    }
    return true;
}

inline bool sendAll(int fd, const void* buf, size_t n) {
    const char* p = static_cast<const char*>(buf);
    while (n > 0) {
        ssize_t w = send(fd, p, n, 0);
        if (w <= 0) return false;
        p += w; n -= size_t(w);
    }
    return true;
}
