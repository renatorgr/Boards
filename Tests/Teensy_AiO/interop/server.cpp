// server.cpp - the firmware's RFC 2217 code (Firmware/v4.5_AiO_WEB/zRfc2217.h) on a real TCP socket, for pyserial's
// client (interop/test.py). The "receiver" behind it sends back every byte it gets; each speed change is written to
// the log with the number of data bytes that came before it, so the test can see that the bytes sent before a speed
// change went out at the old speed. One connection, then it ends.
// Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
// Written 2026 by Claude (Anthropic) for renatorgr. The history of changes is in the README changelog and in the git log.
// Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
// SPDX-License-Identifier: GPL-3.0-or-later
#include "zRfc2217.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <vector>

static bool sendAll(int fd, const uint8_t* d, size_t n)
{
    while (n)
    {
        const ssize_t k = send(fd, d, n, MSG_NOSIGNAL);
        if (k <= 0) return false;
        d += k;
        n -= (size_t)k;
    }
    return true;
}

int main(int argc, char** argv)
{
    if (argc < 3) { fprintf(stderr, "usage: server <port file> <log file>\n"); return 2; }
    const int ls = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = 0;                                         // any free port: written to the port file
    if (bind(ls, (sockaddr*)&a, sizeof(a)) || listen(ls, 1)) { perror("listen"); return 2; }
    socklen_t al = sizeof(a);
    getsockname(ls, (sockaddr*)&a, &al);
    FILE* pf = fopen(argv[1], "w");
    fprintf(pf, "%d\n", ntohs(a.sin_port));
    fclose(pf);
    FILE* log = fopen(argv[2], "w");

    const int fd = accept(ls, nullptr, nullptr);
    if (fd < 0) { perror("accept"); return 2; }
    const int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    static Rfc2217 rfc;
    rfc.begin(true, 460800);
    uint32_t uartBaud = 460800;
    uint64_t dataBytes = 0;
    std::vector<uint8_t> pending;                           // from the network, not fed yet (after a speed change)
    uint8_t in[4096], out[4096], esc[8200];
    for (;;)
    {
        if (rfc.replyLen) { if (!sendAll(fd, rfc.reply, rfc.replyLen)) break; rfc.replyTaken(rfc.replyLen); }
        if (pending.empty())
        {
            const ssize_t n = recv(fd, in, sizeof(in), 0);
            if (n <= 0) break;
            pending.assign(in, in + n);
        }
        size_t outLen = 0;
        const size_t used = rfc.feed(pending.data(), pending.size(), out, &outLen);
        pending.erase(pending.begin(), pending.begin() + used);
        if (rfc.purgeTx) outLen = 0;                        // what came before a transmit purge is dropped, as the firmware does
        dataBytes += outLen;
        // the receiver sends back what it got, at the speed it got it
        size_t at = 0;
        while (at < outLen)
        {
            size_t el = 0;
            at += rfc.escape(out + at, outLen - at, esc, sizeof(esc), &el);
            if (!sendAll(fd, esc, el)) break;
        }
        if (rfc.baudWanted)
        {
            // the firmware sends what is in the UART at the old speed first; here it is already gone
            uartBaud = rfc.baudWanted;
            fprintf(log, "BAUD %u after %llu\n", (unsigned)uartBaud, (unsigned long long)dataBytes);
            fflush(log);
            rfc.speedSet(uartBaud);
        }
        if (rfc.purgeRx || rfc.purgeTx) { fprintf(log, "PURGE %d %d\n", rfc.purgeRx, rfc.purgeTx); rfc.purgeRx = rfc.purgeTx = false; }
    }
    fprintf(log, "END data %llu commands %u unknown %u lost %u rfc %d\n", (unsigned long long)dataBytes,
            (unsigned)rfc.commands, (unsigned)rfc.unknown, (unsigned)rfc.replyLost, rfc.rfcClient ? 1 : 0);
    fclose(log);
    close(fd);
    close(ls);
    return 0;
}
