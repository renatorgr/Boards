/* zRxPass.ino - the receiver bridge: u-center on a PC talks straight to the GPS receiver over the network.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zRxPass.ino
// To install new firmware in the receiver (u-blox X20P / F9P, a UM982) without opening the box: a u-blox
// receiver takes new firmware only on its UART1, the port wired to the Teensy (an X20P's own USB cannot do it).
// Started from the web page (GPS tab, POST /api/rxpass act=start), parked and with autosteer off. While it is on
// it takes the loop over, as the firmware update does: the steering is off (steerSafeOff, zWeb.ino) and nothing
// else uses the receiver's port (no GPS to the program, no corrections, no questions to the receiver). The network
// stack and the web page go on: its Stop button, the Messages tab.
// The PC connects by TCP to one of two ports:
//   2217, RFC 2217 (zRfc2217.h): for a "COM port over the network" program on the PC. The speed changes of the PC
//         program reach the Teensy's UART, as u-blox's firmware update needs (460800 -> 9600 for the receiver's
//         safeboot -> 460800 for the image).
//   2218, plain TCP: for a program that connects by itself (u-center 2's "TCP connection"); the speed is the page's.
// One PC at a time. It ends with the page's Stop, or after RXPASS_IDLE_MS with nothing from the PC: the Teensy then
// restarts, so everything starts clean (the receiver check finds the receiver's speed again, and sets it up when the
// new firmware came back with the factory settings: zRxCheck.ino).
// A cut in the middle (power, cable, the PC) does not harm the receiver: a u-blox receiver switches to a new image
// only once it is whole and checked, and its safeboot is in ROM, so it waits for another try through this bridge.

#include "zRfc2217.h"

#define RXPASS_PORT_RFC2217 2217
#define RXPASS_PORT_RAW     2218
#define RXPASS_IDLE_MS      (15UL * 60UL * 1000UL)   // nothing from the PC for this long: the bridge ends (restart)
#define RXPASS_TX_QUEUE     256      // bytes at most waiting in the UART for the receiver: a speed change waits for
                                     // them to go out at the old speed (at 9600 baud 0.27 s), without holding the loop
#define RXPASS_SPEED_WAIT   1500     // ms a speed change waits for them at most
#define RXPASS_TRAIN_GAP_US 3000     // silence after a u-blox training sequence (0x55 0x55), once it is on the wire: the
                                     // receiver wants 2 ms before the next message. Over the network the PC's pause can
                                     // be lost (both come in one packet), so the bridge makes it again
#define RXPASS_TRACE_MS     3500     // after a speed change asked by the PC: the bytes both ways go to the Messages
#define RXPASS_TRACE_LINES  6        // lines at most each way in that time
#define RXPASS_UBX_LINES    16       // UBX messages (and purges) at most in the Messages for each exchange, then counted
#define RXPASS_UBX_QUIET_MS 2000     // the PC's bytes after this long with nothing from it start a new exchange
#define RXPASS_UBX_MAX_LEN  8192     // a longer "length" is no UBX message (a B5 62 in other bytes): looked for again
#define RXPASS_STEP         21       // loopStep (stepName, zSafety.ino)

static struct
{
    bool     on;
    uint8_t  port;                   // RXCK_GPS (Serial7) or RXCK_GPS2 (Serial2, the second F9P)
    TeensySerial* ser;
    uint32_t baud;                   // the UART's speed now
    uint32_t rawBaud;                // the speed for a plain TCP connection (chosen on the page)
    fnet_socket_t lsRfc, lsRaw;      // the two listening sockets
    EthernetClient cl;
    bool     connected;
    bool     telnet;                 // the connection is on 2217 (RFC 2217)
    char     peer[16];               // the PC's address
    uint32_t startMs, lastPcMs, connMs;
    uint32_t toRx, toPc;             // bytes to the receiver, to the PC, since the start
    uint32_t conns, refused;         // connections taken, second PCs turned away
    uint32_t speeds;                 // speed changes asked by the PC
    uint32_t pendBaud;               // a speed waiting for the bytes before it to leave at the old speed (0: none)
    uint32_t pendLeft;               // plain TCP: the PC's bytes that came before the page's change, still to go
    uint32_t nextBaud, nextLeft;     // plain TCP: a speed asked while pendBaud still waited (0: none), and the PC's
                                     // bytes between the two: it waits for them once pendBaud is in place
    uint32_t pendMs;                 // since when it waits for the UART to empty
    bool     pendRfc;                // the PC asked it (RFC 2217): the answer goes once it is applied
    int      txCap;                  // the UART's room for bytes to the receiver when it is empty
    uint8_t  in[512];                // from the PC, not fed yet (what follows a speed change waits here)
    uint16_t inLen, inPos;
    uint8_t  pcOut[512];             // the receiver's bytes the socket did not take yet (they go first next time)
    uint16_t pcOutLen;
    uint32_t trainAt, trainUs;       // a training sequence went: nothing more to the receiver for trainUs from trainAt
    uint8_t  rest[RXPASS_TX_QUEUE];  // the PC's bytes that came right after it (they go once the pause is over)
    uint16_t restLen;
    uint8_t  tail55;                 // 0x55 bytes that ended what went to the receiver last (a training sequence split
                                     // between two packets)
    bool     trOn;                   // the bytes after a speed change go to the Messages (RXPASS_TRACE_MS)
    uint32_t trAt;                   // when that speed change was applied
    uint8_t  trToLines, trFromLines; // lines written each way
    uint32_t trToN, trFromN;         // bytes each way since the change
    uint8_t  trFrom[12];             // the receiver's bytes of the answer being gathered (the first 12)
    uint8_t  trFromLen;
    uint32_t trFromAt, trFromLast, trFromCount;   // its first byte, its last byte (ms), its length
    uint32_t ubxAt;                  // when this exchange began (the PC connected, or spoke after RXPASS_UBX_QUIET_MS)
    uint8_t  ubxLines;               // its lines written
    uint32_t ubxTo, ubxFrom, ubxBad, ubxDropped, ubxHidden;   // its UBX messages: to the receiver, back, bad checksum,
                                                              // the receiver's thrown away, not written
} rxp;
static Rfc2217 rxpRfc;

// A UBX message being read in one direction (B5 62, class, id, length, payload, checksum A and B)
struct RxPassUbx
{
    uint8_t  st;                     // 0: looking for B5, 1: 62, 2 class, 3 id, 4-5 length, 6 payload, 7-8 checksum
    uint8_t  cls, id, ckA, ckB, gotA;
    uint8_t  p[4];                   // the payload's first bytes
    uint16_t len, got;
};
static RxPassUbx rxpUbx[2];          // [0] the PC's bytes to the receiver, [1] the receiver's (the functions take the
                                     // index: the IDE's prototypes come before this type)

bool rxPassOn() { return rxp.on; }

// A listening socket, as the web page's (zWeb.ino webListenStart: FNET's own, not NativeEthernet's EthernetServer)
FLASHMEM static fnet_socket_t rxPassListen(uint16_t port)
{
    fnet_socket_t s = fnet_socket(AF_INET, SOCK_STREAM, 0);
    if (s == FNET_NULL) return FNET_NULL;
    struct fnet_sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = FNET_HTONS(port);
    a.sin_addr.s_addr = INADDR_ANY;
    const fnet_uint32_t bufSize = NET_SOCKET_SIZE;
    const fnet_int32_t  noDelay = 1;
    struct fnet_linger linger;
    linger.l_onoff = FNET_TRUE;
    linger.l_linger = 2;
    if (fnet_socket_bind(s, (struct fnet_sockaddr*)&a, sizeof(a)) == FNET_ERR ||
        fnet_socket_setopt(s, SOL_SOCKET, SO_RCVBUF, &bufSize, sizeof(bufSize)) == FNET_ERR ||
        fnet_socket_setopt(s, SOL_SOCKET, SO_SNDBUF, &bufSize, sizeof(bufSize)) == FNET_ERR ||
        fnet_socket_setopt(s, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay)) == FNET_ERR ||
        fnet_socket_setopt(s, SOL_SOCKET, SO_LINGER, &linger, sizeof(linger)) == FNET_ERR ||
        fnet_socket_listen(s, 1) == FNET_ERR)
    {
        fnet_socket_close(s);
        return FNET_NULL;
    }
    return s;
}

// A speed change waits: the bytes before it go out at the old speed first (a u-blox update sends its last command at
// 460800 and the next ones at 9600). rxPassPump applies it once they have left the UART; until then it takes nothing
// more from the PC (the loop goes on: the web page, the receiver's bytes to the PC).
static void rxPassWait(uint32_t b, bool fromPc, uint32_t left)
{
    rxp.pendBaud = b;
    rxp.pendRfc = fromPc;
    rxp.pendLeft = left;
    rxp.pendMs = millis();
}

static void rxPassTraceEnd();                             // (below, with the rest of the trace)

FLASHMEM static void rxPassApply()
{
    const uint32_t b = rxp.pendBaud;
    if (rxp.trOn) rxPassTraceEnd();                       // the trace of the speed before: its count, at that speed
    rxp.tail55 = 0;                                       // (a training sequence is all at one speed)
    rxpUbx[0].st = rxpUbx[1].st = 0;                      // (no message is cut by a speed change)
    rxp.ser->flush();                                     // the last byte out of the UART (one byte's time: it is empty)
    rxp.ser->begin(b);
    if (rxp.port == RXCK_GPS) rxGpsBaud = b;
    rxp.baud = b;
    rxp.pendBaud = 0;
    if (rxp.pendRfc)
    {
        rxpRfc.speedSet(b);                               // the answer to the PC, with the speed now in use
        rxp.speeds++;
        StatusLog.line("[web] receiver bridge: the PC set %lu baud", (unsigned long)b);
        rxp.trOn = true;                                  // what follows goes to the Messages for a while
        rxp.trAt = millis();
        rxp.trToLines = rxp.trFromLines = 0;
        rxp.trToN = rxp.trFromN = 0;
        rxp.trFromLen = 0;
        rxp.trFromCount = 0;
    }
    rxp.pendRfc = false;
    if (rxp.nextBaud)                                     // the speed asked after it: now waits for the bytes between
    {
        const uint32_t nb = rxp.nextBaud;
        rxp.nextBaud = 0;
        rxPassWait(nb, false, rxp.nextLeft);
    }
}

// The bytes after a speed change the PC asked, in the Messages: what the receiver heard and what it answered, so a
// failed update says why (no answer at all, an answer at another speed, ...). A few lines each way, then a count.
FLASHMEM static void rxPassHex(char* out, size_t cap, const uint8_t* b, size_t n)
{
    size_t o = 0;
    out[0] = '\0';
    for (size_t k = 0; k < n && o + 4 < cap; k++) o += (size_t)snprintf(out + o, cap - o, k ? " %02X" : "%02X", b[k]);
}

FLASHMEM static void rxPassTraceTo(const uint8_t* b, size_t n, bool pause)
{
    rxp.trToN += (uint32_t)n;
    if (rxp.trToLines >= RXPASS_TRACE_LINES) return;
    rxp.trToLines++;
    char hex[12 * 3 + 1];
    rxPassHex(hex, sizeof(hex), b, n < 12 ? n : 12);
    StatusLog.line("[web] receiver bridge, %lu baud +%lu ms: to the receiver %u bytes %s%s%s", (unsigned long)rxp.baud,
                   (unsigned long)(millis() - rxp.trAt), (unsigned)n, hex, n > 12 ? " ..." : "", pause ? ", then a pause" : "");
}

FLASHMEM static void rxPassTraceFromEnd()
{
    if (!rxp.trFromCount) return;
    if (rxp.trFromLines < RXPASS_TRACE_LINES)
    {
        rxp.trFromLines++;
        char hex[12 * 3 + 1];
        rxPassHex(hex, sizeof(hex), rxp.trFrom, rxp.trFromLen);
        StatusLog.line("[web] receiver bridge, %lu baud +%lu ms: from the receiver %lu bytes %s%s", (unsigned long)rxp.baud,
                       (unsigned long)(rxp.trFromAt - rxp.trAt), (unsigned long)rxp.trFromCount, hex, rxp.trFromCount > 12 ? " ..." : "");
    }
    rxp.trFromCount = 0;
    rxp.trFromLen = 0;
}

// the receiver's bytes come a few at a time: one line for each answer (bytes with no pause of more than 5 ms)
FLASHMEM static void rxPassTraceFrom(const uint8_t* b, size_t n)
{
    const uint32_t now = millis();
    if (rxp.trFromCount && now - rxp.trFromLast > 5) rxPassTraceFromEnd();
    if (!rxp.trFromCount) rxp.trFromAt = now;
    for (size_t k = 0; k < n && rxp.trFromLen < sizeof(rxp.trFrom); k++) rxp.trFrom[rxp.trFromLen++] = b[k];
    rxp.trFromCount += (uint32_t)n;
    rxp.trFromN += (uint32_t)n;
    rxp.trFromLast = now;
}

// the end of the trace (its time is up, or the PC changes the speed again): the answer being gathered, then the count
FLASHMEM static void rxPassTraceEnd()
{
    rxPassTraceFromEnd();
    rxp.trOn = false;
    const int waiting = rxp.ser ? rxp.ser->available() : 0;   // its bytes the PC had no room for yet (they still go)
    char more[64] = "";
    if (waiting > 0) snprintf(more, sizeof(more), " (%d more in the UART, waiting for the PC)", waiting);
    StatusLog.line("[web] receiver bridge, %lu baud: %lu bytes to the receiver and %lu back in the %lu ms after the change%s%s",
                   (unsigned long)rxp.baud, (unsigned long)rxp.trToN, (unsigned long)rxp.trFromN, (unsigned long)(millis() - rxp.trAt),
                   more, (rxp.trFromN || waiting > 0) ? "" : " (the receiver said nothing)");
}

// the receiver's bytes thrown away (a new PC starts with its newest bytes; the PC emptied its receive buffer): in the
// trace too, so an answer is never missing from it
FLASHMEM static void rxPassDropFromReceiver()
{
    uint8_t d[64];
    for (int k = 0; k < 4096; )                           // (a cap: the UART buffers 2 KB, GPSrxbuffer)
    {
        int m = 0;
        while (m < (int)sizeof(d) && rxp.ser->available() > 0) d[m++] = (uint8_t)rxp.ser->read();
        if (!m) break;
        if (rxp.trOn) rxPassTraceFrom(d, (size_t)m);
        rxPassUbxScan(1, d, (size_t)m, 2);
        k += m;
    }
}

FLASHMEM static void rxPassTraceTick()
{
    const uint32_t now = millis();
    if (rxp.trFromCount && now - rxp.trFromLast > 5) rxPassTraceFromEnd();
    if (now - rxp.trAt >= RXPASS_TRACE_MS) rxPassTraceEnd();
}

// a transmit purge from the PC dropped bytes it had sent before it (they never reach the receiver)
FLASHMEM static void rxPassPurged(size_t n)
{
    StatusLog.line("[web] receiver bridge: the PC emptied its transmit buffer: %u of its bytes not sent to the receiver", (unsigned)n);
}

// Every UBX message through the bridge, in the Messages: which ones the PC sent and which ones the receiver answered
// (an update that stops says where: a question with no answer, a NAK, a bad checksum). A UBX message is binary, so the
// receiver's NMEA is not in it. RXPASS_UBX_LINES lines for each exchange (one run of u-center's update program), then
// only counted.
FLASHMEM static void rxPassUbxCount()
{
    if (!rxp.ubxTo && !rxp.ubxFrom && !rxp.ubxDropped) return;
    char dropped[48] = "";
    if (rxp.ubxDropped) snprintf(dropped, sizeof(dropped), ", %lu of the receiver's thrown away", (unsigned long)rxp.ubxDropped);
    StatusLog.line("[web] receiver bridge: UBX messages in that exchange: %lu to the receiver, %lu back%s%s%s",
                   (unsigned long)rxp.ubxTo, (unsigned long)rxp.ubxFrom, dropped, rxp.ubxBad ? ", some with a bad checksum" : "",
                   rxp.ubxHidden ? " (not all of them written above)" : "");
}

FLASHMEM static void rxPassUbxNew()                       // a new exchange: the count of the one before
{
    rxPassUbxCount();
    rxp.ubxAt = millis();
    rxp.ubxLines = 0;
    rxp.ubxTo = rxp.ubxFrom = rxp.ubxBad = rxp.ubxDropped = rxp.ubxHidden = 0;
}

// a line of this exchange (false: its lines are used up)
FLASHMEM static bool rxPassUbxLine()
{
    if (rxp.ubxLines >= RXPASS_UBX_LINES) { rxp.ubxHidden++; return false; }
    rxp.ubxLines++;
    return true;
}

// what: 0 the PC's message to the receiver, 1 the receiver's to the PC, 2 the receiver's thrown away (no PC, or the PC
// emptied its receive buffer)
FLASHMEM static void rxPassUbxSeen(uint8_t dir, uint8_t what, bool ok)
{
    const RxPassUbx& u = rxpUbx[dir];
    if (what == 0) rxp.ubxTo++; else if (what == 1) rxp.ubxFrom++; else rxp.ubxDropped++;
    if (!ok) rxp.ubxBad++;
    if (!rxPassUbxLine()) return;
    static const char* const who[3] = { "PC to the receiver", "the receiver to the PC", "the receiver, thrown away" };
    char hex[4 * 3 + 1], pay[24] = "";
    rxPassHex(hex, sizeof(hex), u.p, u.len < 4 ? u.len : 4);
    if (u.len) snprintf(pay, sizeof(pay), ": %s%s", hex, u.len > 4 ? " ..." : "");
    StatusLog.line("[web] receiver bridge +%lu ms: %s UBX %02X %02X, %u bytes%s%s", (unsigned long)(millis() - rxp.ubxAt),
                   who[what], u.cls, u.id, (unsigned)u.len, pay, ok ? "" : ", BAD CHECKSUM");
}

FLASHMEM static void rxPassUbxScan(uint8_t dir, const uint8_t* b, size_t n, uint8_t what)
{
    RxPassUbx& u = rxpUbx[dir];
    for (size_t k = 0; k < n; k++)
    {
        const uint8_t c = b[k];
        switch (u.st)
        {
            case 0: if (c == 0xB5) u.st = 1; break;
            case 1: u.st = c == 0x62 ? 2 : (c == 0xB5 ? 1 : 0); break;
            case 2: u.cls = c; u.ckA = c; u.ckB = c; u.st = 3; break;
            case 3: u.id = c; u.ckA += c; u.ckB += u.ckA; u.st = 4; break;
            case 4: u.len = c; u.ckA += c; u.ckB += u.ckA; u.st = 5; break;
            case 5:
                u.len |= (uint16_t)(c << 8); u.ckA += c; u.ckB += u.ckA; u.got = 0;
                u.st = u.len > RXPASS_UBX_MAX_LEN ? 0 : (u.len ? 6 : 7);
                break;
            case 6:
                if (u.got < sizeof(u.p)) u.p[u.got] = c;
                u.got++; u.ckA += c; u.ckB += u.ckA;
                if (u.got >= u.len) u.st = 7;
                break;
            case 7: u.gotA = c; u.st = 8; break;
            default: rxPassUbxSeen(dir, what, u.gotA == u.ckA && c == u.ckB); u.st = 0; break;
        }
    }
}

// a purge from the PC (RFC 2217), in the exchange's lines
FLASHMEM static void rxPassPurgeNote(bool rx, bool tx)
{
    if (!rxPassUbxLine()) return;
    StatusLog.line("[web] receiver bridge +%lu ms: the PC emptied its %s buffer%s", (unsigned long)(millis() - rxp.ubxAt),
                   rx && tx ? "receive and transmit" : rx ? "receive" : "transmit", rx ? " (the receiver's bytes waiting here go too)" : "");
}

// The end of a u-blox training sequence in b[0 .. n): a run of two or more 0x55 (counting the carry, the 0x55 that
// ended the bytes before: one packet may end in the middle of it), followed by another byte or ending the piece.
// Returns the bytes up to its end (0: none). (A false one in a firmware image costs a pause of a few ms.)
FLASHMEM static size_t rxPassTrainEnd(const uint8_t* b, size_t n, uint8_t carry)
{
    size_t k = 0;
    while (k < n)
    {
        if (b[k] != 0x55) { k++; continue; }
        size_t e = k;
        while (e < n && b[e] == 0x55) e++;
        if (e - k + (k == 0 ? carry : 0) >= 2) return e;
        k = e;
    }
    return 0;
}

// The PC's bytes to the receiver. After a training sequence the next ones wait: its bytes and those queued before
// them leave the UART (4 in its FIFO, 1 being sent), then RXPASS_TRAIN_GAP_US of silence. (In the flash, as the
// trace: the steering is off while the bridge runs, and RAM1 code is counted in 32 KB blocks.)
FLASHMEM static void rxPassToReceiver(const uint8_t* out, size_t n)
{
    const size_t cut = rxPassTrainEnd(out, n, rxp.tail55);
    const size_t now = cut ? cut : n;
    rxp.ser->write(out, now);
    rxp.toRx += (uint32_t)now;
    rxPassUbxScan(0, out, now, 0);
    size_t t = 0;                                         // the 0x55 that end these bytes
    while (t < now && out[now - 1 - t] == 0x55) t++;
    rxp.tail55 = t == now ? (uint8_t)(rxp.tail55 + t > 2 ? 2 : rxp.tail55 + t) : (uint8_t)(t > 2 ? 2 : t);
    if (rxp.trOn) rxPassTraceTo(out, now, cut != 0);
    if (!cut) return;
    rxp.restLen = (uint16_t)(n - cut);
    memcpy(rxp.rest, out + cut, rxp.restLen);
    const uint32_t queued = (uint32_t)(rxp.txCap - rxp.ser->availableForWrite());
    rxp.trainUs = (uint32_t)((uint64_t)(queued + 5) * 10000000ULL / rxp.baud) + RXPASS_TRAIN_GAP_US;
    rxp.trainAt = micros();
}

FLASHMEM static void rxPassCloseClient(const char* why)
{
    if (!rxp.connected) return;
    rxp.cl.stop();
    rxp.connected = false;
    rxp.inLen = rxp.inPos = 0;
    rxp.pcOutLen = 0;
    rxp.restLen = 0;                                      // (what waited behind a training sequence goes with the PC)
    rxp.pendLeft = 0;                                     // a speed waiting is still applied once the UART is empty: the
    rxp.nextLeft = 0;                                     // receiver may be switching to it (the PC's answer: none, it went)
    rxp.pendRfc = false;
    rxp.lastPcMs = millis();                              // the idle time counts again from here
    StatusLog.line("[web] receiver bridge: the PC went (%s); %lu bytes to the receiver, %lu back%s",
                   why, (unsigned long)rxp.toRx, (unsigned long)rxp.toPc, rxpRfc.replyLost ? "; RFC 2217 answers lost" : "");
    rxPassUbxNew();                                       // its UBX count
}

// A PC waiting on one of the two ports. Returns true when one was there (taken, or turned away).
FLASHMEM static bool rxPassAccept(fnet_socket_t ls, bool telnet)
{
    if (ls == FNET_NULL) return false;
    struct fnet_sockaddr from;
    memset(&from, 0, sizeof(from));
    fnet_size_t fromLen = sizeof(from);                   // must be set (zWeb.ino, webListen; CLAUDE.md, gotcha 11)
    fnet_socket_t s = fnet_socket_accept(ls, &from, &fromLen);
    if (s == FNET_NULL) return false;
    if (rxp.connected)                                    // one PC at a time
    {
        fnet_socket_close(s);
        rxp.refused++;
        StatusLog.line("[web] receiver bridge: a second PC turned away (one at a time)");
        return true;
    }
    int8_t slot = -1;                                     // a place in NativeEthernet's table, as webAccept
    for (uint8_t i = 0; i < MAX_SOCK_NUM; i++) if (Ethernet.socket_ptr[i] == nullptr) { slot = i; break; }
    if (slot < 0) { fnet_socket_close(s); return true; }
    Ethernet.socket_ptr[slot] = s;
    rxp.cl = EthernetClient(slot);
    rxp.connected = true;
    rxp.telnet = telnet;
    rxp.conns++;
    rxp.connMs = rxp.lastPcMs = millis();
    rxp.inLen = rxp.inPos = 0;
    rxp.pcOutLen = 0;
    rxp.restLen = 0;                                      // (a pause still running goes on: its training is on the wire)
    rxp.tail55 = 0;
    rxpUbx[0].st = rxpUbx[1].st = 0;
    rxPassUbxNew();                                       // its first exchange
    const uint8_t* ip = (const uint8_t*)&((struct fnet_sockaddr_in*)&from)->sin_addr.s_addr;
    snprintf(rxp.peer, sizeof(rxp.peer), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    rxp.nextBaud = 0;                                     // (rawBaud is the last speed asked: set below for plain TCP)
    const uint32_t next = rxp.pendBaud ? rxp.pendBaud : rxp.baud;   // (a speed still waiting from the PC before)
    if (!telnet && next != rxp.rawBaud) rxPassWait(rxp.rawBaud, false, 0);   // plain TCP: the page's speed
    rxpRfc.begin(telnet, next);                           // RFC 2217: the PC sets its own
    rxPassDropFromReceiver();                             // the PC starts with the receiver's newest bytes
    StatusLog.line("[web] receiver bridge: PC %s connected (%s, %lu baud)", rxp.peer,
                   telnet ? "COM port program, RFC 2217" : "plain TCP", (unsigned long)(telnet ? rxp.baud : rxp.rawBaud));
    return true;
}

// The bytes both ways, as much as the PC and the UART take in one pass
FLASHMEM static void rxPassPump()
{
    if (rxp.trOn) rxPassTraceTick();
    // the receiver's bytes to the PC (with no PC they are dropped: the UART's buffer must not fill). A write never asks
    // for more than the socket takes (NativeEthernet's socketSend waits in a loop for the room: the loop would stop)
    int avail = rxp.ser->available();
    if (avail > 0 && !rxp.connected)
    {
        uint8_t d[64];
        for (int k = 0; k < avail && k < 512; )
        {
            int m = 0;
            while (m < (int)sizeof(d) && k < avail && k < 512) { d[m++] = (uint8_t)rxp.ser->read(); k++; }
            if (rxp.trOn) rxPassTraceFrom(d, (size_t)m);     // (an answer after the PC went still counts)
            rxPassUbxScan(1, d, (size_t)m, 2);
        }
        avail = 0;
    }
    int room = rxp.connected ? rxp.cl.availableForWrite() : 0;
    if (rxp.pcOutLen && room > 0)                         // what the socket did not take last time, first
    {
        const size_t w = rxp.cl.write(rxp.pcOut, rxp.pcOutLen < room ? rxp.pcOutLen : (uint16_t)room);
        memmove(rxp.pcOut, rxp.pcOut + w, rxp.pcOutLen - w);
        rxp.pcOutLen -= (uint16_t)w;
        room -= (int)w;
    }
    if (rxp.connected && !rxp.pcOutLen && rxpRfc.replyLen && room >= (int)rxpRfc.replyLen)   // the answers, whole
    {
        const size_t w = rxp.cl.write(rxpRfc.reply, rxpRfc.replyLen);
        rxpRfc.replyTaken((uint16_t)w);
        room -= (int)w;
    }
    // (not while an answer waits for room: the receiver's bytes took all of it at every pass, and the answer, asked for
    // whole, never went)
    if (avail > 0 && room > 0 && !rxp.pcOutLen && !(rxp.connected && rxpRfc.replyLen))
    {
        uint8_t raw[256], esc[512];
        int n = avail < (int)sizeof(raw) ? avail : (int)sizeof(raw);
        const int fit = rxp.telnet ? room / 2 : room;     // a 0xFF goes as two in RFC 2217
        if (n > fit) n = fit;
        if (n > 0)
        {
            for (int k = 0; k < n; k++) raw[k] = (uint8_t)rxp.ser->read();
            if (rxp.trOn) rxPassTraceFrom(raw, (size_t)n);
            rxPassUbxScan(1, raw, (size_t)n, 1);
            size_t el = 0;
            rxpRfc.escape(raw, (size_t)n, esc, sizeof(esc), &el);
            const size_t w = rxp.cl.write(esc, el);
            if (w < el) { memcpy(rxp.pcOut, esc + w, el - w); rxp.pcOutLen = (uint16_t)(el - w); }   // kept for next time
            rxp.toPc += (uint32_t)n;
        }
    }
    // a speed change waiting: applied once the bytes before it have left the UART (those behind a training sequence
    // too); nothing more from the PC until then
    if (rxp.pendBaud && !rxp.pendLeft && !rxp.restLen)
    {
        if (rxp.ser->availableForWrite() < rxp.txCap && millis() - rxp.pendMs < RXPASS_SPEED_WAIT) return;
        rxPassApply();
    }
    if (rxp.trainUs)                                      // after a training sequence: its pause, then what came behind it
    {
        if (micros() - rxp.trainAt < rxp.trainUs) return;
        rxp.trainUs = 0;
        if (rxp.restLen)
        {
            uint8_t r[RXPASS_TX_QUEUE];
            const size_t n = rxp.restLen;
            memcpy(r, rxp.rest, n);
            rxp.restLen = 0;
            rxPassToReceiver(r, n);                       // (a training sequence may be in it too)
            if (rxp.trainUs) return;
        }
    }
    if (!rxp.connected) return;

    // the PC's bytes to the receiver: Telnet commands answered, a speed change applied in its place in the stream
    if (rxp.inPos >= rxp.inLen)
    {
        const int k = rxp.cl.available();
        if (k > 0)
        {
            const int r = rxp.cl.read(rxp.in, k < (int)sizeof(rxp.in) ? k : (int)sizeof(rxp.in));
            rxp.inLen = r > 0 ? (uint16_t)r : 0;
            rxp.inPos = 0;
            if (r > 0)
            {
                if (millis() - rxp.lastPcMs >= RXPASS_UBX_QUIET_MS) rxPassUbxNew();   // (a new run of the PC program)
                rxp.lastPcMs = millis();
            }
        }
    }
    const int queued = rxp.txCap - rxp.ser->availableForWrite();
    int take = RXPASS_TX_QUEUE - queued;                  // RXPASS_TX_QUEUE bytes at most waiting in the UART
    if (rxp.pendBaud && take > (int)rxp.pendLeft) take = (int)rxp.pendLeft;   // plain TCP: what came before the change
    if (rxp.inPos < rxp.inLen && take > 0)
    {
        if (take > rxp.inLen - rxp.inPos) take = rxp.inLen - rxp.inPos;
        uint8_t out[RXPASS_TX_QUEUE];
        size_t outLen = 0;
        const size_t used = rxpRfc.feed(rxp.in + rxp.inPos, (size_t)take, out, &outLen);
        rxp.inPos += (uint16_t)used;
        if (rxp.pendBaud)
        {
            rxp.pendLeft -= used < rxp.pendLeft ? (uint32_t)used : rxp.pendLeft;
            if (!rxp.pendLeft) rxp.pendMs = millis();     // all in the UART: the wait for it to empty starts
        }
        if (rxpRfc.purgeRx || rxpRfc.purgeTx) rxPassPurgeNote(rxpRfc.purgeRx, rxpRfc.purgeTx);
        if (rxpRfc.purgeTx)                               // the PC emptied its transmit buffer: what came before the
        {                                                 // purge is dropped (what is in the UART already, 256 bytes at
            if (outLen) rxPassPurged(outLen);             // most, goes out anyway)
            outLen = 0;
            rxpRfc.purgeTx = false;
        }
        if (outLen) rxPassToReceiver(out, outLen);
        if (rxpRfc.baudWanted && !rxp.pendBaud) rxPassWait(rxpRfc.baudWanted, true, 0);   // feed() takes nothing more until then
        if (rxpRfc.purgeRx) { rxPassDropFromReceiver(); rxp.pcOutLen = 0; rxpRfc.purgeRx = false; }
    }
}

// Starts the bridge on port (RXCK_GPS or RXCK_GPS2) with rawBaud for a plain TCP connection. The caller has checked
// that autosteer is off and the tractor parked, and switched the steering off (apiRxPassPost, zWeb.ino). Returns an
// error text, or nullptr.
FLASHMEM const char* rxPassStart(uint8_t port, uint32_t rawBaud)
{
    if (rxp.on) return "the bridge is on already";
    if (!Ethernet_running) return "no network";
    rxp.lsRfc = rxPassListen(RXPASS_PORT_RFC2217);
    rxp.lsRaw = rxPassListen(RXPASS_PORT_RAW);
    if (rxp.lsRfc == FNET_NULL || rxp.lsRaw == FNET_NULL)
    {
        if (rxp.lsRfc != FNET_NULL) fnet_socket_close(rxp.lsRfc);
        if (rxp.lsRaw != FNET_NULL) fnet_socket_close(rxp.lsRaw);
        rxp.lsRfc = rxp.lsRaw = FNET_NULL;
        return "the network ports 2217 and 2218 could not be opened";
    }
    rxp.port = port;
    rxp.ser = port == RXCK_GPS2 ? (TeensySerial*)&Serial2 : SerialGPS;
    rxp.rawBaud = rawBaud;
    rxp.ser->flush();
    rxp.txCap = rxp.ser->availableForWrite();             // empty now: its whole room
    rxp.ser->begin(rawBaud);                              // (460800 by default: the speed it already had)
    if (port == RXCK_GPS) rxGpsBaud = rawBaud;
    rxp.baud = rawBaud;
    rxp.connected = false;
    rxp.peer[0] = '\0';
    rxp.startMs = rxp.lastPcMs = millis();
    rxp.toRx = rxp.toPc = rxp.conns = rxp.refused = rxp.speeds = 0;
    rxp.inLen = rxp.inPos = 0;
    rxp.pcOutLen = 0;
    rxp.pendBaud = rxp.pendLeft = rxp.nextBaud = rxp.nextLeft = 0;
    rxp.pendRfc = false;
    rxp.restLen = 0;
    rxp.trainUs = 0;
    rxp.tail55 = 0;
    rxp.trOn = false;
    rxpUbx[0].st = rxpUbx[1].st = 0;
    rxPassUbxNew();
    while (rxp.ser->available()) rxp.ser->read();
    rxp.on = true;
    StatusLog.line("[web] receiver bridge ON, %s port at %lu baud: steering off, no GPS to the program. u-center: port %u (TCP) or %u (RFC 2217)",
                   port == RXCK_GPS2 ? "GPS2" : "GPS", (unsigned long)rawBaud, RXPASS_PORT_RAW, RXPASS_PORT_RFC2217);
    return nullptr;
}

// The page's speed for a plain TCP connection, while the bridge is on (unless a COM port program has the port: then
// for the next plain connection), or ubxfwupdate's (zWeb.ino apiSetPortConfig). The PC's bytes that came before it go
// out at the old speed first. One asked while the speed before still waits for its bytes comes after it, in order,
// once the bytes between the two have left too (nothing blocks the loop meanwhile); a third one then is refused (false).
FLASHMEM bool rxPassRawBaud(uint32_t b)
{
    const bool plainNow = rxp.on && !(rxp.connected && rxp.telnet);
    const int sock = rxp.connected ? rxp.cl.available() : 0;
    const uint32_t waiting = rxp.connected ? (uint32_t)(rxp.inLen - rxp.inPos) + (uint32_t)(sock > 0 ? sock : 0) : 0;
    if (plainNow && rxp.pendBaud && !rxp.pendRfc)
    {
        if (rxp.nextBaud == b) return true;               // (asked again, an answer lost: queued already)
        if (rxp.nextBaud)
        {
            StatusLog.line("[web] receiver bridge: %lu baud refused, %lu and %lu baud asked before still wait for the PC's bytes",
                           (unsigned long)b, (unsigned long)rxp.pendBaud, (unsigned long)rxp.nextBaud);
            return false;
        }
        rxp.rawBaud = b;
        if (b == rxp.pendBaud) return true;               // (on its way already)
        rxp.nextBaud = b;
        rxp.nextLeft = waiting > rxp.pendLeft ? waiting - rxp.pendLeft : 0;
        StatusLog.line("[web] receiver bridge: plain TCP speed %lu baud, after %lu baud", (unsigned long)b, (unsigned long)rxp.pendBaud);
        return true;
    }
    rxp.rawBaud = b;
    StatusLog.line("[web] receiver bridge: plain TCP speed %lu baud", (unsigned long)b);
    if (!plainNow || (rxp.baud == b && !rxp.pendBaud)) return true;
    rxPassWait(b, false, waiting);
    return true;
}

// May the device at ip change the bridge's speed? Only the PC on the bridge while one is connected (another device on
// the network would break its update); anyone on the network before that, as the page.
FLASHMEM bool rxPassIsPc(const uint8_t* ip)
{
    if (!rxp.connected) return true;
    char a[16];
    snprintf(a, sizeof(a), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    return !strcmp(a, rxp.peer);
}

// The end: the Teensy restarts, so every part starts clean (the receiver's speed and settings checked again)
FLASHMEM void rxPassEnd(const char* why)
{
    StatusLog.line("[web] receiver bridge OFF (%s): %lu bytes to the receiver, %lu back; restarting",
                   why, (unsigned long)rxp.toRx, (unsigned long)rxp.toPc);
    if (rxp.connected) rxp.cl.stop();
    netDelay(300);                                        // let the page's answer and the PC's close leave
    SCB_AIRCR = 0x05FA0004;
    for (;;) {}
}

// loop() while the bridge is on: the network, the web page, the bytes both ways (and nothing else)
void rxPassLoop()
{
    loopAt(RXPASS_STEP);
    netPoll();
    netDropUdp();                                         // the program's packets: dropped (zEthernet.ino)
    webLoop();
    if (rxp.connected && !rxp.cl.connected()) rxPassCloseClient("connection closed");   // before a new PC is judged
    if (!rxPassAccept(rxp.lsRaw, false)) rxPassAccept(rxp.lsRfc, true);
    rxPassPump();
    if (millis() - rxp.lastPcMs > RXPASS_IDLE_MS) rxPassEnd("nothing from the PC for 15 minutes");
}

// The page's "pass" object (GET /api/rxpass, zWeb.ino)
FLASHMEM void rxPassJson(Json& j)
{
    j.bo("on", rxp.on);
    j.u("portRfc", RXPASS_PORT_RFC2217);
    j.u("portRaw", RXPASS_PORT_RAW);
    if (!rxp.on) return;
    const uint32_t now = millis();
    j.i("port", rxp.port);
    j.bo("conn", rxp.connected);
    j.str("mode", !rxp.connected ? "" : rxp.telnet ? "rfc2217" : "tcp");
    j.str("peer", rxp.connected ? rxp.peer : "");
    j.u("baud", rxp.baud);
    j.u("rawBaud", rxp.rawBaud);
    j.u("toRx", rxp.toRx);
    j.u("toPc", rxp.toPc);
    j.u("speeds", rxp.speeds);
    j.u("conns", rxp.conns);
    j.u("refused", rxp.refused);
    j.u("secs", (now - rxp.startMs) / 1000);
    const uint32_t idle = now - rxp.lastPcMs;
    j.u("leftS", idle >= RXPASS_IDLE_MS ? 0 : (RXPASS_IDLE_MS - idle) / 1000);
}
