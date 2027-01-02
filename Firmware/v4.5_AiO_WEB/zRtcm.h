/* zRtcm.h - counts the RTCM 3 messages in a stream of correction bytes.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zRtcm.h
// The corrections pass to the receiver untouched (radio on Serial3, NTRIP on UDP 2233). On the
// way, this counts them for the web page and the [status] messages: bytes, bytes/s,
// whole RTCM 3 messages with a good checksum (CRC-24Q), messages with a bad checksum (bytes lost
// or changed on the way: a weak radio signal, a wrong baud rate) and the message types seen in
// the last 10 s (for example 1005 1074 1084 1094 1124 1230). RtcmFramer, below, cuts the same stream into whole
// messages.
// RTCM 3 message: D3, 6 bits 0 + 10 bits length, the message (its first 12 bits = its type),
// 3 bytes of CRC-24Q over everything before them.
#ifndef ZRTCM_H
#define ZRTCM_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RTCM_TYPES      12        // message types remembered
#define RTCM_TYPE_MS    10000     // a type is listed if it was seen in the last 10 s
#define RTCM_GAP_MS     2000      // after a gap this long the next bytes may start in mid-message

struct RtcmCounter
{
    uint32_t bytes = 0, good = 0, bad = 0;      // since the start
    uint32_t lastMs = 0, lastGoodMs = 0;         // last byte, last good message
    uint32_t bps = 0;                            // bytes/s in the last window
    uint32_t winBytes = 0, winGood = 0, winBad = 0;   // the counts when the window started
    uint32_t newGood = 0, newBad = 0, newBytes = 0;   // counts in the last finished window
    uint16_t types[RTCM_TYPES] = {0};
    uint32_t typeMs[RTCM_TYPES] = {0};

    // the message being read
    uint8_t  st = 0;
    bool     syncing = true;                     // looking for the first whole message: a bad one is not counted
    uint16_t len = 0, pos = 0, type = 0;
    uint32_t crc = 0, rx = 0;
    // who sent it (zUdpNtrip.ino, zXiao.ino): the caller sets srcNow before each piece; the message takes the sender of
    // the piece its preamble came in, and the last good one keeps it (an address and a kind byte)
    uint8_t  srcNow[5] = {0}, srcStart[5] = {0}, srcGood[5] = {0};

    static uint32_t crc24(uint32_t c, uint8_t b)
    {
        c ^= (uint32_t)b << 16;
        for (int i = 0; i < 8; i++) { c <<= 1; if (c & 0x1000000UL) c ^= 0x1864CFBUL; }
        return c & 0xFFFFFFUL;
    }

    void feed(const uint8_t* d, uint32_t n, uint32_t now)
    {
        if (n == 0) return;
        if (lastMs == 0 || now - lastMs > RTCM_GAP_MS) { st = 0; syncing = true; }
        bytes += n;
        lastMs = now;
        for (uint32_t i = 0; i < n; i++) next(d[i], now);
    }

    void next(uint8_t b, uint32_t now)
    {
        switch (st)
        {
            case 0:                                   // preamble
                if (b == 0xD3) { crc = crc24(0, b); st = 1; memcpy(srcStart, srcNow, sizeof(srcStart)); }
                break;
            case 1:                                   // 6 reserved bits (0) + length bits 9-8
                if (b & 0xFC) { st = 0; if (b == 0xD3) { crc = crc24(0, b); st = 1; memcpy(srcStart, srcNow, sizeof(srcStart)); } break; }
                len = (uint16_t)(b & 0x03) << 8;
                crc = crc24(crc, b);
                st  = 2;
                break;
            case 2:                                   // length bits 7-0
                len |= b;
                crc  = crc24(crc, b);
                pos  = 0; type = 0; rx = 0;
                st   = len ? 3 : 4;
                break;
            case 3:                                   // the message
                crc = crc24(crc, b);
                if (pos == 0)      type = (uint16_t)b << 4;
                else if (pos == 1) type |= (uint16_t)(b >> 4);
                if (++pos >= len) { pos = 0; st = 4; }
                break;
            default:                                  // CRC-24Q, 3 bytes
                rx = (rx << 8) | b;
                if (++pos >= 3)
                {
                    // a message has at least its 12-bit number: a good checksum on fewer bytes is no message
                    if (rx == crc && len >= 2)
                    {
                        good++; lastGoodMs = now; syncing = false; noteType(type, now);
                        memcpy(srcGood, srcStart, sizeof(srcGood));
                    }
                    else if (!syncing) bad++;
                    st = 0;
                }
                break;
        }
    }

    void noteType(uint16_t t, uint32_t now)
    {
        int slot = -1, oldest = 0;
        uint32_t oldestAge = 0;                       // by its age, not its time: millis() starts again after 49 days
        for (int k = 0; k < RTCM_TYPES; k++)
        {
            if (types[k] == t && typeMs[k]) { slot = k; break; }
            const uint32_t age = typeMs[k] ? now - typeMs[k] : 0xFFFFFFFFUL;      // never used: taken first
            if (age > oldestAge) { oldest = k; oldestAge = age; }
        }
        if (slot < 0) slot = oldest;
        types[slot]  = t;
        typeMs[slot] = now ? now : 1;
    }

    // The types seen in the last RTCM_TYPE_MS, in order: "1005 1074 1084"
    void typesText(char* out, size_t n, uint32_t now) const
    {
        uint16_t list[RTCM_TYPES];
        int k = 0;
        for (int i = 0; i < RTCM_TYPES; i++)
            if (typeMs[i] && now - typeMs[i] < RTCM_TYPE_MS) list[k++] = types[i];
        for (int a = 0; a < k; a++)
            for (int b = a + 1; b < k; b++)
                if (list[b] < list[a]) { uint16_t t = list[a]; list[a] = list[b]; list[b] = t; }
        out[0] = '\0';
        size_t used = 0;
        for (int i = 0; i < k && used + 6 < n; i++)
            used += snprintf(out + used, n - used, i ? " %u" : "%u", (unsigned)list[i]);
    }

    // Called every window (5 s): rate and the counts of the window that ended
    void window(uint32_t seconds)
    {
        newBytes = bytes - winBytes;
        newGood  = good - winGood;
        newBad   = bad - winBad;
        bps      = seconds ? newBytes / seconds : 0;
        winBytes = bytes; winGood = good; winBad = bad;
    }

    bool arriving(uint32_t now, uint32_t silenceMs) const { return lastMs != 0 && now - lastMs < silenceMs; }
};


// A whole RTCM 3 message with a good checksum (and a message number) inside these bytes alone, wherever it starts: for
// the network's corrections (statusNtripMessages, zStatus.ino), where the counter above may still be inside a false
// start with a long length when good messages come behind it
static bool rtcmWholeIn(const uint8_t* d, uint32_t n)
{
    for (uint32_t k = 0; k + 8 <= n; k++)
    {
        if (d[k] != 0xD3 || (d[k + 1] & 0xFC)) continue;
        const uint32_t len = ((uint32_t)(d[k + 1] & 0x03) << 8) | d[k + 2];
        if (len < 2 || k + 3 + len + 3 > n) continue;
        uint32_t c = 0;
        for (uint32_t i = 0; i < 3 + len; i++) c = RtcmCounter::crc24(c, d[k + i]);
        const uint8_t* e = d + k + 3 + len;
        if (c == (((uint32_t)e[0] << 16) | ((uint32_t)e[1] << 8) | e[2])) return true;
    }
    return false;
}

// Cuts a stream of correction bytes into whole RTCM 3 messages with a good CRC-24Q: the radio's corrections that the
// tractor's module shares on the network for an implement's GPS (zUdpNtrip.ino, rtcmShareRadio). One message per
// datagram, so a datagram lost on the way loses whole messages, never half of two; bytes that are not RTCM 3 and
// messages with a bad checksum (a weak radio signal) are not passed on. After a bad message it looks again from the
// next D3 in what it holds, so a byte lost on the radio costs that message only. A damaged byte can also make a false
// start with a long length: while it waits for that length, two whole messages with a good checksum back to back behind
// it show the start was false, and they go on at once (later), so the messages behind it are not held back.
#define RTCM_FRAME_MAX  (3 + 1023 + 3)    // preamble and length, the longest message, the CRC
#define RTCM_FRAME_MIN  (3 + 2 + 3)       // ... the shortest: its 12-bit message number

struct RtcmFramer
{
    uint8_t  buf[RTCM_FRAME_MAX];
    uint16_t n = 0;                      // bytes held
    uint32_t lastMs = 0;                 // last byte (0 = none yet)
    uint32_t good = 0, bad = 0;          // whole messages handed on; messages dropped (bad checksum)
    uint16_t pendAt = 0, pendEnd = 0;    // a whole good message held inside a start that waits for its length (later; 0 = none)

    // The bytes as they came; onFrame(message, length) for every whole message with a good checksum
    template <typename F>
    void feed(const uint8_t* d, uint32_t len, uint32_t now, F onFrame)
    {
        if (len == 0) return;
        if (lastMs == 0 || now - lastMs > RTCM_GAP_MS)       // after a gap the next bytes may start in mid-message
        {
            if (pendEnd != 0)                                    // a good message held behind a start the gap cut off
            {
                bad++;
                good++;
                onFrame((const uint8_t*)(buf + pendAt), (uint16_t)(pendEnd - pendAt));
            }
            n = 0; pendEnd = 0;
        }
        lastMs = now;
        for (uint32_t i = 0; i < len; i++)
        {
            if (n == 0 && d[i] != 0xD3) continue;                // looking for a preamble
            buf[n++] = d[i];
            check(onFrame);
        }
    }

private:
    template <typename F>
    void check(F onFrame)
    {
        while (n > 0)
        {
            if (n >= 2 && (buf[1] & 0xFC)) { skip(); continue; } // the 6 reserved bits must be 0: not a message
            if (n < 3) return;
            const uint16_t whole = wholeAt(0);
            if (whole < RTCM_FRAME_MIN) { bad++; skip(); continue; }   // shorter than a message number: not a message
            if (n < whole) { later(onFrame); return; }
            if (!crcOk(0, whole)) { bad++; skip(); continue; }
            good++;
            onFrame((const uint8_t*)buf, whole);
            drop(whole);                                         // (nothing is left after it: bytes come one at a time)
        }
    }
    // The start at buf[0] is still waiting for its length. A whole message with a good checksum that ends with the byte
    // just taken, from a later D3, is either a real message behind a false start, or bytes inside a real long message that
    // happen to look like one (its checksum right by chance: 1 in 16 million). So it is held (pendAt, pendEnd), not
    // handed on: when a second one follows it (right behind it, or after some noise), the start at 0 was false and both
    // go on at once (two checksums right by chance: 1 in 2^48). Else the start at 0 decides once its length is in (check): a good
    // checksum, it goes on whole and what was held was inside it; a bad one, it is dropped and the messages behind it are
    // found again from the next D3.
    template <typename F>
    void later(F onFrame)
    {
        if (pendEnd != 0 && pendEnd + 6 <= n && buf[pendEnd] == 0xD3 && !(buf[pendEnd + 1] & 0xFC))
        {
            const uint16_t k = pendEnd, whole = wholeAt(k);
            if (whole >= RTCM_FRAME_MIN && k + whole == n && crcOk(k, whole))
            {
                bad++;                                           // the false start
                good += 2;
                onFrame((const uint8_t*)(buf + pendAt), (uint16_t)(pendEnd - pendAt));
                onFrame((const uint8_t*)(buf + k), whole);
                n = 0; pendEnd = 0;
                return;
            }
        }
        for (uint16_t k = 1; k + 6 <= n; k++)
        {
            if (buf[k] != 0xD3 || (buf[k + 1] & 0xFC)) continue;
            const uint16_t whole = wholeAt(k);
            if (whole < RTCM_FRAME_MIN || k + whole != n || !crcOk(k, whole)) continue;
            if (pendEnd != 0 && k >= pendEnd)                    // a second one after the held one (noise between them)
            {
                bad++;                                           // the false start
                good += 2;
                onFrame((const uint8_t*)(buf + pendAt), (uint16_t)(pendEnd - pendAt));
                onFrame((const uint8_t*)(buf + k), whole);
                n = 0; pendEnd = 0;
                return;
            }
            pendAt = k; pendEnd = n;                             // the first, or one that holds the held one inside it
            return;
        }
    }
    uint16_t wholeAt(uint16_t k) const { return (uint16_t)(6 + (((uint16_t)(buf[k + 1] & 0x03) << 8) | buf[k + 2])); }
    bool crcOk(uint16_t k, uint16_t whole) const
    {
        uint32_t c = 0;
        for (uint16_t i = 0; i < whole - 3; i++) c = RtcmCounter::crc24(c, buf[k + i]);
        const uint8_t* e = buf + k + whole - 3;
        return c == (((uint32_t)e[0] << 16) | ((uint32_t)e[1] << 8) | e[2]);
    }
    // what is held does not start a message: from the next preamble after the first byte, or nothing
    void skip()
    {
        uint16_t k = 1;
        while (k < n && buf[k] != 0xD3) k++;
        drop(k);
    }
    void drop(uint16_t k)
    {
        pendEnd = 0;                                             // (what was held moves, or goes)
        if (k >= n) { n = 0; return; }
        memmove(buf, buf + k, n - k);
        n = (uint16_t)(n - k);
        if (buf[0] != 0xD3) skip();
    }
};

#endif
