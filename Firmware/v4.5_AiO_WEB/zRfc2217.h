/* zRfc2217.h - Telnet COM port control (RFC 2217) for the receiver bridge, server side.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The protocol: RFC 2217 (Telnet Com Port Control Option)
   over RFC 854 / 855 / 856 / 858; the answers follow pyserial's RFC 2217 server (serial/rfc2217.py,
   PortManager), and are checked against pyserial's client (Tests/Teensy_AiO, rfc2217-interop).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zRfc2217.h
// The receiver bridge (zRxPass.ino) lets u-center on a PC talk straight to the GPS receiver over the network,
// to install new receiver firmware without opening the box. A "COM port over the network" program on the PC
// makes a COM port that is really a TCP connection to the module; with RFC 2217 that program also passes on
// what the PC program asks of the port: its speed above all. u-blox's firmware update changes the speed in
// the middle (460800 -> 9600 for the receiver's safeboot -> 460800 for the image), and the Teensy's UART has
// to follow, or the receiver no longer understands.
//
// Rfc2217 is only the protocol, with no Arduino in it (the Teensy harness builds it for the PC too):
//   feed()      the bytes from the network: Telnet commands are answered (reply[]), the rest is the data for
//               the receiver. It stops at a speed change, so that what came before goes out at the old speed.
//   speedSet()  the owner changed the UART's speed: the answer to the PC goes into reply[].
//   escape()    the receiver's bytes for the network (a 0xFF byte goes as two).
// Raw mode (telnet = false) passes everything through untouched: for a program that connects by TCP itself
// (u-center 2's "TCP connection"); the speed is then the one chosen on the web page.
#ifndef ZRFC2217_H
#define ZRFC2217_H

#include <stdint.h>
#include <string.h>

#define TN_IAC  255
#define TN_DONT 254
#define TN_DO   253
#define TN_WONT 252
#define TN_WILL 251
#define TN_SB   250
#define TN_SE   240
#define TN_OPT_BINARY  0
#define TN_OPT_ECHO    1
#define TN_OPT_SGA     3
#define TN_OPT_COMPORT 44

// RFC 2217 commands from the PC; the server answers with the command + 100
#define CP_SIGNATURE       0
#define CP_SET_BAUDRATE    1
#define CP_SET_DATASIZE    2
#define CP_SET_PARITY      3
#define CP_SET_STOPSIZE    4
#define CP_SET_CONTROL     5
#define CP_NOTIFY_LINESTATE  6
#define CP_NOTIFY_MODEMSTATE 7
#define CP_FLOW_SUSPEND    8
#define CP_FLOW_RESUME     9
#define CP_LINESTATE_MASK  10
#define CP_MODEMSTATE_MASK 11
#define CP_PURGE_DATA      12
#define CP_SERVER          100

#define RFC_REPLY_MAX   192     // answers waiting to go to the PC (a few dozen bytes at a time)
#define RFC_REPLY_ONE   48      // room feed() keeps in reply[] before it takes another byte: the answer to one byte (the
                                // signature, 32 at most) and a speed answer (14). Full: the PC's bytes wait (no answer lost)
#define RFC_SUB_MAX     40      // a subnegotiation's bytes (a speed: 6; a signature text: up to this, the rest dropped)
#define RFC_MIN_BAUD    9600    // speeds the Teensy's UART is asked for, outside these the current one is answered: below
#define RFC_MAX_BAUD    921600  // 9600 the bytes waiting in the UART take longer than a speed change waits (u-blox: 9600-921600)

struct Rfc2217
{
    enum OptState : uint8_t { INACTIVE, REQUESTED, ACTIVE };
    struct Opt { uint8_t opt, yes, no, ackYes, ackNo; OptState st; };   // pyserial's TelnetOption

    bool     telnet = true;                  // false: raw TCP, nothing interpreted
    bool     rfcClient = false;              // the PC agreed to RFC 2217
    uint32_t baud = 460800;                  // the UART's speed now (the owner sets it at the start, speedSet after)
    uint32_t baudWanted = 0;                 // a speed asked by the PC, not applied yet (0: none): feed() stops until speedSet()
    bool     purgeRx = false, purgeTx = false;   // the PC asked to empty the buffers (the owner does it and clears these)
    uint8_t  modemMask = 255;
    uint32_t speedChanges = 0, commands = 0, unknown = 0;   // for the web page

    uint8_t  reply[RFC_REPLY_MAX];           // answers for the PC: the owner sends them (replyLen bytes) and calls replyTaken
    uint16_t replyLen = 0;
    uint32_t replyLost = 0;                  // answers that found reply[] full (feed() waits before that: kept as a check)

    // receiving state
    uint8_t  mode = 0;                       // 0 data, 1 after IAC, 2 after IAC + DO/DONT/WILL/WONT (the option comes)
    uint8_t  verb = 0;
    bool     inSub = false;
    uint8_t  sub[RFC_SUB_MAX];
    uint8_t  subLen = 0;

    Opt opts[6] = {
        { TN_OPT_SGA,     TN_WILL, TN_WONT, TN_DO,   TN_DONT, REQUESTED },   // we suppress go-ahead
        { TN_OPT_SGA,     TN_DO,   TN_DONT, TN_WILL, TN_WONT, INACTIVE  },   // they may
        { TN_OPT_BINARY,  TN_WILL, TN_WONT, TN_DO,   TN_DONT, INACTIVE  },   // we send 8-bit data
        { TN_OPT_BINARY,  TN_DO,   TN_DONT, TN_WILL, TN_WONT, REQUESTED },   // they send 8-bit data
        { TN_OPT_COMPORT, TN_WILL, TN_WONT, TN_DO,   TN_DONT, REQUESTED },   // RFC 2217, either way
        { TN_OPT_COMPORT, TN_DO,   TN_DONT, TN_WILL, TN_WONT, INACTIVE  },
    };

    // A new connection. telnetMode false: raw TCP. In Telnet mode the server asks for its options first, as
    // pyserial's does: some COM port programs wait for that.
    void begin(bool telnetMode, uint32_t uartBaud)
    {
        telnet = telnetMode;
        rfcClient = false;
        baud = uartBaud;
        baudWanted = 0;
        purgeRx = purgeTx = false;
        modemMask = 255;
        speedChanges = commands = unknown = 0;
        replyLen = 0;
        replyLost = 0;
        mode = 0;
        inSub = false;
        subLen = 0;
        opts[0].st = REQUESTED; opts[1].st = INACTIVE; opts[2].st = INACTIVE;
        opts[3].st = REQUESTED; opts[4].st = REQUESTED; opts[5].st = INACTIVE;
        if (!telnet) return;
        for (Opt& o : opts) if (o.st == REQUESTED) sendOpt(o.yes, o.opt);
    }

    // The bytes from the PC, in[0 .. n). The data for the receiver goes to out[] (never more bytes than came in,
    // so out has room for n). Returns how many of in[] were used: fewer than n when a speed change came (baudWanted
    // set): what follows it waits until the owner has sent what is in the UART at the old speed and called speedSet().
    // It stops at a transmit purge too (purgeTx): out[] then holds what came before it, for the owner to drop. And
    // while reply[] is nearly full (the PC sends commands and reads nothing): the rest waits until the answers went.
    size_t feed(const uint8_t* in, size_t n, uint8_t* out, size_t* outLen)
    {
        size_t o = 0, i = 0;
        if (!telnet)
        {
            memcpy(out, in, n);
            *outLen = n;
            return n;
        }
        while (i < n && !baudWanted && !purgeTx && replyLen + RFC_REPLY_ONE <= RFC_REPLY_MAX)
        {
            const uint8_t b = in[i++];
            if (mode == 0)
            {
                if (b == TN_IAC) mode = 1;
                else if (inSub) subAdd(b);
                else out[o++] = b;
            }
            else if (mode == 1)
            {
                mode = 0;
                if (b == TN_IAC) { if (inSub) subAdd(b); else out[o++] = b; }   // a doubled IAC = one 0xFF byte
                else if (b == TN_SB) { inSub = true; subLen = 0; }
                else if (b == TN_SE) { if (inSub) { inSub = false; subDone(); } }
                else if (b == TN_DO || b == TN_DONT || b == TN_WILL || b == TN_WONT) { verb = b; mode = 2; }
                // other Telnet commands (NOP, GA, ...): nothing to do
            }
            else
            {
                mode = 0;
                negotiate(verb, b);
            }
        }
        *outLen = o;
        return i;
    }

    // The owner set the UART to b (the speed the PC asked for, or the one the Teensy kept): tell the PC.
    void speedSet(uint32_t b)
    {
        baud = b;
        baudWanted = 0;
        speedChanges++;
        const uint8_t v[4] = { (uint8_t)(b >> 24), (uint8_t)(b >> 16), (uint8_t)(b >> 8), (uint8_t)b };
        sendSub(CP_SERVER + CP_SET_BAUDRATE, v, 4);
    }

    // The receiver's bytes for the PC: in raw mode as they are; in Telnet mode a 0xFF goes as two. Writes at most
    // cap bytes to out, and returns how many of in[] went (a 0xFF is not cut in two).
    size_t escape(const uint8_t* in, size_t n, uint8_t* out, size_t cap, size_t* outLen) const
    {
        size_t i = 0, o = 0;
        if (!telnet)
        {
            i = n < cap ? n : cap;
            memcpy(out, in, i);
            *outLen = i;
            return i;
        }
        for (; i < n; i++)
        {
            const bool ff = in[i] == TN_IAC;
            if (o + (ff ? 2 : 1) > cap) break;
            out[o++] = in[i];
            if (ff) out[o++] = TN_IAC;
        }
        *outLen = o;
        return i;
    }

    // The owner sent the first k bytes of reply[]
    void replyTaken(uint16_t k)
    {
        if (k >= replyLen) { replyLen = 0; return; }
        memmove(reply, reply + k, replyLen - k);
        replyLen -= k;
    }

private:
    void put(const uint8_t* d, uint16_t n)
    {
        if (replyLen + n > RFC_REPLY_MAX) { replyLost++; return; }     // all or nothing: a cut answer would confuse the PC
        memcpy(reply + replyLen, d, n);
        replyLen += n;
    }
    void sendOpt(uint8_t v, uint8_t opt) { const uint8_t d[3] = { TN_IAC, v, opt }; put(d, 3); }
    void sendSub(uint8_t cmd, const uint8_t* v, uint8_t n)
    {
        uint8_t d[4 + 2 * 32 + 2];
        uint16_t k = 0;
        d[k++] = TN_IAC; d[k++] = TN_SB; d[k++] = TN_OPT_COMPORT; d[k++] = cmd;
        for (uint8_t i = 0; i < n && i < 32; i++) { d[k++] = v[i]; if (v[i] == TN_IAC) d[k++] = TN_IAC; }
        d[k++] = TN_IAC; d[k++] = TN_SE;
        put(d, k);
    }
    void sendSub1(uint8_t cmd, uint8_t v) { sendSub(cmd, &v, 1); }
    void subAdd(uint8_t b) { if (subLen < RFC_SUB_MAX) sub[subLen++] = b; }

    void activated(uint8_t opt)
    {
        if (opt != TN_OPT_COMPORT || rfcClient) return;
        rfcClient = true;
        modemState();                                  // pyserial's server sends the lines once the client agrees
    }

    // DO / DONT / WILL / WONT for an option: pyserial's TelnetOption.process_incoming, for each entry of that option
    void negotiate(uint8_t v, uint8_t opt)
    {
        bool known = false;
        for (Opt& o : opts)
        {
            if (o.opt != opt) continue;
            known = true;
            if (v == o.ackYes)
            {
                if (o.st == REQUESTED) { o.st = ACTIVE; activated(opt); }
                else if (o.st == INACTIVE) { o.st = ACTIVE; sendOpt(o.yes, o.opt); activated(opt); }
            }
            else if (v == o.ackNo)
            {
                if (o.st == ACTIVE) sendOpt(o.no, o.opt);
                o.st = INACTIVE;
            }
        }
        if (!known && (v == TN_WILL || v == TN_DO)) sendOpt(v == TN_WILL ? TN_DONT : TN_WONT, opt);   // refused
    }

    void modemState()
    {
        // CTS, DSR and carrier detect "on": the receiver's UART has no such lines, and programs wait for them
        const uint8_t st = 0x10 | 0x20 | 0x80;
        sendSub1(CP_SERVER + CP_NOTIFY_MODEMSTATE, st & modemMask);
    }

    // IAC SB ... IAC SE has come: sub[0 .. subLen)
    void subDone()
    {
        if (subLen < 2 || sub[0] != TN_OPT_COMPORT) return;      // another option's: nothing to say
        commands++;
        const uint8_t cmd = sub[1];
        const uint8_t* v = sub + 2;
        const uint8_t vn = subLen - 2;
        switch (cmd)
        {
            case CP_SIGNATURE:                                     // asked (no text): ours. With a text: the PC's, kept nowhere
                if (vn == 0) { static const char s[] = "AiO Teensy receiver bridge"; sendSub(CP_SERVER + CP_SIGNATURE, (const uint8_t*)s, sizeof(s) - 1); }
                break;
            case CP_SET_BAUDRATE:
            {
                const uint32_t b = vn >= 4 ? ((uint32_t)v[0] << 24 | (uint32_t)v[1] << 16 | (uint32_t)v[2] << 8 | v[3]) : 0;
                if (b >= RFC_MIN_BAUD && b <= RFC_MAX_BAUD && b != baud) baudWanted = b;   // feed() stops; the answer after speedSet()
                else
                {
                    const uint8_t a[4] = { (uint8_t)(baud >> 24), (uint8_t)(baud >> 16), (uint8_t)(baud >> 8), (uint8_t)baud };
                    sendSub(CP_SERVER + CP_SET_BAUDRATE, a, 4);   // 0 = a question; the same speed or an impossible one: the current
                }
                break;
            }
            case CP_SET_DATASIZE: sendSub1(CP_SERVER + CP_SET_DATASIZE, 8); break;   // always 8N1: the receivers use nothing else,
            case CP_SET_PARITY:   sendSub1(CP_SERVER + CP_SET_PARITY, 1); break;     // and the answer says what the port really does
            case CP_SET_STOPSIZE: sendSub1(CP_SERVER + CP_SET_STOPSIZE, 1); break;
            case CP_SET_CONTROL:
            {
                const uint8_t c = vn ? v[0] : 0;
                // RFC 2217 values: 0-3 and 17, 19 outbound flow control (1 none), 4-6 break (6 off), 7-9 DTR (8 on),
                // 10-12 RTS (11 on), 13-16 and 18 inbound flow control (14 none). A question gets the state; a flow
                // control asked gets the one the UART has (none); break / DTR / RTS set: taken (no such lines)
                if (c <= 3 || c == 17 || c == 19) sendSub1(CP_SERVER + CP_SET_CONTROL, 1);
                else if (c == 4) sendSub1(CP_SERVER + CP_SET_CONTROL, 6);
                else if (c == 7) sendSub1(CP_SERVER + CP_SET_CONTROL, 8);
                else if (c == 10) sendSub1(CP_SERVER + CP_SET_CONTROL, 11);
                else if ((c >= 13 && c <= 16) || c == 18) sendSub1(CP_SERVER + CP_SET_CONTROL, 14);
                else if (c <= 12) sendSub1(CP_SERVER + CP_SET_CONTROL, c);
                else unknown++;
                break;
            }
            case CP_NOTIFY_LINESTATE:  sendSub1(CP_SERVER + CP_NOTIFY_LINESTATE, 0); break;
            case CP_NOTIFY_MODEMSTATE: modemState(); break;
            case CP_FLOW_SUSPEND: case CP_FLOW_RESUME: break;   // the PC's own buffer: the network's flow control is enough
            case CP_LINESTATE_MASK: break;
            case CP_MODEMSTATE_MASK: if (vn) modemMask = v[0]; break;
            case CP_PURGE_DATA:
            {
                const uint8_t p = vn ? v[0] : 0;
                if (p == 1 || p == 3) purgeRx = true;
                if (p == 2 || p == 3) purgeTx = true;
                if (p >= 1 && p <= 3) sendSub1(CP_SERVER + CP_PURGE_DATA, p);
                break;
            }
            default: unknown++; break;
        }
    }
};

#endif
