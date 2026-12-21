/* zCanMonitor.ino - what is heard on the CAN bus (CAN3), for the web page's CAN tab. It only listens.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr. The idea of a CAN "sniffer" in the module comes from Derek's work with
   DanielSGAB's Teensy Tool (TFF-TeensyFlexibleFirmware-for-AgOpenGPS); written anew here.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zCanMonitor.ino
// Every frame KeyaBus_Receive() reads (KeyaCANBUS.ino: the Keya, the wheel IMU node, anything else on the bus) is counted
// here by its identifier: how many, how many in the last second, its last bytes and which of them changed. The web page
// (CAN tab, GET /api/can) shows the table and names what it knows (a Keya, the wheel IMU node, the steering controller of
// a steer-ready tractor, from the identifiers in the AgOpenGPS CANBUS firmware). Nothing is sent: the bus is the one the
// Keya uses, 250 kbit/s, as it always was. Up to CANMON_IDS identifiers; more are counted in canMonFull.
// The table is in RAM2 (DMAMEM): RAM1 is the code's and the stack's (firmware CLAUDE.md, gotcha 13).

#define CANMON_IDS 64

struct CanSeen
{
    uint32_t id;
    uint8_t  ext;           // 1: 29-bit identifier
    uint8_t  len;
    uint8_t  chg;           // bit n: byte n changed since the page last read it
    uint8_t  buf[8];
    uint32_t count;         // frames since the table was cleared
    uint32_t win;           // frames in this second
    uint16_t hz;            // frames in the last whole second
    uint32_t lastMs;
};
DMAMEM static CanSeen canSeen[CANMON_IDS];
static uint8_t  canSeenN   = 0;
static uint32_t canMonFrames = 0, canMonWin = 0, canMonHz = 0, canMonFull = 0, canMonWinMs = 0, canMonSinceMs = 0;

// The last whole second's counts (called with each frame and when the page asks)
static void canMonRoll(uint32_t now)
{
    if (now - canMonWinMs < 1000) return;
    const bool gap = now - canMonWinMs >= 2000;           // a silent second or more: nothing was heard in the last one
    canMonWinMs = now;
    canMonHz = gap ? 0 : canMonWin;
    canMonWin = 0;
    for (uint8_t i = 0; i < canSeenN; i++) { canSeen[i].hz = gap ? 0 : (uint16_t)(canSeen[i].win > 65535 ? 65535 : canSeen[i].win); canSeen[i].win = 0; }
}

// KeyaCANBUS.ino: every frame read (loop step 1)
void canMonitorFrame(uint32_t id, bool ext, uint8_t len, const uint8_t* buf, uint32_t now)
{
    canMonRoll(now);
    canMonFrames++;
    canMonWin++;
    if (len > 8) len = 8;
    for (uint8_t i = 0; i < canSeenN; i++)
    {
        CanSeen& s = canSeen[i];
        if (s.id != id || s.ext != (uint8_t)ext) continue;
        for (uint8_t b = 0; b < len; b++) if (s.buf[b] != buf[b]) s.chg |= (uint8_t)(1u << b);
        memcpy(s.buf, buf, len);
        s.len = len;
        s.count++;
        s.win++;
        s.lastMs = now;
        return;
    }
    if (canSeenN >= CANMON_IDS) { canMonFull++; return; }
    CanSeen& s = canSeen[canSeenN++];
    s.id = id; s.ext = ext; s.len = len; s.chg = 0;
    memset(s.buf, 0, sizeof(s.buf));
    memcpy(s.buf, buf, len);
    s.count = 1; s.win = 1; s.hz = 0; s.lastMs = now;
}

// Web page: "Clear" (POST /api/can act=clear)
FLASHMEM void canMonitorClear()
{
    canSeenN = 0;
    canMonFrames = 0; canMonWin = 0; canMonHz = 0; canMonFull = 0;
    canMonSinceMs = msStamp(millis());
    StatusLog.line(PSTR("[web] CAN monitor cleared"));
}

// The bus in short, for the status JSON (CAN tab and the Status tab): frames a second, identifiers
FLASHMEM void canMonitorJsonShort(Json& j, uint32_t now)
{
    canMonRoll(now);
    j.obj(PSTR("can"));
    j.u(PSTR("hz"), canMonHz);
    j.u(PSTR("ids"), canSeenN);
    j.u(PSTR("frames"), canMonFrames);
    j.close();
}

// GET /api/can: the whole table (zWeb.ino)
FLASHMEM void canMonitorJson(Json& j, uint32_t now)
{
    canMonRoll(now);
    j.raw("{");
    j.u(PSTR("baud"), 250000);
    j.u(PSTR("frames"), canMonFrames);
    j.u(PSTR("hz"), canMonHz);
    j.u(PSTR("full"), canMonFull);
    j.i(PSTR("since"), canMonSinceMs ? (long)((now - canMonSinceMs) / 1000) : (long)(now / 1000));   // s
    j.arr(PSTR("list"));
    char hex[3 * 8 + 1];
    for (uint8_t i = 0; i < canSeenN; i++)
    {
        CanSeen& s = canSeen[i];
        if (j.n + 160 > j.cap) break;
        size_t k = 0;
        for (uint8_t b = 0; b < s.len; b++) k += snprintf(hex + k, sizeof(hex) - k, b ? PSTR(" %02X") : PSTR("%02X"), s.buf[b]);
        hex[k] = '\0';
        j.open();
        j.u(PSTR("id"), s.id);
        j.bo(PSTR("x"), s.ext != 0);
        j.u(PSTR("n"), s.count);
        j.u(PSTR("hz"), (now - s.lastMs) >= 2000 ? 0 : s.hz);
        j.u(PSTR("ago"), now - s.lastMs);   // ms
        j.str(PSTR("d"), hex);
        j.u(PSTR("chg"), s.chg);
        j.close();
        s.chg = 0;
    }
    j.closeArr();
    j.raw("}");
}
