/* zWeb.ino - the module's web server.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zWeb.ino
// The module's web page: http://<module IP>/  (normally http://192.168.5.126/) from the
// AgOpenWeb tablet, a phone or a PC on the same network. No need to open the box:
//   - Status: GNSS, dual heading, IMU (TM171 / BNO085), steering, network, what the receiver sends, the
//     sentences sent to AgOpenWeb / AgOpenGPS, the XIAO ESP32C3 bridge (zXiao.ino)
//   - Messages: the [status] lines (zStatus.ino)
//   - Settings (zSettings.ino), saved in the EEPROM
//   - GPS (was "UM982"): the receiver's model (zReceiver.ino); UM982: console, commands to the
//     receiver and its replies; u-blox F9P / X20P: its settings, read and written with UBX
//     the receiver check (zRxCheck.ino): POST /api/gps act=ckcheck / ckscan / ckbaud / ckload / ckdump,
//     GET /api/rxdump: the settings read by "Read all settings" as a u-center configuration file
//   - Machine: the machine module (sprayer Nano, PGN 160 on UDP 9999), only once it has been heard (zMachine.ino)
//   - CAN: what is heard on the CAN bus, by identifier (GET /api/can, zCanMonitor.ino; it only listens); a Keya
//     without a WAS: "The wheels are straight now" (POST /api/keya act=zero, zKeyaZero.ino)
//   - Firmware update (zOTA.ino) and restart
//   - the report (GET /api/diag + the other answers, put together by the page): Firmware tab
//   the autosteer safety (zSafety.ino), the steering settings from the program, the radio
//   corrections, why the Teensy started; the WAS check, the watchdog and the simulator mode in the settings
//
// One request at a time, answered with "Connection: close". A request is read as its bytes arrive, and the
// page and the JSON answers go out in pieces, one per pass of loop(), as much as the socket buffer takes
// (webTxStep): the GNSS / steering loop never waits for the browser. The small answers are written at once
// (they fit the empty socket buffer); a browser that stops taking data is given up after WEB_TIMEOUT_MS.
// Only the firmware update takes over the loop, with the steering switched off.
//
// There is no password: anyone on the module's network can open the page.
// A phone on the XIAO's own WiFi gets the same page through the XIAO (http://<the XIAO>:8080/, zXiao.ino): its request
// comes over the link, through xiaoWeb, one more connection here (rq.cl). No firmware goes that way (WEB_USE_XIAO_PAGE).

#include "zWebPage.h"            // the page itself (HTML, CSS, JavaScript), kept in flash
#include "zWebJson.h"            // small JSON writer for the answers

#include "zVersion.h"            // FW_NAME, FW_VERSION (also included by the main .ino)

#define WEB_PORT         80
#define WEB_HEAD_MAX     3072    // request line + headers + small body (settings, UM982 command, the installation note)
#define WEB_BODY_MAX     1300    // the installation note: NOTE_MAX bytes (zSettings.h) and a margin
#define WEB_TIMEOUT_MS   3000
#define WEB_FIRST_BYTE_MS 500    // a connection with no request yet (browser "preconnect") is closed after this
#define WEB_DRAIN_MAX_MS 60000   // a refused upload is read and dropped for this long at most (webDrainStep): the page waits meanwhile
#define OTA_MAX_KMH      1.0f    // no firmware update above this speed
// The page through the XIAO carries no firmware: the XIAO page has its own way for the Teensy's (zXiao.ino, PGN 145)
#define WEB_USE_XIAO_PAGE "through the XIAO: install the firmware, or go back to the previous one, on the XIAO page (Firmware tab, AiO module)"

// The listening socket, FNET's own, accepted by webAccept(). NativeEthernet's EthernetServer is not used:
// its poll() (NativeEthernetServer.cpp) calls fnet_socket_accept() with an address length it never sets
// ("fnet_size_t fromlen;"). FNET checks that length before anything else and refuses the accept when the
// stack garbage there is below 16 (fnet_socket.c, _fnet_socket_addr_check_len); the connection then stays
// in the listen queue, which holds one, and every later SYN is dropped: the page times out while UDP goes
// on, until a restart. What is on the stack there depends on what fnet_poll() ran just before; with the
// mDNS responder (2 Nov 2026) it was the small numbers of its name parsing, so the page died a few seconds
// after boot, with the first mDNS packet from the network.
#define WEB_BACKLOG      4       // connections waiting to be accepted (a browser opens several at once)
static fnet_socket_t webListen = FNET_NULL;
static bool webRunning = false;
static uint8_t webFrom[4];        // the address of the browser being answered (webAccept), for the bridge's speed

static struct
{
    EthernetClient eth;           // a browser on the network cable
    Client*  cl;                  // the request's connection: &eth, or &xiaoWeb (the page through the XIAO, zXiao.ino)
    bool     viaXiao;             // ... the XIAO's
    bool     active;
    uint32_t startMs;
    char     head[WEB_HEAD_MAX + 1];
    uint16_t len;
    int16_t  bodyAt;              // index of the body in head[] (-1: headers not complete yet)
    char     method[8];
    char     path[48];
    char     query[96];
    uint32_t contentLength;
    const char* tx;               // the rest of the answer's body still to send, in pieces from webLoop() (webTxStep)
    size_t   txLeft;              // bytes of it left (0: nothing pending)
    uint32_t txMs;                // when the last piece went out (a browser that takes nothing for WEB_TIMEOUT_MS is given up)
    int32_t  dumpAt;              // the receiver's settings file (apiRxDump): the next of its lines (-1: another answer, or its end)
    uint32_t drainLeft;           // a refused upload: bytes of its body still to read and drop before the answer (webDrainStep)
    uint32_t drainMs;             // when the last of them came (5 s without any: answered as it is)
    uint32_t drainStartMs;        // when the refusal was decided (WEB_DRAIN_MAX_MS after it: answered as it is)
    int      drainCode;           // the answer then (otaRefuse)
    const char* drainWhy;
} rq;

static char webBuf[16384];       // JSON answers
#define WEB_TX_PIECE     4096    // at most this much of a body per pass of loop() (the socket buffer holds 8 KB)

// The page's ETag: its build date. The page is served with "Cache-Control: no-cache", so the browser keeps
// it but asks every time ("If-None-Match"); the same build answers "304 Not Modified" (about 100 bytes), a
// new build sends the page. So the ~120 KB page only travels after a firmware update.
static char webEtag[40];
static void webEtagSetup()
{
    const char* b = __DATE__ " " __TIME__;           // e.g. Nov  3 2026 14:20:11 -> "Nov-3-2026-14:20:11" (no spaces in an ETag)
    size_t k = 0;
    webEtag[k++] = '"';
    for (const char* p = b; *p && k < sizeof(webEtag) - 2; p++)
    {
        if (*p == ' ') { if (webEtag[k - 1] != '-') webEtag[k++] = '-'; }
        else webEtag[k++] = *p;
    }
    webEtag[k++] = '"';
    webEtag[k] = '\0';
}

// True when the request has a header "name" whose value contains "value" (the headers are in rq.head, as
// one string up to the empty line, while a request is being answered)
static bool webHeaderHas(const char* name, const char* value)
{
    const size_t nl = strlen(name), wn = strlen(value);
    for (const char* l = strstr(rq.head, "\r\n"); l; l = strstr(l + 2, "\r\n"))
    {
        if (strncasecmp(l + 2, name, nl) || l[2 + nl] != ':') continue;
        const char* v = l + 3 + nl;
        const char* e = strstr(v, "\r\n");
        const size_t vn = e ? (size_t)(e - v) : strlen(v);
        for (size_t i = 0; i + wn <= vn; i++) if (!memcmp(v + i, value, wn)) return true;
        return false;
    }
    return false;
}

// For the report (GET /api/diag, web page Firmware tab): requests answered, error answers (with the last
// one), and requests closed with no answer (the browser too slow or gone)
static uint32_t webReqN = 0, webErrN = 0, webDropN = 0;
static char     webErrLast[96] = "";

// ---------------------------------------------------------------- sending
// webWrite writes all of d now, waiting for the browser between pieces (at most WEB_TIMEOUT_MS): for the
// headers and the small answers, which fit the empty socket buffer and go out without a wait. A body that
// stays in memory (the page in flash, webBuf) is not written here: webTxStart keeps it and webLoop() writes
// a piece per pass (webTxStep), so the loop never waits for the browser.
static bool webWrite(Client& c, const char* d, size_t n)
{
    uint32_t t0 = millis();
    while (n > 0)
    {
        const int room = c.availableForWrite();
        if (room <= 0)
        {
            if (!c.connected() || millis() - t0 > WEB_TIMEOUT_MS) return false;
            wdtFeed();                                   // a slow browser must not trip the watchdog
            netPoll();                                   // the network stack (zNet.h): retransmissions
            delayMicroseconds(200);
            continue;
        }
        size_t k = (size_t)room < n ? (size_t)room : n;
        if (k > 1024) k = 1024;
        const size_t w = c.write((const uint8_t*)d, k);
        if (w == 0) return false;
        d += w;
        n -= w;
        t0 = millis();
    }
    return true;
}

// More of the receiver's settings file (apiRxDump): as many of its lines as webBuf takes, to go out in pieces.
// False: no more (or the settings are being read again: the file ends short of its length, and the browser says so)
FLASHMEM static bool webDumpMore()
{
    size_t at = 0;
    for (;; rq.dumpAt++)
    {
        const size_t n = rxCkDumpLine((uint16_t)rq.dumpAt, webBuf + at, sizeof(webBuf) - at);
        if (!n) break;
        at += n;
    }
    rq.tx     = webBuf;
    rq.txLeft = at;
    if (!at) rq.dumpAt = -1;
    return at > 0;
}

// One piece of the pending body: as much as the socket buffer takes now, never waiting for it. The
// browser gone, or taking nothing for WEB_TIMEOUT_MS: the rest is dropped (counted in webDropN).
static void webTxStep()
{
    Client& c = *rq.cl;
    if (!c.connected()) { webDropN++; rq.txLeft = 0; return; }
    const int room = c.availableForWrite();
    if (room <= 0)
    {
        if (millis() - rq.txMs > WEB_TIMEOUT_MS) { webDropN++; rq.txLeft = 0; }
        return;
    }
    size_t k = (size_t)room < rq.txLeft ? (size_t)room : rq.txLeft;
    if (k > WEB_TX_PIECE) k = WEB_TX_PIECE;
    const size_t w = c.write((const uint8_t*)rq.tx, k);  // never more than the buffer takes: socketSend() would spin
    if (w == 0) { webDropN++; rq.txLeft = 0; return; }
    rq.tx     += w;
    rq.txLeft -= w;
    rq.txMs    = millis();
    if (!rq.txLeft && rq.dumpAt >= 0) webDumpMore();
}

static void webTxStart(const char* body, size_t len)
{
    rq.tx     = body;
    rq.txLeft = len;
    rq.txMs   = millis();
    webTxStep();                                         // the first piece now; webLoop() sends the rest
}

static void webSend(Client& c, int code, const char* type, const char* body, size_t len)
{
    const char* text = code == 200 ? "OK" : code == 400 ? "Bad Request" : code == 404 ? "Not Found" :
                       code == 409 ? "Conflict" : code == 413 ? "Payload Too Large" : "Error";
    char h[200];
    const int hn = snprintf(h, sizeof(h),
                            "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                            "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                            code, text, type, (unsigned)len);
    if (!webWrite(c, h, hn)) return;
    if (body == webBuf) webTxStart(body, len);           // stays in memory until sent: in pieces from webLoop()
    else webWrite(c, body, len);                         // a short literal: fits the socket buffer, no wait
}

// GET /: the page, from flash. A browser that has this build's page sends its ETag back and gets "304 Not
// Modified"; otherwise the page goes out in pieces from webLoop().
static void webSendPage(Client& c)
{
    char h[260];
    if (webHeaderHas("If-None-Match", webEtag))
    {
        const int hn = snprintf(h, sizeof(h), "HTTP/1.1 304 Not Modified\r\nETag: %s\r\nCache-Control: no-cache\r\n"
                                              "Connection: close\r\n\r\n", webEtag);
        webWrite(c, h, hn);
        return;
    }
    const size_t len = strlen(WEB_PAGE);
    const int hn = snprintf(h, sizeof(h), "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: %u\r\n"
                                          "ETag: %s\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", (unsigned)len, webEtag);
    if (!webWrite(c, h, hn)) return;
    webTxStart(WEB_PAGE, len);
}

static void webSendJson(Client& c, int code, const char* json)
{
    webSend(c, code, "application/json", json, strlen(json));
}

static void webSendError(Client& c, int code, const char* msg)
{
    char j[300];
    char e[200];
    size_t k = 0;
    for (const char* p = msg; *p && k < sizeof(e) - 2; p++) { if (*p == '"' || *p == '\\') e[k++] = '\\'; e[k++] = *p; }
    e[k] = '\0';
    snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"%s\"}", e);
    webErrN++;
    snprintf(webErrLast, sizeof(webErrLast), "%d %s %s: %s", code, rq.method, rq.path, msg);
    webSendJson(c, code, j);
}

// ---------------------------------------------------------------- request helpers
// Value of "name" in a query string / urlencoded body, decoded. False if absent.
static bool formValue(const char* src, const char* name, char* out, size_t outSize)
{
    const size_t nl = strlen(name);
    const char* p = src;
    while (p && *p)
    {
        if (!strncmp(p, name, nl) && p[nl] == '=')
        {
            p += nl + 1;
            size_t k = 0;
            while (*p && *p != '&' && k < outSize - 1)
            {
                if (*p == '+') { out[k++] = ' '; p++; }
                else if (*p == '%' && hexNib(p[1]) >= 0 && hexNib(p[2]) >= 0) { out[k++] = (char)((hexNib(p[1]) << 4) | hexNib(p[2])); p += 3; }
                else out[k++] = *p++;
            }
            out[k] = '\0';
            return true;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
    return false;
}

// Strict integer: the whole text must be a number
static bool parseIntStrict(const char* s, long& v)
{
    if (!*s) return false;
    char* end;
    v = strtol(s, &end, 10);
    return *end == '\0';
}

// Strict decimal number (the UM982 settings): the whole text must be a number
static bool parseNumStrict(const char* s, double& v)
{
    if (!*s) return false;
    char* end;
    v = strtod(s, &end);
    return *end == '\0' && !isnan(v) && !isinf(v);
}

static uint32_t queryAfter()
{
    char v[16];
    long n;
    return (formValue(rq.query, "after", v, sizeof(v)) && parseIntStrict(v, n) && n > 0) ? (uint32_t)n : 0;
}

// ---------------------------------------------------------------- steering off (firmware update)
// Same as Autosteer.ino when AgOpenWeb stops steering: valve / H-bridge off, PWM 0, Keya disabled.
static void steerSafeOff()
{
    watchdogTimer = WATCHDOG_FORCE_VALUE;
    if (steerConfig.CytronDriver) digitalWrite(PWM2_RPWM, steerConfig.IsRelayActiveHigh ? 1 : 0);
    else                          digitalWrite(DIR1_RL_ENABLE, 0);
    pwmDrive = 0;
    if (isKeya) disableKeyaSteer();
    keyaIntendToSteer = false;          // (else motorDrive() sends the Keya, or the tractor's steering, a new "steer")
    motorDrive();
}

static bool autosteerEngaged()
{
    return watchdogTimer < WATCHDOG_THRESHOLD;
}
static bool tractorMoving();   // below, with the firmware update

// ---------------------------------------------------------------- answers
static const char* fixNameOf(int q)
{
    switch (q)
    {
        case 0: return "no fix";   case 1: return "GPS";      case 2: return "DGPS";
        case 4: return "RTK fixed"; case 5: return "RTK float"; default: return "other";
    }
}

// The module's state as one JSON object: the web page (/api/status) and, at 1 Hz, the XIAO
// (zXiao.ino, so its WiFi page can show it). full = also what only the web page shows (the
// steering settings, the start reason, the long texts), so the XIAO's copy stays well below its 3 kB.
FLASHMEM void statusJson(Json& j, uint32_t now, bool full)
{
    j.raw("{");
    j.str("fw", FW_NAME " " FW_VERSION);
    j.str("built", __DATE__ " " __TIME__);
    // The AgOpenWeb settings this firmware takes that others don't, by their codes: AgOpenWeb asks the module for them and
    // unlocks each setting by its code. steerSides = the left / right balance (PGN 251 bytes 10 and 11).
    // Steering through the tractor's own CAN bus does not read it (zTractorCan.ino), so the list is there and empty: with no
    // list AgOpenWeb goes by the firmware's name.
    j.arr(PSTR("aow")); if (!tractorSteer()) j.item(PSTR("steerSides")); j.closeArr();
    j.str("target", otaFlashId);
    j.str("marker", otaMarker);
    j.u("cpuMhz", F_CPU_ACTUAL / 1000000);                 // AiO_WEB 4 Nov 2026: the clock (the IDE's CPU Speed) and the
    j.num("cpuTemp", cpuTemp, 1);                          // chip's temperature, now and the highest since start-up (zSafety.ino)
    j.num("cpuTempMax", cpuTempMax, 1);
    j.bo("cpuHot", cpuHot);
    if (full)
    {   // the firmware's size in the flash and the largest one an update takes, in bytes (zOTA.ino)
        j.u(PSTR("size"), OTA_IMAGE_LEN);
        j.u(PSTR("sizeMax"), OTA_BUFFER_SIZE);
    }
    j.u("up", now / 1000);
    j.bo("rxPass", rxPassOn());                            // the receiver bridge has the loop: steering off (zRxPass.ino)
    {
        char ip[20];
        IPAddress a = Ethernet.localIP();
        snprintf(ip, sizeof(ip), "%u.%u.%u.%u", (unsigned)a[0], (unsigned)a[1], (unsigned)a[2], (unsigned)a[3]);
        j.str("ip", ip);
    }
    {   // the previous firmware kept in the flash (zOTA.ino): "Go back to it" on this page and on the XIAO page
        const char *pf, *pb;
        uint32_t ps;
        if (otaPrevGet(&pf, &pb, &ps)) { j.obj("prev"); j.str("fw", pf); j.str("built", pb); j.u("size", ps); j.close(); }
        else                           { j.key("prev"); j.raw("null"); }
    }

    j.obj("net");
    j.bo("link", Ethernet.linkStatus() == LinkON);
    j.str("mdns", mdnsName);                               // AiO_WEB 7 Nov 2026: the name on the network (zEthernet.ino mdnsStart)
    j.bo("aog", aogLastMs != 0 && now - aogLastMs < STATUS_SILENCE_MS);
    {
        char ip[20];
        snprintf(ip, sizeof(ip), "%u.%u.%u.%u", aogIp[0], aogIp[1], aogIp[2], aogIp[3]);
        j.str("aogIp", ip);
    }
    j.bo("aogWifi", xiaoBridgeWifi());                     // the program is on the XIAO's WiFi (the WiFi bridge, zXiao.ino)
    // the program, from its hello (zStatus.ino)
    j.str("host", hostNow == HOST_AGOPENWEB ? "AgOpenWeb" : hostNow == HOST_AGOPENGPS ? "AgOpenGPS" : hostNow == HOST_OTHER ? "other" : "");
    j.bo("hostBoth", hostBoth());
    {
        uint32_t last = 0;
        for (uint8_t k = 1; k < 4; k++) if (hostLastMs[k] > last) last = hostLastMs[k];
        j.i("helloAgo", hostHellos ? (long)((now - last) / 1000) : -1);
    }
    j.bo("rtcm", ntripRtcm.arriving(now, STATUS_SILENCE_MS));
    j.num("rtcmKB", ntripRtcm.bytes / 1024.0, 1);
    // the RTCM messages, from the program (NTRIP) and from the radio (XBee)
    {
        char t[80];
        j.u("rtcmBps", ntripRtcm.arriving(now, STATUS_SILENCE_MS) ? ntripRtcm.bps : 0);
        j.u("rtcmOk", ntripRtcm.good);
        j.u("rtcmBad", ntripRtcm.bad);
        ntripRtcm.typesText(t, sizeof(t), now);
        j.str("rtcmTypes", t);
        j.bo("radio", radioRtcm.arriving(now, STATUS_SILENCE_MS));
        j.bo(PSTR("radioOff"), wheelOnPort3());       // its port is the wheel's TM171's (Settings tab)
        j.num("radioKB", radioRtcm.bytes / 1024.0, 1);
        j.u("radioBps", radioRtcm.arriving(now, STATUS_SILENCE_MS) ? radioRtcm.bps : 0);
        j.u("radioOk", radioRtcm.good);
        j.u("radioBad", radioRtcm.bad);
        radioRtcm.typesText(t, sizeof(t), now);
        j.str("radioTypes", t);
        // where the last corrections from the network came from: the program (on the cable or on the XIAO's WiFi) or a
        // tractor's module (its radio's), zUdpNtrip.ino, zXiao.ino
        snprintf(t, sizeof(t), "%u.%u.%u.%u", ntripFromIp[0], ntripFromIp[1], ntripFromIp[2], ntripFromIp[3]);
        const bool fromNow = ntripFromIp[0] && statusNtripMessages(now);   // only while its messages arrive
        j.str("rtcmFrom", fromNow ? t : "");
        j.bo("rtcmByModule", fromNow && ntripFromModule);
        j.bo("rtcmViaXiao", fromNow && ntripFromXiao);
        // the radio's shared on the network for an implement's GPS (zUdpNtrip.ino): "on", "held" (corrections from the
        // network arriving too: two bases), "impl" (an implement's GPS shares nothing), "" (nothing from the radio)
        const bool radioOn = radioRtcm.arriving(now, STATUS_SILENCE_MS), shareOn = shareRtcm.arriving(now, STATUS_SILENCE_MS);
        const bool two = statusRadioMessages(now) && statusNtripMessages(now);   // whole RTCM messages from both at once
        j.str("share", implementMode() ? (radioOn ? "impl" : "") : two ? "held" : shareOn ? "on" : "");
        j.bo("twoSources", two);
        j.u("shareOk", shareRtcm.good);
        j.num("shareKB", shareRtcm.bytes / 1024.0, 1);
        j.u("shareBps", shareOn ? shareRtcm.bps : 0);
        j.u("shareHeld", shareHeld);
        j.u("shareFailed", shareFailed);
        j.bo("shareFailing", statusShareFailing(now));        // one not taken in the last 5 s (the page warns then)
    }
    j.close();

    j.obj("gnss");
    const bool ggaOn = ggaMs != 0 && now - ggaMs < STATUS_SILENCE_MS;
    j.bo("gga", ggaOn);
    j.i("fix", ggaOn ? atoi(fixQuality) : -1);
    j.str("fixName", ggaOn ? fixNameOf(atoi(fixQuality)) : "no data");
    j.str("sats", numSats);
    j.str("hdop", HDOP);
    j.str("age", ageDGPS);
    j.num("lat", latitude[0] ? nmeaToDeg(latitude, latNS[0]) : NAN, 7);
    j.num("lon", longitude[0] ? nmeaToDeg(longitude, lonEW[0]) : NAN, 7);
    j.str("alt", altitude);
    j.num("kmh", lastSpeedKmh, 2);
    j.str("speedSrc", speedSource == 'v' ? "VTG" : speedSource == 'p' ? "positions" : "-");
    if (full) j.str("rx", rxTypesLast);                     // the long texts only for the web page
    j.str("model", rxModel);                                // the receiver, as it answered (zReceiver.ino)
    rxTempJson(j);                                          // AiO_WEB 4 Nov 2026: its temperature, "temp" / "tempSt" (zReceiver.ino)
    if (full) { j.str("rxKind", rxKindName()); j.str("rxFw", rxFw); }
    if (full) { j.str("ckH", rxCkHealthName(RXCK_GPS)); j.str("ck2H", rxCkHealthName(RXCK_GPS2)); }   // the data at 460800 (zRxCheck.ino)
    if (full) j.bo("single", rxSingleAntenna());          // one antenna: the page leaves the dual heading card out
    if (full) rxCkStatusJson(j, RXCK_GPS);                // the receiver check's summary (zRxCheck.ino): "ck"

    j.u("crcErr", nmeaCrcErrors);
    j.close();

    j.obj("dual");
    j.bo("hpr", hprMs != 0 && now - hprMs < RECEIVER_SEEN_MS);
    j.bo("ok", epochDual);
    j.i("qf", epochHprQf);
    j.i("lastQf", hprQf);
    j.str("heading", epochDual ? hprHeading : "");
    j.i("why", epochNoDual);
    j.num("antRoll", hprPitch, 2);
    if (full) j.str("raw", hprRawLast);
    j.u("late", hprLateCount);
    j.str("src", dualSrc == 'F' ? "f9p" : dualSrc == 'U' ? "um982" : "");   // AiO_WEB: UM982 HPR or second F9P (zDualF9P.ino)
    if (full) { dualF9pJson(j); rxCkStatusJson(j, RXCK_GPS2); }   // the second F9P: its data, and the receiver check's summary
    if (full && imuType != IMU_NONE) rollCheckJson(j);   // AiO_WEB: the IMU's roll against the antennas' (zRollCheck.ino)
    j.close();

    j.obj("tm");
    j.str("type", imuType == IMU_NONE ? "" : imuName());   // TM171, BNO085 or LSM6DSK320X (zImu.ino)
    j.str("port", imuWhere());
    j.bo("ok", epochTmOk);
    j.bo("seen", TM171DataSeen);
    j.num("roll", RollV.fValue, 2);
    j.num("pitch", PitchV.fValue, 2);
    j.num("yaw", YawV.fValue, 2);
    j.num("out", lastOut, 2);
    j.i("sign", (long)yawSign);
    j.bo("locked", yawSignLocked);
    j.bo("aligned", offsetSeeded);
    j.num("offset", yawOffset, 2);
    j.u("crcErr", imuErrors());
    j.bo("frozen", imuFrozen);                      // AiO_WEB: roll and heading unchanged while driving (zImu.ino imuFreezeCheck)
    j.u("frozenN", imuFrozenCount);
    if (imuType == IMU_TM171 && tm171TempMs && now - tm171TempMs < 10000)    // AiO_WEB: both from its Status Output (TM171.ino)
    {
        j.num("temp", TemperatureV.fValue, 1);
        j.u("qos", qos);                            // the TM171's own quality figure, 0..5 (higher is better)
    }
    // AiO_WEB: the TM171 gyro calibration (TM171.ino)
    j.str("calib", tmCalibName(tmCalibState));
    j.str("calibKind", tmCalibKind == TMC_KIND_INSTALL ? "install" : "gyro");
    j.i("calibLeft", tm171CalibLeft());
    j.i("calibAgo", tmCalibDoneMs ? (long)((now - tmCalibDoneMs) / 1000) : -1);
    j.u("calibN", tmCalibCount);
    if (imuType == IMU_TM171) tm171SettingJson(j);    // "set": the TM171's settings as read (TM171.ino)
    if (full && imuType != IMU_NONE) startDirJson(j); // "sdir": the start direction test (zStartDir.ino)
    j.close();

    j.obj("steer");
    j.num("was", steerAngleActual, 2);
    j.num("set", steerAngleSetPoint, 2);
    j.i("pwm", pwmDisplay);
    j.bo("switchOn", steerSwitch == 0);
    j.bo("active", autosteerEngaged());
    j.bo("moving", tractorMoving());   // the page greys out what is refused then (firmware update, TM171 calibration)
    j.str("motor", tractorSteer() ? PSTR("the tractor's own (CAN)") : isKeya ? "Keya" : steerConfig.IsDanfoss ? "Danfoss" : steerConfig.CytronDriver ? "Cytron" : "IBT2");
    j.num("aogKmh", programKmh(), 1);  // 0 and "no line" once the program is silent (programKmh, Autosteer.ino)
    j.i("guidance", guidanceStatus);
    j.i("line", gpsSpeedUpdateTimer < PROGRAM_KMH_FRESH_MS ? lineDist : 255);   // distance to the guidance line, the lightbar byte (Autosteer.ino)
    j.u("loopMs", loopTimeMs);        // AiO_WEB: the steering loop set, 25 ms (40 Hz) or 10 ms (100 Hz), and
    j.u("loopHz", steerLoopHz);       //   the loop rate measured, Hz (zSafety.ino)
    // zSafety.ino: the WAS reading and its check, the kickout sensor, why it last went off
    j.bo("adc", Autosteer_running);
    j.i("wasRaw", wasRaw);
    j.num("wasV", wasVolts, 2);
    j.bo("wasOut", wasOut);
    j.bo("wasBlock", wasBlock);
    j.bo("wasJump", wasJumpBlock);      // AiO_WEB 19 Nov 2026: blocked by a jump of the angle (zSafety.ino)...
    j.u("wasJumps", wasJumps);          // ...jumps since start-up, the last one in degrees
    j.num("wasJumpDeg", wasJumpDeg, 1);
    j.bo("wasTest", wasTestNeed);       // AiO_WEB 26 Nov 2026: since the jump, the wheels have not answered a test push yet
    j.num("wasStep", wasStepPeak(), 1); // the largest change within 0.15 s, last 10-20 s
    j.bo("wasZero", wasBenchZero());   // angle sent as 0 deg (bench)
    j.bo("wasCheck", cfg.wasCheckOff == 0);
    // (a Keya with "Current Turn" on: the value is its own current, whatever else is ticked in the program)
    j.str("sensor", (isKeya && steerConfig.CurrentSensor) ? "current" : steerConfig.PressureSensor ? "pressure" : steerConfig.CurrentSensor ? "current" : "");
    j.num("sensorV", sensorView, 0);
    j.num("sensorMax", sensorPeakNow(), 0);
    j.i("kick", steerConfig.PulseCountMax);
    j.i("enc", steerConfig.ShaftEncoder ? (long)pulseCount : -1);
    j.str("off", offName(offCause));
    j.i("offAgo", offMs ? (long)((now - offMs) / 1000) : -1);
    j.i("offVal", offValue);
    if (offCause == SO_WHEEL_IMU) j.str(PSTR("offTxt"), wimuStateText((uint8_t)offValue));
    if (offCause == SO_STUCK) j.str(PSTR("offTxt"), steerStuckText());
    if (offCause == SO_TRACTOR) j.str(PSTR("offTxt"), tcanWhyText((uint8_t)offValue));
    if (kickAtRest) j.bo(PSTR("kickRest"), true);   // the kickout sensor is at its limit with autosteer off
    j.bo("wasless", isKeya && !steerConfig.SingleInputWAS && !wasIsImu());   // AiO_WEB: wheel angle from the Keya position
    j.bo("keyaLost", keyaLost);        // AiO_WEB: no Keya heartbeat (KeyaCANBUS.ino)
    j.bo("keyaBlock", keyaBlock);
    j.bo(PSTR("kzKnown"), kzKnown);     // AiO_WEB: a Keya without a WAS, its wheel zero (zKeyaZero.ino)
    j.bo(PSTR("kzBlock"), kzBlock);
    j.bo(PSTR("imuWas"), wasIsImu());   // AiO_WEB: the wheel angle from the wheel IMU (zWheelImu.ino), and why it blocks autosteer
    j.i(PSTR("rxBlock"), rxBlock);      // AiO_WEB: the GPS receiver is being set up (1), done and the steer switch still on (2), with the GPS tool (3)
    if (wasIsImu())
    {
        j.bo(PSTR("imuBlock"), wimuBlock);
        j.str(PSTR("imuWhy"), wimuBlockText());        // "": known, only a steer switch left on is waited for
    }
    tcanJson(j, now);                   // AiO_WEB: a tractor steered through its own CAN bus (zTractorCan.ino), with a brand chosen
    if (full) keyaJson(j);
    if (full) canMonitorJsonShort(j, now);   // AiO_WEB: the CAN bus in short (zCanMonitor.ino)
    if (full) wimuJson(j, now);        // AiO_WEB: the wheel IMU node (zWheelImu.ino)
    j.close();

    if (full)
    {
        // the steering settings the program sent (PGN 252) and its steering configuration
        // (PGN 251), as the Teensy uses them (kept in its EEPROM between starts)
        j.obj("steerCfg");
        j.i("got252", pgn252Ms ? (long)((now - pgn252Ms) / 1000) : -1);
        j.i("got251", pgn251Ms ? (long)((now - pgn251Ms) / 1000) : -1);
        j.i("got247", pgn247Ms ? (long)((now - pgn247Ms) / 1000) : -1);
        j.num("wheelbase", wheelbaseM, 2);
        j.i("aowMaxDeg", aowMaxSteerDeg);     // the program's limits, shown only (main .ino)
        j.i("aowMinKmhX10", aowMinKmhX10);
        j.i("kp", steerSettings.Kp);
        j.i("hiPwm", steerSettings.highPWM);
        j.i("minPwm", steerSettings.minPWM);
        j.i("lowPwm", steerSettings.lowPWM);
        j.i("bal", sideBalance);           // the left / right balance (PGN 251 bytes 10, 11; AutosteerPID.ino)
        j.i("minX", sideMinExtra);
        j.num("counts", steerSettings.steerSensorCounts, 1);
        j.i("offset", steerSettings.wasOffset);
        j.num("ackerman", steerSettings.AckermanFix * 100.0f, 0);
        j.bo("invertWas", steerConfig.InvertWAS);
        j.bo("singleWas", steerConfig.SingleInputWAS);
        j.bo("relayHigh", steerConfig.IsRelayActiveHigh);
        j.bo("motorDir", steerConfig.MotorDriveDirection);
        j.bo("cytron", steerConfig.CytronDriver);
        j.bo("danfoss", steerConfig.IsDanfoss);
        j.bo("sw", steerConfig.SteerSwitch);
        j.bo("btn", steerConfig.SteerButton);
        j.bo("encoder", steerConfig.ShaftEncoder);
        j.bo("pressure", steerConfig.PressureSensor);
        j.bo("current", steerConfig.CurrentSensor);
        j.i("kickMax", steerConfig.PulseCountMax);
        j.bo("yAxis", steerConfig.IsUseY_Axis);
        j.close();

        // why the Teensy started, and its watchdog
        j.obj("boot");
        j.str("why", bootName(bootWhy));
        {
            char t[16];
            snprintf(t, sizeof(t), "0x%02lX", (unsigned long)bootSrsr);
            j.str("srsr", t);
            snprintf(t, sizeof(t), "0x%08lX", (unsigned long)(bootStep ? bootStuckPc : bootFaultPc));
            j.str("addr", (bootWhy == BOOT_CRASH || bootWhy == BOOT_CRASH_WDT || bootStep) ? t : "");
        }
        j.str("step", bootStep ? stepName(bootStep) : "");
        j.bo("wdt", wdtRunning);
        j.bo("wdtOff", cfg.wdtOff != 0);
        j.u("hwMsgs", hwMsgCount);
        j.str("hwMsg", hwMsgLast);
        j.close();
    }

    j.obj("out");
    j.str("mode", outClassicNow() ? "classic" : "standard");     // what is sent now
    j.bo("auto", cfg.outputMode == OUT_AUTO);
    j.i("kind", lastSentKind);
    // AgOpenGPS heading source to use with the classic output: "Dual" for a UM982, "Fix" for F9P / X20P
    j.str("aogSrc", !outClassicNow() ? "" : receiverIsDual() ? "Dual" : (hprPresent ? "" : "Fix"));
    j.i("classicSrc", outClassicNow() && receiverIsDual() ? classicSrc : 0);
    j.u("epochs", epochsSent);
    j.bo("sim", cfg.simMode != 0);           // simulator mode (zHandlers.ino): the GPS is not sent to the program
    j.bo("simHeld", cfg.simMode && simHeld);  // ...and epochs are being held back
    j.u("held", epochsHeld);
    if (full)
    {
        j.arr("lines");
        for (int k = 0; k < SENT_SLOTS; k++) if (lastSent[k][0]) j.item(lastSent[k]);
        j.closeArr();
    }
    j.close();

    j.obj("xiao");
    j.bo("on", gps2XiaoOn());
    j.i("port", cfg.xiaoOff == GPS2_OFF ? 1 : dualF9pOn() ? 2 : 0);   // AiO_WEB: GPS2 port 0 automatic (the XIAO's once it says hello), 1 off, 2 the second F9P's
    j.bo("det", xiaoDetected);
    j.i("helloAgo", xiao.hellos ? (long)((now - xiaoLastHelloMs) / 1000) : -1);
    j.u("hellos", xiao.hellos);
    j.u("to", xiao.toXiao);
    j.u("from", xiao.fromXiao);
    j.i("lastPgn", xiao.lastPgn);
    j.u("crcErr", xiao.crcErr);
    j.u("cut", xiao.cut);
    j.u("drop", xiao.dropTx + xiao.dropBig + xiao.beforeHello);
    j.num("rxKB", xiao.rxBytes / 1024.0, 1);
    j.num("txKB", xiao.txBytes / 1024.0, 1);
    j.u("text", xiao.textLines);
    if (full) j.str("info", xiaoInfo);                        // the XIAO's own JSON (program, WiFi), as text
    j.i("infoAgo", xiaoInfoMs ? (long)((now - xiaoInfoMs) / 1000) : -1);
    // the WiFi bridge (zXiao.ino): 0 free, 1 a program on the cable has the module, 2 the program on the XIAO's WiFi has it
    j.i("bridge", xiaoBridgeState());
    j.u("brIn", xiao.netIn);
    j.u("brOut", xiao.netOut);
    j.u("brDrop", xiao.netOutDrop);
    j.u("brIgn", xiao.netIgnored);
    j.num("brRtcmKB", xiao.rtcmIn / 1024.0, 1);
    j.close();

    implementJson(j, now);                                    // tractor or implement, where the positions go (zImplement.ino)
    if (full) machineJson(j, now);                            // the machine module (Machine tab, zMachine.ino)

    j.raw("}");
}

static void apiStatus(Client& c)
{
    Json j(webBuf, sizeof(webBuf));
    statusJson(j, millis(), true);
    webSendJson(c, 200, webBuf);
}

FLASHMEM static void apiLog(Client& c)
{
    const uint32_t after = queryAfter();
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.u("next", StatusLog.nextSeq);
    j.u("now", millis());
    j.arr("lines");
    const uint32_t first = StatusLog.nextSeq > LOG_LINES ? StatusLog.nextSeq - LOG_LINES : 1;
    for (uint32_t s = (after + 1 > first ? after + 1 : first); s < StatusLog.nextSeq; s++)
    {
        const LogLine& l = StatusLog.lines[s % LOG_LINES];
        if (l.seq != s) continue;
        if (j.n + 2 * LOG_LINE_LEN + 64 > j.cap) break;      // the page asks again for the rest (a quote or a backslash in a line takes two)
        j.open(); j.u("s", l.seq); j.u("t", l.ms); j.str("x", l.text); j.close();
    }
    j.closeArr();
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

FLASHMEM static void settingsJson(Json& j)
{
    j.obj("settings");
    j.i("outputMode", cfg.outputMode);
    j.i("classicNoDual", cfg.classicNoDual);
    j.i("hprAcceptFloat", cfg.hprAcceptFloat);
    j.i("epochWaitMs", cfg.epochWaitMs);
    j.i("tm171SwapRollPitch", cfg.tm171SwapRollPitch);
    j.i("tm171YawSign", cfg.tm171YawSign);
    j.i("xiaoOff", cfg.xiaoOff);
    j.i("wasCheckOff", cfg.wasCheckOff);
    j.i("wdtOff", cfg.wdtOff);
    j.i("umSingle", cfg.umSingle);
    j.i("simMode", cfg.simMode);
    j.i("steerMinKmhX10", cfg.steerMinKmhX10);
    j.i("steerMaxKmh", cfg.steerMaxKmh);
    j.i("softStartX10ms", cfg.softStartX10ms);
    j.i("currentKickX10ms", cfg.currentKickX10ms);
    j.i("steerLoop100", cfg.steerLoop100);
    j.i("role", roleSaved);                   // 0 tractor, 1 implement: saved in its own place, taken at the next start (zSettings.h)
    j.i("ledMode", ledMode);                  // the board LEDs' meanings: 0 AiO 26, 1 old; its own place too, used at once (zLeds.ino)
    j.i(PSTR("port3"), port3);                // the radio port: 0 the correction radio, 1 the wheel's TM171; the same (zSettings.h)
    j.i(PSTR("keyaSoft"), keyaSoft);          // a Keya soft near the set point: 0 off, 1-4 its step; the same (zSettings.h)
    j.i(PSTR("wasFrom"), wasFrom);            // the wheel angle: 0 the WAS, 1 the wheel IMU; its own place too, used at once (zSettings.h)
    j.i(PSTR("tractorBrand"), tractorBrand);  // a tractor steered through its own CAN bus: 0 none, its brand; the same (zSettings.h)
    j.close();
    j.i("roleNow", roleNow);                  // ...and the one running now
    j.bo("saved", cfgFromEeprom);
    j.bo("wdt", wdtRunning);
}

FLASHMEM static void apiSettingsGet(Client& c)
{
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.bo("ok", true);
    settingsJson(j);
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

static void apiSettingsPost(Client& c, const char* body)
{
    WebSettings s = cfg;
    char v[24];
    // the module's role (zSettings.h): not in the settings block and not reset by "defaults"; taken at the next start
    int role = roleSaved;
    if (formValue(body, "role", v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < ROLE_TRACTOR || n > ROLE_IMPLEMENT) { webSendError(c, 400, "invalid value for role"); return; }
        role = (int)n;
    }
    const bool defaults = formValue(body, "defaults", v, sizeof(v)) && !strcmp(v, "1");
    // the LEDs' meanings (zSettings.h): their own place too, but a page setting like the others, so "defaults" resets
    // them (a ledMode sent with "defaults" is not looked at)
    int leds = ledMode;
    if (!defaults && formValue(body, "ledMode", v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < LED_MODE_V26 || n > LED_MODE_OLD) { webSendError(c, 400, "invalid value for ledMode"); return; }
        leds = (int)n;
    }
    // where the wheel angle comes from (zSettings.h): the same. Not while autosteer steers by the one in use
    int from = wasFrom;
    if (!defaults && formValue(body, PSTR("wasFrom"), v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < WAS_FROM_SENSOR || n > WAS_FROM_IMU) { webSendError(c, 400, PSTR("invalid value for wasFrom")); return; }
        from = (int)n;
    }
    if (defaults) from = WAS_FROM_SENSOR;
    // What is wired to the radio port (zSettings.h, README "Wheel IMU"), kept apart too
    int p3 = port3;
    if (!defaults && formValue(body, PSTR("port3"), v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < PORT3_RADIO || n > PORT3_WHEEL_TM171) { webSendError(c, 400, PSTR("invalid value for port3")); return; }
        p3 = (int)n;
    }
    if (defaults) p3 = PORT3_RADIO;
    // a Keya soft near the set point (zSettings.h): the same, but taken while it steers too, as the soft start is
    int soft = defaults ? 0 : (int)keyaSoft;
    if (!defaults && formValue(body, PSTR("keyaSoft"), v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < 0 || n > KEYASOFT_MOST) { webSendError(c, 400, PSTR("invalid value for keyaSoft")); return; }
        soft = (int)n;
    }
    // a tractor steered through its own CAN bus (zSettings.h): the same
    int brand = defaults ? (int)TB_NONE : (int)tractorBrand;
    if (!defaults && formValue(body, PSTR("tractorBrand"), v, sizeof(v)))
    {
        long n;
        if (!parseIntStrict(v, n) || n < TB_NONE || n >= TB_COUNT) { webSendError(c, 400, PSTR("invalid value for tractorBrand")); return; }
        brand = (int)n;
    }
    if ((from != wasFrom || p3 != port3 || brand != tractorBrand) && autosteerEngaged()) { webSendError(c, 409, PSTR("autosteer is engaged - disengage it first")); return; }
    if (defaults) { settingsDefaults(s); leds = LED_MODE_V26; }
    else
    {
        struct Field { const char* name; long lo, hi; void* dst; bool isSigned; } fields[] = {
            {"outputMode",         0, 2,   &s.outputMode,         false},
            {"classicNoDual",      0, 1,   &s.classicNoDual,      false},
            {"hprAcceptFloat",     0, 1,   &s.hprAcceptFloat,     false},
            {"epochWaitMs",        20, 100, &s.epochWaitMs,       false},
            {"tm171SwapRollPitch", 0, 1,   &s.tm171SwapRollPitch, false},
            {"tm171YawSign",       -1, 1,  &s.tm171YawSign,       true},
            {"xiaoOff",            0, 1,   &s.xiaoOff,            false},   // GPS2 port: automatic / off
            {"wasCheckOff",        0, 1,   &s.wasCheckOff,        false},
            {"wdtOff",             0, 1,   &s.wdtOff,             false},
            {"umSingle",           0, 1,   &s.umSingle,           false},   // UM982 antennas (GPS tab, receiver check)
            {"simMode",            0, 1,   &s.simMode,            false},   // simulator mode (zHandlers.ino)
            {"steerMinKmhX10",     1, 30,  &s.steerMinKmhX10,     false},   // steering (Autosteer.ino, AutosteerPID.ino)
            {"steerMaxKmh",        5, 40,  &s.steerMaxKmh,        false},
            {"softStartX10ms",     0, 100, &s.softStartX10ms,     false},
            {"currentKickX10ms",   0, 200, &s.currentKickX10ms,   false},
            {"steerLoop100",       0, 1,   &s.steerLoop100,       false},   // steering loop 40 / 100 Hz (steerLoopApply)
        };
        for (const Field& f : fields)
        {
            if (!formValue(body, f.name, v, sizeof(v))) continue;
            long n;
            if (!parseIntStrict(v, n) || n < f.lo || n > f.hi)
            {
                char e[80];
                snprintf(e, sizeof(e), "invalid value for %s", f.name);
                webSendError(c, 400, e);
                return;
            }
            if (f.isSigned) *(int8_t*)f.dst = (int8_t)n;
            else            *(uint8_t*)f.dst = (uint8_t)n;
        }
    }
    const bool yawChanged  = s.tm171YawSign != cfg.tm171YawSign;
    const bool xiaoChanged = s.xiaoOff != cfg.xiaoOff;
    const bool wasChanged  = s.wasCheckOff != cfg.wasCheckOff;
    const bool wdtChanged  = s.wdtOff != cfg.wdtOff;
    const bool umChanged   = s.umSingle != cfg.umSingle;
    const bool simChanged  = s.simMode != cfg.simMode;
    const bool loopChanged = s.steerLoop100 != cfg.steerLoop100;
    const bool steerChanged = s.steerMinKmhX10 != cfg.steerMinKmhX10 || s.steerMaxKmh != cfg.steerMaxKmh ||
                              s.softStartX10ms != cfg.softStartX10ms || s.currentKickX10ms != cfg.currentKickX10ms || loopChanged;
    cfg = s;
    settingsSave();
    settingsApply(yawChanged);
    if (role != roleSaved)
    {
        roleSave((uint8_t)role);
        if (role == roleNow)
            StatusLog.line("[web] Module role: back to %s, as running now", role == ROLE_IMPLEMENT ? "implement" : "tractor");
        else if (role == ROLE_IMPLEMENT)
            StatusLog.line("[web] Module role: implement from the next start (GPS only: positions to UDP %u, nothing to the program's 9999, no steering, IP .130). Restart the module.", IMPLEMENT_PORT);
        else
            StatusLog.line("[web] Module role: tractor from the next start (steer module, positions to the program's UDP 9999, IP .126, or .120 without an ADS1115). Restart the module.");
    }
    if (leds != ledMode)
    {
        ledModeSave((uint8_t)leds);
        StatusLog.line(ledMode == LED_MODE_OLD ? "[web] Board LEDs: the old meanings (AiO v4 firmware): no orange, GPS green = dual-antenna heading"
                                               : "[web] Board LEDs: the AiO 26 meanings: orange = in between, GPS green = RTK fixed");
    }
    if (soft != keyaSoft)
    {
        keyaSoftSave((uint8_t)soft);
        if (!implementMode())                 // (an implement's GPS steers nothing)
        {
            if (soft) StatusLog.line(PSTR("[web] Keya soft near the set point: its Min To Move comes in over %u.%u deg"), keyaSoftX10() / 10, keyaSoftX10() % 10);
            else      StatusLog.line(PSTR("[web] Keya soft near the set point: off"));
        }
    }
    const bool wheel = wheelOnPort3();
    if (p3 != port3)
    {
        port3Save((uint8_t)p3);
        if (wheelOnPort3() != wheel) wimuPort3Changed();
        if (!implementMode())
            StatusLog.line(wheelOnPort3() ? PSTR("[web] Radio port (Serial3): the wheel's TM171, no correction radio is read there")
                                          : PSTR("[web] Radio port (Serial3): the correction radio, as before"));
    }
    if (from != wasFrom)
    {
        wasFromSave((uint8_t)from);
        wimuFromChanged();
        if (!implementMode())
            StatusLog.line(wasFrom == WAS_FROM_IMU ? PSTR("[web] Wheel angle from the wheel IMU (%s), not the WAS: autosteer blocked until a turn and a straight stretch have set its angle")
                                                   : PSTR("[web] Wheel angle from the WAS again (or a Keya without a WAS): the wheel IMU is only shown"),
                           wheelOnPort3() ? PSTR("the TM171 on the radio port") : PSTR("the node on the CAN bus"));
    }
    if (brand != tractorBrand)
    {
        const bool was = tractorSteer();
        if (was) tcanDrive(0, false);    // the last word to the tractor left: "do not steer"
        tractorSave((uint8_t)brand);
        tcanBegin();
        steerLoopApply();
        if (!was && tractorSteer()) wimuFromChanged();   // (the zeros of the Keya and the wheel IMU: learned again before they steer; a Keya on the bus goes on steering)
        if (!implementMode())
            StatusLog.line(!brand ? PSTR("[web] Tractor's own steering: off, nothing more is sent on its CAN bus")
                         : isKeya ? PSTR("[web] Tractor's own steering: %s chosen, but a Keya is on the CAN bus and steers: nothing is sent to the tractor")
                                  : PSTR("[web] Tractor's own steering: %s, through its CAN bus - the WAS, the wheel IMU and the board's motor output are not used"),
                           tcanBrandName((uint8_t)brand));
    }
    if (loopChanged) steerLoopApply();   // Autosteer.ino: the loop time, the ADS1115 rate, the kickout filters
    if (xiaoChanged) { gps2Begin(); xiaoSettingsChanged(); }   // AiO_WEB: Serial2 at the new speed (zDualF9P.ino)
    // zSafety.ino. An implement's GPS has no WAS check, no simulator mode and no steering (its page does not show them;
    // only Restore defaults changes them there): it says nothing of them
    if (wasChanged && !implementMode())
        StatusLog.line(cfg.wasCheckOff ? "[web] WAS check OFF (bench setting): a broken WAS wire will NOT stop autosteer"
                                       : "[web] WAS check on");
    if (wdtChanged)
    {
        if (!cfg.wdtOff) wdtStart();
        else if (wdtRunning) StatusLog.line("[web] Watchdog switched off: it stops at the next start of the Teensy");
    }
    if (implementMode())                 // an implement's GPS: no operating mode and no WAS check (its page does not show them)
        StatusLog.line("[web] settings saved: float heading %s, epoch wait %u ms, IMU roll/pitch swap %s, yaw %s, GPS2 port %s, watchdog %s",
                       cfg.hprAcceptFloat ? "yes" : "no", cfg.epochWaitMs, cfg.tm171SwapRollPitch ? "yes" : "no",
                       cfg.tm171YawSign == 0 ? "auto" : cfg.tm171YawSign > 0 ? "+1" : "-1", gps2Name(), cfg.wdtOff ? "off" : "on");
    else
        StatusLog.line("[web] settings saved: output %s%s, float heading %s, epoch wait %u ms, IMU roll/pitch swap %s, yaw %s, GPS2 port %s, WAS check %s, watchdog %s",
                       cfg.outputMode == OUT_AUTO ? "automatic" : cfg.outputMode == OUT_CLASSIC ? "classic" : "standard",
                       cfg.outputMode == OUT_AUTO ? (outClassicNow() ? " (now classic)" : " (now standard, AgOpenWeb)") :
                       cfg.outputMode == OUT_CLASSIC ? " ($PAOGI with UM982, $PANDA with F9P / X20P)" : "",
                       cfg.hprAcceptFloat ? "yes" : "no", cfg.epochWaitMs, cfg.tm171SwapRollPitch ? "yes" : "no",
                       cfg.tm171YawSign == 0 ? "auto" : cfg.tm171YawSign > 0 ? "+1" : "-1", gps2Name(),
                       cfg.wasCheckOff ? "OFF" : "on", cfg.wdtOff ? "off" : "on");
    if (umChanged)
        StatusLog.line(cfg.umSingle ? "[web] UM982 with one antenna: no dual-antenna heading on the page, AgOpenGPS settings ConfigUM982S.txt"
                                    : "[web] UM982 with two antennas: AgOpenGPS settings ConfigUM982D.txt");
    if (simChanged && !implementMode())
        StatusLog.line(cfg.simMode ? "[web] Simulator mode ON (for the program's simulator only): the GPS is not sent to the program"
                                   : "[web] Simulator mode off: the GPS goes to the program again");
    if (steerChanged && !implementMode())
        StatusLog.line("[web] Steering: minimum %u.%u km/h, maximum %u km/h, soft start %u ms (0 = off), kickout delay %u ms, loop %u Hz",
                       cfg.steerMinKmhX10 / 10, cfg.steerMinKmhX10 % 10, cfg.steerMaxKmh,
                       (unsigned)cfg.softStartX10ms * 10, (unsigned)cfg.currentKickX10ms * 10, cfg.steerLoop100 ? 100u : 40u);
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.bo("ok", true);
    settingsJson(j);
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

static void apiUm982Post(Client& c, const char* body)
{
    char cmd[128];
    if (!formValue(body, "cmd", cmd, sizeof(cmd))) { webSendError(c, 400, "no command"); return; }
    // trim, printable ASCII only
    char* p = cmd;
    while (*p == ' ') p++;
    size_t n = strlen(p);
    while (n && p[n - 1] == ' ') p[--n] = '\0';
    if (n == 0 || n > 120) { webSendError(c, 400, "empty or too long command"); return; }
    if (umQuiet()) { webSendError(c, 409, "busy: the page is reading or writing the UM982 settings"); return; }
    if (rxCkBusy(RXCK_GPS)) { webSendError(c, 409, "busy: the receiver check is running"); return; }
    for (size_t k = 0; k < n; k++) if ((uint8_t)p[k] < 0x20 || (uint8_t)p[k] > 0x7E) { webSendError(c, 400, "invalid character"); return; }
    rxReplyStartCapture();
    SerialGPS->print(p);
    SerialGPS->print("\r\n");
    StatusLog.line("[web] UM982 <- %s", p);
    webSendJson(c, 200, "{\"ok\":true}");
}

FLASHMEM static void apiUm982Get(Client& c)
{
    const uint32_t after = queryAfter();
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.u("next", rxReplyNextSeq);
    j.arr("lines");
    const uint32_t first = rxReplyNextSeq > RX_REPLY_LINES ? rxReplyNextSeq - RX_REPLY_LINES : 1;
    for (uint32_t s = (after + 1 > first ? after + 1 : first); s < rxReplyNextSeq; s++)
    {
        const RxReply& r = rxReplies[s % RX_REPLY_LINES];
        if (r.seq == s) j.item(r.text);
    }
    j.closeArr();
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

// the receiver (zReceiver.ino): what it is, and the u-blox and UM982 settings
static void apiGpsGet(Client& c)
{
    Json j(webBuf, sizeof(webBuf));
    receiverJson(j);
    webSendJson(c, 200, webBuf);
}

// "from" of the address, a row number (unsigned 32-bit, as wimuCsv() and canLogText() count them): false for anything
// else. Not there: 0, the oldest row
FLASHMEM static bool webRowFrom(uint32_t& from)
{
    char v[16];
    uint64_t f = 0;
    from = 0;
    if (!formValue(rq.query, "from", v, sizeof(v))) return true;
    if (v[0] == '\0' || strlen(v) == sizeof(v) - 1) return false;   // (as long as v holds: maybe cut short)
    for (const char* p = v; *p; p++)
    {
        if (*p < '0' || *p > '9') return false;
        if ((f = f * 10 + (uint64_t)(*p - '0')) > 0xFFFFFFFFull) return false;
    }
    from = (uint32_t)f;
    return true;
}

// GET /api/wimu?from=N: the wheel IMU's history (zWheelImu.ino) as CSV lines, from row N on, 120 at most. The
// first line, "next,<row>" (always 16 bytes), says which row to ask for next: the page asks until no line comes and
// saves them as one file; a "next" below the row it asked for means the module restarted meanwhile (the file is cut
// short). A "from" that is not a row number: 400. Through the XIAO too (webBuf goes out in pieces from webLoop()).
FLASHMEM static void apiWimu(Client& c)
{
    uint32_t from;
    if (!webRowFrom(from)) { webSendError(c, 400, PSTR("invalid value for from")); return; }
    uint32_t next = 0;
    const size_t head = 16;
    const size_t n = wimuCsv(from, webBuf + head, sizeof(webBuf) - head, &next);
    char first[24];
    snprintf(first, sizeof(first), "next,%010lu\n", (unsigned long)next);
    memcpy(webBuf, first, head);                         // (without its '\0': the rows follow)
    webSend(c, 200, "text/plain; charset=utf-8", webBuf, head + n);
}

// GET /api/rxdump: the settings "Read all settings" found different from the factory defaults, as a u-center
// configuration file (the form of the AOGConfigOMatic files; zRxCheck.ino). It can be longer than webBuf: webLoop()
// sends it in pieces, webBuf filled again with the lines that follow (webDumpMore). Written here in one go, a browser
// slow to take it held the loop, and the steering with it, for up to WEB_TIMEOUT_MS at a time.
FLASHMEM static void apiRxDump(Client& c)
{
    if (!rxCkDumpReady()) { webSend(c, 404, "text/plain", "No settings read yet", 20); return; }
    size_t total = 0;
    for (uint16_t i = 0;; i++) { const size_t n = rxCkDumpLine(i, webBuf, sizeof(webBuf)); if (!n) break; total += n; }
    char h[160];
    const int hn = snprintf(h, sizeof(h), "HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\nContent-Length: %u\r\n"
                            "Cache-Control: no-store\r\nConnection: close\r\n\r\n", (unsigned)total);
    if (!webWrite(c, h, hn)) return;
    rq.dumpAt = 0;
    if (webDumpMore()) webTxStart(rq.tx, rq.txLeft);
}

static void apiGpsPost(Client& c, const char* body)
{
    char act[16], v[16];
    if (!formValue(body, "act", act, sizeof(act))) { webSendError(c, 400, "no action"); return; }
    const char* err = nullptr;
    // the receiver check (zRxCheck.ino): ckcheck / ckscan / ckbaud / ckload, port=0 (GPS) or 1 (second F9P),
    // um=d / s (UM982: two antennas / one)
    if (!strncmp(act, "ck", 2))
    {
        const uint8_t port = formValue(body, "port", v, sizeof(v)) && !strcmp(v, "1") ? RXCK_GPS2 : RXCK_GPS;
        const uint8_t um = formValue(body, "um", v, sizeof(v)) && !strcmp(v, "s") ? 1 : 0;
        // the search, the speed change and the load stop the GPS data for a while
        if (strcmp(act, "ckcheck") && strcmp(act, "ckdump") && autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        err = rxCkStart(act + 2, port, um);
        if (err) { webSendError(c, !strcmp(err, "busy") ? 409 : 400, err); return; }
        webSendJson(c, 200, "{\"ok\":true}");
        return;
    }
    if (rxCkBusy(RXCK_GPS)) { webSendError(c, 409, "busy"); return; }     // the receiver check has the receiver
    if (!strcmp(act, "identify"))
    {
        receiverIdentifyAgain();
        StatusLog.println("[web] GPS receiver: asked again what it is");
    }
    else if (!strcmp(act, "read")) err = ubxStartRead();
    else if (!strcmp(act, "ubxon"))
    {
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        err = ubxOutputOn();
    }
    else if (!strcmp(act, "umread")) err = umStartRead();
    else if (!strcmp(act, "umwrite"))
    {
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        umWriteBegin();
        for (uint8_t i = 0; i < umItemCount() && !err; i++)
        {
            if (!formValue(body, umItemName(i), v, sizeof(v))) continue;
            double x;
            if (!parseNumStrict(v, x)) err = "invalid value";
            else err = umWriteAdd(i, x);
        }
        if (!err) err = umWriteGo();
    }
    else if (!strcmp(act, "write"))
    {
        // changing the receiver while steering could stop its output for a moment
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        // (a write under way reads its list again when the flash refuses it: a second one, refused, put its own in there)
        if (receiverBusy()) { webSendError(c, 409, "busy"); return; }
        ubxWriteBegin();
        for (uint8_t i = 0; i < ubxItemCount() && !err; i++)
        {
            if (!formValue(body, ubxItemName(i), v, sizeof(v))) continue;
            long n;
            if (!parseIntStrict(v, n)) err = "invalid value";
            else err = ubxWriteAdd(i, n);
        }
        if (!err) err = ubxWriteGo();
    }
    else err = "unknown action";
    if (err) { webSendError(c, !strcmp(err, "busy") ? 409 : 400, err); return; }
    webSendJson(c, 200, "{\"ok\":true}");
}

static void restartTeensy()
{
    if (rq.viaXiao) xiaoWebFlush();                        // the answer through the XIAO (zXiao.ino)
    netDelay(300);                                         // let the answer leave
    SCB_AIRCR = 0x05FA0004;
    for (;;) {}
}

// A refused update is answered only once the browser has sent the whole file: an answer while it is still
// sending cuts the connection, and the page could only say "the connection failed" instead of why. The rest of
// the file is read and dropped from webLoop(), a piece per pass (webDrainStep), so the steering loop goes on
// meanwhile. (It was read here in one go: refused because autosteer was on, the loop stopped for the whole
// upload, 10 s for a 2 MB .hex, with the outputs as they were. Teensy harness, update-while-steering.)
static void otaRefuse(Client& c, int code, const char* why, uint32_t got)
{
    StatusLog.line("[web] firmware update REFUSED: %s (old firmware kept)", why);
    if (rq.contentLength <= 8000000 && got < rq.contentLength && c.connected())
    {
        rq.drainLeft = rq.contentLength - got;
        rq.drainMs   = rq.drainStartMs = millis();
        rq.drainCode = code;
        rq.drainWhy  = why;                                // a literal (zOTA.ino's errors too): still there later
        return;
    }
    webSendError(c, code, why);
}

// The firmware update: takes over the loop until the whole file is in (or fails).
// pre/preLen = the first body bytes, already read with the headers.
// Is the tractor moving? (the firmware update and the TM171 calibration refuse to start then)
// Moving: the program's speed, or the receiver's with RTK. Without RTK a receiver standing still
// gives a few km/h of noise (a UM982 with a GPS fix on the bench: 2.7 km/h).
// Not checked on a bench: the simulator mode on, or a wheel angle that a tractor does not give (the
// WAS voltage out of range - no WAS - or an angle beyond the WAS map, +-50 deg). A Keya used as the
// WAS (or the wheel IMU) has no WAS voltage: only its angle counts. The program's simulator gives a speed there.
static bool tractorMoving()
{
    const bool keyaWas = wasIsImu() || tractorSteer() || (isKeya && !steerConfig.SingleInputWAS);   // (or the wheel IMU, zWheelImu.ino, or the tractor's own steering)
    const bool angleOdd = (!keyaWas && wasOut) ||
                          ((keyaWas || wasVoltsOk()) && (steerAngleActual < inputWAS[0] || steerAngleActual > inputWAS[WAS_MAP_N - 1]));
    const bool bench = cfg.simMode || angleOdd;
    const bool rtk = fixQuality[0] == '4' || fixQuality[0] == '5';
    return !bench && ((rtk && lastSpeedKmh > OTA_MAX_KMH) || programKmh() > OTA_MAX_KMH);   // the program's while it still arrives
}

// ---------------------------------------------------------------- the receiver bridge (zRxPass.ino)
// u-center on a PC talks to the receiver through the module, to install new firmware in it without opening the box.
static const uint32_t RXPASS_BAUDS[] = { 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };
#define RXPASS_GPS2_WAIT_MS 12000    // a XIAO on GPS2 says hello within this after start-up (none for 10 s = gone, zXiao.ino)

FLASHMEM static bool rxPassBaudOk(uint32_t b)
{
    for (uint32_t x : RXPASS_BAUDS) if (x == b) return true;
    return false;
}

// Why the bridge cannot start on port now (nullptr: it can)
FLASHMEM static const char* rxPassWhyNot(uint8_t port)
{
    if (rq.viaXiao)         return "through the XIAO: open this page on the network cable (the PC connects there too)";
    if (autosteerEngaged()) return "autosteer is engaged - disengage it first";
    if (tractorMoving())    return "the tractor is moving - stop first (on a bench, switch simulator mode on)";
    if (port == RXCK_GPS2 && cfg.xiaoOff == GPS2_OFF) return "the GPS2 port is switched off (Settings, GPS2 port)";
    if (port == RXCK_GPS2 && (xiaoDetected || xiao.hellos)) return "a XIAO is on the GPS2 port (it said hello), not a receiver";
    if (port == RXCK_GPS2 && millis() < RXPASS_GPS2_WAIT_MS) return "the GPS2 port is still being checked (a XIAO says hello in the first seconds) - wait a moment";
    if (rxCkBusy(port))     return "a receiver check is running on that port - wait for it to end";
    if (port == RXCK_GPS && receiverBusy()) return "a read or write of the receiver's settings is running - wait for it to end";
    if (port == RXCK_GPS && passThroughGPS) return "the program's GPS tool has the receiver (AgIO over USB) - close it first";
    if (tmCalibBusy())      return "a TM171 calibration is running - wait for it to end";   // (the bridge takes the loop)
    return nullptr;
}

// GET /api/rxpass: the bridge's state, and why it cannot start
FLASHMEM static void apiRxPassGet(Client& c)
{
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    rxPassJson(j);
    if (!rxPassOn())
    {
        const char* w = rxPassWhyNot(RXCK_GPS);
        const char* w2 = rxPassWhyNot(RXCK_GPS2);
        j.str("why", w ? w : "");
        j.str("why2", w2 ? w2 : "");
        j.str("gps2", xiaoDetected || xiao.hellos ? "xiao" : dualF9pOn() ? "f9p" : "none");
    }
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

// POST /api/rxpass act=start port=0|1 baud=N (N: the speed for a plain TCP connection) / act=baud baud=N / act=stop
FLASHMEM static void apiRxPassPost(Client& c, const char* body)
{
    char act[8], v[12];
    if (!formValue(body, "act", act, sizeof(act))) { webSendError(c, 400, "no action"); return; }
    long b = 460800;
    const bool hasBaud = formValue(body, "baud", v, sizeof(v));
    if (hasBaud && (!parseIntStrict(v, b) || !rxPassBaudOk((uint32_t)b)))
    {
        webSendError(c, 400, "speed not allowed");
        return;
    }
    if (!strcmp(act, "stop"))
    {
        if (!rxPassOn()) { webSendError(c, 409, "the bridge is not on"); return; }
        webSendJson(c, 200, "{\"ok\":true}");
        c.stop();
        rxPassEnd("Stop on the web page");                 // the Teensy restarts
        return;
    }
    if (!strcmp(act, "baud"))
    {
        if (!rxPassOn()) { webSendError(c, 409, "the bridge is not on"); return; }
        if (!hasBaud) { webSendError(c, 400, "no speed"); return; }
        if (!rxPassRawBaud((uint32_t)b)) { webSendError(c, 409, "the speed changes before are still going on - try again"); return; }
        webSendJson(c, 200, "{\"ok\":true}");
        return;
    }
    if (strcmp(act, "start")) { webSendError(c, 400, "unknown action"); return; }
    if (rxPassOn()) { webSendError(c, 409, "the bridge is on already"); return; }
    if (!formValue(body, "port", v, sizeof(v)) || (strcmp(v, "0") && strcmp(v, "1"))) { webSendError(c, 400, "port: 0 (GPS) or 1 (GPS2)"); return; }
    const uint8_t port = !strcmp(v, "1") ? RXCK_GPS2 : RXCK_GPS;
    const char* why = rxPassWhyNot(port);
    if (why) { webSendError(c, 409, why); return; }
    steerSafeOff();                                        // as the firmware update: the loop is the bridge's now
    why = rxPassStart(port, (uint32_t)b);
    if (why) { webSendError(c, 500, why); return; }
    webSendJson(c, 200, "{\"ok\":true}");
}

// GET (or POST) /goform/setPortConfig?portNum=N&baudRate=B&...: u-blox's update program (ubxfwupdate, u-center) given
// -p <address>:2218 takes the address for one of u-blox's network serial servers. It connects to the TCP port and asks
// the server's web page for the port's speed this way, at every speed change of the update. Here it is the speed of a
// plain TCP connection (port 2218), as the card's. portNum names the TCP port (17 for 2218) and must be there: another
// one is refused (2217 wants a COM port program, which doubles 0xFF; ubxfwupdate on its own does not). The fields come
// in the query, or in a POST's form body. While a PC is on the bridge only that PC may ask (zRxPass.ino rxPassIsPc).
// portEnable and listenEnable: not needed.
FLASHMEM static void apiSetPortConfig(Client& c, const char* body)
{
    char v[12];
    long b = 0;
    const auto field = [&](const char* name) { return formValue(rq.query, name, v, sizeof(v)) || formValue(body, name, v, sizeof(v)); };
    if (!field("portNum") || strcmp(v, "17"))
    {
        webSendError(c, 400, "give u-blox's update program the port 2218 (plain TCP)");
        return;
    }
    if (!field("baudRate") || !parseIntStrict(v, b) || !rxPassBaudOk((uint32_t)b))
    {
        webSendError(c, 400, "speed not allowed");
        return;
    }
    if (!rxPassOn()) { webSendError(c, 409, "the receiver bridge is not on (GPS tab): start it first"); return; }
    if (rq.viaXiao || !rxPassIsPc(webFrom)) { webSendError(c, 409, "another PC is on the receiver bridge"); return; }
    StatusLog.line("[web] receiver bridge: u-blox's update program asks for %ld baud (as a u-blox network serial server)", b);
    if (!rxPassRawBaud((uint32_t)b)) { webSendError(c, 409, "the speed changes before are still going on - try again"); return; }
    webSend(c, 200, "text/plain", "OK", 2);
}

// GET /api/can: what is heard on the CAN bus, by identifier (zCanMonitor.ino). GET /api/can?from=N: the frames one by one
// from number N on, for the page's recording (canLogText). POST /api/can act=clear: the table afresh.
FLASHMEM static void apiCanGet(Client& c)
{
    char v[2];
    if (formValue(rq.query, "from", v, sizeof(v)))
    {
        uint32_t from;
        if (!webRowFrom(from)) { webSendError(c, 400, PSTR("invalid value for from")); return; }
        webSend(c, 200, "text/plain; charset=utf-8", webBuf, canLogText(from, webBuf, sizeof(webBuf)));
        return;
    }
    Json j(webBuf, sizeof(webBuf));
    canMonitorJson(j, millis());
    webSendJson(c, 200, webBuf);
}

FLASHMEM static void apiCanPost(Client& c, const char* body)
{
    char act[12];
    if (!formValue(body, "act", act, sizeof(act))) { webSendError(c, 400, PSTR("no act")); return; }
    if (!strcmp(act, PSTR("clear"))) canMonitorClear();
    else { webSendError(c, 400, PSTR("unknown act")); return; }
    webSendJson(c, 200, "{\"ok\":true}");
}

// POST /api/keya act=zero: a Keya without a WAS, "The wheels are straight now" (zKeyaZero.ino), only with autosteer off
FLASHMEM static void apiKeyaPost(Client& c, const char* body)
{
    char act[12];
    if (!formValue(body, "act", act, sizeof(act))) { webSendError(c, 400, PSTR("no act")); return; }
    if (strcmp(act, PSTR("zero"))) { webSendError(c, 400, PSTR("unknown act")); return; }
    if (autosteerEngaged()) { webSendError(c, 409, PSTR("autosteer is engaged - disengage it first")); return; }
    const char* why = "";
    if (!keyaZeroSetNow(&why)) { webSendError(c, 409, why); return; }
    webSendJson(c, 200, "{\"ok\":true}");
}

// POST /api/imu act=calib (TM171 gyro calibration, RAM) / act=install (new install calibration, flash) /
// act=calibstop (TM171.ino) / act=rollrelearn (the roll check learns again, zRollCheck.ino) /
// act=startdir&on=1|0 (the start direction test, zStartDir.ino)
static void apiImuPost(Client& c, const char* body)
{
    char act[16];
    if (!formValue(body, "act", act, sizeof(act))) { webSendError(c, 400, "no act"); return; }
    if (!strcmp(act, "calib") || !strcmp(act, "install"))
    {
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        if (tractorMoving())    { webSendError(c, 409, "the tractor is moving - stop first (on a bench, switch simulator mode on)"); return; }
        const char* why = "";
        if (!tm171CalibStart(act[0] == 'i' ? TMC_KIND_INSTALL : TMC_KIND_GYRO, &why)) { webSendError(c, 409, why); return; }
    }
    else if (!strcmp(act, "calibstop")) tm171CalibStop("web page");
    else if (!strcmp(act, "rollrelearn")) rollCheckRelearn();   // only a warning learns again: allowed while steering
    else if (!strcmp(act, "startdir"))               // it only measures and logs: allowed while steering
    {
        char v[4];
        if (!formValue(body, "on", v, sizeof(v)) || (strcmp(v, "1") && strcmp(v, "0"))) { webSendError(c, 400, "on=1 or on=0"); return; }
        startDirSet(v[0] == '1');
    }
    else if (!strcmp(act, "setread"))
    {
        if (imuType != IMU_TM171) { webSendError(c, 409, "no TM171 found"); return; }
        tm171SettingRead();
    }
    else if (!strcmp(act, "setwrite"))
    {
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        char v[12];
        TmSetForm f;
        auto flag = [&](const char* n) { return formValue(body, n, v, sizeof(v)) && !strcmp(v, "1"); };
        auto num  = [&](const char* n, long dflt) { return formValue(body, n, v, sizeof(v)) ? atol(v) : dflt; };
        f.mag = flag("mag"); f.gyroErr = flag("gyroErr"); f.selfAdapt = flag("selfAdapt"); f.status = flag("status"); f.save = flag("save");
        const long boot = num("boot", 0), acc = num("accGain", 210), mg = num("magGain", 100), odr = num("odr", 25);
        if (boot < 0 || boot > 2 || acc < 0 || acc > 65535 || mg < 0 || mg > 65535 || odr < 0 || odr > 65535)
        { webSendError(c, 400, "value out of range"); return; }
        f.boot = (uint8_t)boot; f.accGain = (uint16_t)acc; f.magGain = (uint16_t)mg; f.odr = (uint16_t)odr;
        f.baud100 = 0;                                   // the baud rate is not changed from the form
        const char* why = "";
        if (!tm171SettingWrite(f, &why)) { webSendError(c, 409, why); return; }
    }
    else if (!strcmp(act, "fixsetup"))               // the AgOpenGPS set-up + 115200, saved to flash
    {
        if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
        const char* why = "";
        if (!tm171FixSetup(&why)) { webSendError(c, 409, why); return; }
    }
    else { webSendError(c, 400, "unknown act"); return; }
    webSendJson(c, 200, "{\"ok\":true}");
}

static void apiOta(Client& c, const uint8_t* pre, size_t preLen)
{
    char v[8];
    const bool force = formValue(rq.query, "force", v, sizeof(v)) && !strcmp(v, "1");
    if (autosteerEngaged())                                    { otaRefuse(c, 409, "autosteer is engaged - disengage it first", preLen); return; }
    if (tractorMoving())
    {
        otaRefuse(c, 409, "the tractor is moving - stop first (on a bench, switch simulator mode on)", preLen);
        return;
    }
    if (rq.contentLength < 1000 || rq.contentLength > 8000000) { otaRefuse(c, 400, "no file, or file size not plausible", preLen); return; }

    steerSafeOff();
    StatusLog.line("[web] firmware update: receiving %lu bytes, steering off", (unsigned long)rq.contentLength);
    const char* err = otaBegin();
    if (!err) err = otaFeed(pre, preLen);
    uint32_t got = preLen, last = millis(), dropped = 0;
    static uint8_t buf[2048];
    loopStep = 20;                                         // for the watchdog report (zSafety.ino)
    while (!err && got < rq.contentLength)
    {
        wdtFeed();
        netPoll();                                         // the network stack (zNet.h): ACKs, window
        dropped += netDropUdp();                           // what the program sends meanwhile: dropped, so the stack's
                                                           // memory stays free for the file (zEthernet.ino)
        const int n = c.available();
        if (n > 0)
        {
            const int r = c.read(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf));
            if (r > 0)
            {
                err = otaFeed(buf, r);
                got += r;
                last = millis();
            }
        }
        else if (!c.connected())              err = "connection lost during the upload";
        else if (millis() - last > 15000)     err = "upload stopped (timeout)";
        else                                  netDelay(1);
    }
    if (dropped) StatusLog.line("[web] firmware update: %lu network packets dropped while the file came in", (unsigned long)dropped);
    uint32_t size = 0;
    if (!err) err = otaFinish(force, &size);
    if (err) { otaRefuse(c, 400, err, got); gnssFlushAfterSetup(); return; }   // (the positions of before it are not sent as now)
    StatusLog.line("[web] firmware update: %lu bytes checked, installing and restarting", (unsigned long)size);
    char j[160];
    snprintf(j, sizeof(j), "{\"ok\":true,\"size\":%lu}", (unsigned long)size);
    webSendJson(c, 200, j);
    netDelay(400);                                         // let the answer leave
    c.stop();
    netDelay(100);
    otaInstall(size);                                      // does not return
}

// POST /api/revert: the previous firmware kept in the flash (zOTA.ino) back over the running one. The same
// conditions as an update, and no file: the Teensy has it already.
static void apiRevert(Client& c)
{
    if (autosteerEngaged()) { webSendError(c, 409, "autosteer is engaged - disengage it first"); return; }
    if (tractorMoving())    { webSendError(c, 409, "the tractor is moving - stop first (on a bench, switch simulator mode on)"); return; }
    const char* err = otaRevertCheck();
    if (err) { StatusLog.line("[web] going back to the previous firmware REFUSED: %s", err); webSendError(c, 409, err); return; }
    const char *pf, *pb;
    uint32_t ps = 0;
    otaPrevGet(&pf, &pb, &ps);
    steerSafeOff();
    StatusLog.line("[web] going back to the previous firmware: %s, built %s (%lu bytes), installing and restarting, steering off",
                   pf, pb, (unsigned long)ps);
    webSendJson(c, 200, "{\"ok\":true}");
    netDelay(400);                                         // let the answer leave
    c.stop();
    netDelay(100);
    otaRevertInstall();                                    // does not return
}

// ---------------------------------------------------------------- request handling
// The XIAO opened a new request while this one was still on (it is done with this one): over, with no answer
FLASHMEM void webXiaoDropped()
{
    if (!rq.active || rq.cl != &xiaoWeb) return;
    rq.active = false;
    rq.txLeft = 0;
    rq.drainLeft = 0;
    webDropN++;
}

static void webFinish()
{
    rq.cl->stop();
    rq.active = false;
    rq.txLeft = 0;
    rq.drainLeft = 0;
}

// The request is answered: close it, unless its body is still going out in pieces, or a refused upload is still
// coming in (webLoop() closes it then)
static void webDone()
{
    if (!rq.txLeft && !rq.drainLeft) webFinish();
}

// A refused upload (otaRefuse): what has come of its body is read and dropped, never waiting for more; the answer
// once it is all in, or 5 s after the last bytes, or never when the browser has gone. And WEB_DRAIN_MAX_MS after
// the refusal at the latest: the page's other requests wait for this one (one request at a time), and a file
// that trickles in at a few bytes/s would hold the page for as long as it liked.
static void webDrainStep()
{
    Client& c = *rq.cl;
    static uint8_t drop[2048];
    for (int i = 0; i < 8 && rq.drainLeft; i++)          // up to 16 KB per pass of loop()
    {
        const int n = c.available();
        if (n <= 0) break;
        const int r = c.read(drop, n < (int)sizeof(drop) ? n : (int)sizeof(drop));
        if (r <= 0) break;
        rq.drainLeft = (uint32_t)r < rq.drainLeft ? rq.drainLeft - (uint32_t)r : 0;
        rq.drainMs   = millis();
    }
    if (rq.drainLeft && c.connected() && millis() - rq.drainMs < 5000 &&
        millis() - rq.drainStartMs < WEB_DRAIN_MAX_MS) return;                    // more to come
    rq.drainLeft = 0;
    if (c.connected()) webSendError(c, rq.drainCode, rq.drainWhy);
    webFinish();
}

// GET /api/diag: the firmware's own state, for the report (web page, Firmware tab)
FLASHMEM static void apiDiag(Client& c)
{
    const uint32_t now = millis();
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.str("fw", FW_NAME " " FW_VERSION);
    j.str("built", __DATE__ " " __TIME__);
#ifdef TEENSYDUINO
    j.i("teensyduino", TEENSYDUINO);
#endif
    j.u("upMs", now);
    j.obj("ram");
#if defined(__IMXRT1062__)
    extern unsigned long _heap_end, _ebss;
    extern char* __brkval;
    char here;
    j.i("heapFree", (long)((char*)&_heap_end - __brkval));     // RAM2 (malloc / DMAMEM)
    j.i("stackFree", (long)(&here - (char*)&_ebss));           // RAM1, between the variables and the stack
#endif
    j.close();
    j.obj("cpu");                                              // AiO_WEB 4 Nov 2026: the clock and the chip's temperature (zSafety.ino)
    j.u("mhz", F_CPU_ACTUAL / 1000000);
    j.num("temp", cpuTemp, 1);
    j.num("tempMax", cpuTempMax, 1);
    j.close();
    j.obj("loop");
    j.u("n", loopCount);
    j.u("maxUs", loopMaxUs);
    j.u("max5sUs", loopMax5Us);
    j.u("hz", loopHz);                                         // loop rate (Hz), last whole 5 s window
    j.arr("steps");                                            // where the time goes (zSafety.ino loopAt)
    for (uint8_t k = 0; k < LOOP_STEPS; k++)
    {
        if (loopStepAvgUs[k] == 0 && loopStepMaxUs[k] == 0) continue;
        j.open(); j.u("s", k); j.str("name", k ? stepName(k) : "other"); j.u("avgUs", loopStepAvgUs[k]); j.u("maxUs", loopStepMaxUs[k]); j.close();
    }
    j.closeArr();
    j.close();
    j.obj("web");
    j.u("req", webReqN);
    j.u("err", webErrN);
    j.u("drop", webDropN);
    j.str("lastErr", webErrLast);
    j.u("viaXiao", xiao.webReq);                               // requests through the XIAO (zXiao.ino)
    j.u("viaXiaoBroken", xiao.webBroken);
    j.close();
    j.u("logLines", StatusLog.nextSeq - 1);
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

// GET /api/note: the installation note (zSettings.ino, EEPROM). POST /api/note: the body is the new text itself (plain
// text, not a form), up to NOTE_MAX bytes; control characters other than tabs and line breaks are refused.
FLASHMEM static void apiNoteGet(Client& c)
{
    Json j(webBuf, sizeof(webBuf));
    j.raw("{");
    j.bo("ok", true);
    j.str("note", cfgNote);
    j.u("max", NOTE_MAX);
    j.raw("}");
    webSendJson(c, 200, webBuf);
}

static void apiNotePost(Client& c, const char* body)
{
    const size_t n = rq.contentLength;
    if (n > NOTE_MAX) { webSendError(c, 413, "the note is too long (the limit counts bytes: an accented letter is 2)"); return; }
    if (!noteSave(body, n)) { webSendError(c, 400, "the note has characters that cannot be kept"); return; }
    StatusLog.line("[web] installation note saved (%u bytes)", (unsigned)n);
    apiNoteGet(c);
}

static void webDispatch()
{
    webReqN++;
    Client& c = *rq.cl;
    const bool get = !strcmp(rq.method, "GET"), post = !strcmp(rq.method, "POST");
    const char* body = rq.bodyAt >= 0 ? rq.head + rq.bodyAt : "";
    // the receiver bridge has the loop and the receiver: only its own POSTs and a restart (zRxPass.ino)
    if (post && rxPassOn() && strcmp(rq.path, "/api/rxpass") && strcmp(rq.path, "/api/reboot") && strcmp(rq.path, "/goform/setPortConfig"))
        webSendError(c, 409, "the receiver bridge is on (GPS tab): stop it first");
    else if (get  && (!strcmp(rq.path, "/") || !strcmp(rq.path, "/index.html")))
        webSendPage(c);
    else if (get  && !strcmp(rq.path, "/api/status"))   apiStatus(c);
    else if (get  && !strcmp(rq.path, "/api/log"))      apiLog(c);
    else if (get  && !strcmp(rq.path, "/api/settings")) apiSettingsGet(c);
    else if (get  && !strcmp(rq.path, "/api/diag"))     apiDiag(c);
    else if (post && !strcmp(rq.path, "/api/settings")) apiSettingsPost(c, body);
    else if (get  && !strcmp(rq.path, "/api/um982"))    apiUm982Get(c);
    else if (post && !strcmp(rq.path, "/api/um982"))    apiUm982Post(c, body);
    else if (get  && !strcmp(rq.path, "/api/gps"))      apiGpsGet(c);
    else if (post && !strcmp(rq.path, "/api/gps"))      apiGpsPost(c, body);
    else if (get  && !strcmp(rq.path, "/api/rxdump"))   apiRxDump(c);
    else if (get  && !strcmp(rq.path, "/api/wimu"))     apiWimu(c);              // the wheel IMU's history (zWheelImu.ino)
    else if (get  && !strcmp(rq.path, "/api/rxpass"))   apiRxPassGet(c);         // the receiver bridge (zRxPass.ino)
    else if (post && !strcmp(rq.path, "/api/rxpass"))   apiRxPassPost(c, body);
    else if ((get || post) && !strcmp(rq.path, "/goform/setPortConfig")) apiSetPortConfig(c, body);   // ubxfwupdate's speed (2218)
    else if (post && !strcmp(rq.path, "/api/imu"))      apiImuPost(c, body);     // AiO_WEB: TM171 calibration
    else if (get  && !strcmp(rq.path, PSTR("/api/can")))  apiCanGet(c);            // the CAN monitor (zCanMonitor.ino)
    else if (post && !strcmp(rq.path, PSTR("/api/can")))  apiCanPost(c, body);
    else if (post && !strcmp(rq.path, PSTR("/api/keya"))) apiKeyaPost(c, body);    // a Keya without a WAS: its zero (zKeyaZero.ino)
    else if (get  && !strcmp(rq.path, "/api/note"))     apiNoteGet(c);           // the installation note (zSettings.ino)
    else if (post && !strcmp(rq.path, "/api/note"))     apiNotePost(c, body);
    else if (post && !strcmp(rq.path, "/api/revert"))                             // the previous firmware back (zOTA.ino)
    {
        if (rq.viaXiao) webSendError(c, 403, WEB_USE_XIAO_PAGE);
        else apiRevert(c);
    }
    else if (post && !strcmp(rq.path, "/api/reboot"))
    {
        StatusLog.line("[web] restart requested");
        webSendJson(c, 200, "{\"ok\":true}");
        c.stop();
        restartTeensy();
    }
    else webSend(c, 404, "text/plain", "Not found", 9);
    webDone();
}

// Request line and headers are complete in rq.head[0 .. headEnd)
static bool webParseHead(uint16_t headEnd)
{
    rq.head[headEnd] = '\0';
    char target[160] = {};
    if (sscanf(rq.head, "%7s %159s", rq.method, target) != 2) return false;
    char* q = strchr(target, '?');
    // memcpy with the length, the same copy without a compiler warning
    if (q) { *q = '\0'; const size_t k = strnlen(q + 1, sizeof(rq.query) - 1); memcpy(rq.query, q + 1, k); rq.query[k] = '\0'; }
    { const size_t k = strnlen(target, sizeof(rq.path) - 1); memcpy(rq.path, target, k); rq.path[k] = '\0'; }
    rq.contentLength = 0;
    for (char* l = strstr(rq.head, "\r\n"); l; l = strstr(l + 2, "\r\n"))
        if (!strncasecmp(l + 2, "Content-Length:", 15)) rq.contentLength = strtoul(l + 17, nullptr, 10);
    return true;
}

// ---------------------------------------------------------------- listening and accepting (see webListen)
static bool webListenStart()
{
    webListen = fnet_socket(AF_INET, SOCK_STREAM, 0);
    if (webListen == FNET_NULL) return false;
    struct fnet_sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = FNET_HTONS(WEB_PORT);
    a.sin_addr.s_addr = INADDR_ANY;
    // the options as NativeEthernet sets them (Nativesocket.cpp, socketBegin); the accepted connections inherit them
    const fnet_uint32_t bufSize = NET_SOCKET_SIZE;
    const fnet_int32_t  noDelay = 1;
    struct fnet_linger linger;
    linger.l_onoff = FNET_TRUE;
    linger.l_linger = 4;                                // seconds the close waits for the browser's ACK
    if (fnet_socket_bind(webListen, (struct fnet_sockaddr*)&a, sizeof(a)) == FNET_ERR ||
        fnet_socket_setopt(webListen, SOL_SOCKET, SO_RCVBUF, &bufSize, sizeof(bufSize)) == FNET_ERR ||
        fnet_socket_setopt(webListen, SOL_SOCKET, SO_SNDBUF, &bufSize, sizeof(bufSize)) == FNET_ERR ||
        fnet_socket_setopt(webListen, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay)) == FNET_ERR ||
        fnet_socket_setopt(webListen, SOL_SOCKET, SO_LINGER, &linger, sizeof(linger)) == FNET_ERR ||
        fnet_socket_listen(webListen, WEB_BACKLOG) == FNET_ERR)
    {
        fnet_socket_close(webListen);
        webListen = FNET_NULL;
        return false;
    }
    return true;
}

// A connection waiting on the listening socket, as an EthernetClient; an empty one when none is waiting
static EthernetClient webAccept()
{
    if (webListen == FNET_NULL) return EthernetClient();
    struct fnet_sockaddr from;
    fnet_size_t fromLen = sizeof(from);                 // the length NativeEthernet's poll() leaves unset
    fnet_socket_t s = fnet_socket_accept(webListen, &from, &fromLen);
    if (s == FNET_NULL) return EthernetClient();        // nothing waiting
    memcpy(webFrom, &((struct fnet_sockaddr_in*)&from)->sin_addr.s_addr, 4);
    // a free place in NativeEthernet's socket table: EthernetClient reads, writes and closes it from there
    // (MAX_SOCK_NUM places, as the firmware never calls Ethernet.setSocketNum; the UDP sockets hold four)
    for (uint8_t i = 0; i < MAX_SOCK_NUM; i++)
        if (Ethernet.socket_ptr[i] == nullptr) { Ethernet.socket_ptr[i] = s; return EthernetClient(i); }
    fnet_socket_close(s);                               // no place: the browser tries again
    return EthernetClient();
}

void webSetup()
{
    if (!Ethernet_running) return;
    webEtagSetup();
    webRunning = webListenStart();
    if (!webRunning) StatusLog.println("[boot] web page: port 80 could not be opened (FAILED)");
    // (its address: the "[status] Ethernet: link up ..." line, zStatus.ino)
}

// Called from loop()
void webLoop()
{
    if (!webRunning) return;
    if (rq.active && rq.drainLeft) { webDrainStep(); return; }   // a refused upload still coming in (otaRefuse)
    if (rq.active && rq.txLeft)                         // an answer still going out: one piece per pass
    {
        webTxStep();
        if (!rq.txLeft) webFinish();
        return;
    }
    if (!rq.active)
    {
        EthernetClient e = webAccept();
        if (e) { rq.eth = e; rq.cl = &rq.eth; rq.viaXiao = false; }
        else if (xiaoWeb.waiting)                           // a browser on the XIAO's WiFi (zXiao.ino): after the cable's
        {
            xiaoWeb.waiting = false;
            if (xiaoWeb.gone) { xiaoWeb.stop(); return; }   // it went before its turn
            rq.cl = &xiaoWeb;
            rq.viaXiao = true;
        }
        else return;
        rq.active = true;
        rq.startMs = millis();
        rq.len = 0;
        rq.bodyAt = -1;
        rq.method[0] = rq.path[0] = rq.query[0] = '\0';
        rq.contentLength = 0;
        rq.txLeft = 0;
        rq.dumpAt = -1;
        rq.drainLeft = 0;
    }
    Client& c = *rq.cl;
    if (millis() - rq.startMs > WEB_TIMEOUT_MS ||
        (rq.len == 0 && millis() - rq.startMs > WEB_FIRST_BYTE_MS)) { if (rq.len) webDropN++; webFinish(); return; }

    const int n = c.available();
    if (n <= 0)
    {
        if (!c.connected()) { if (rq.len) webDropN++; webFinish(); }
        return;
    }
    const int room = WEB_HEAD_MAX - rq.len;
    if (room <= 0) { webSend(c, 413, "text/plain", "Too large", 9); webFinish(); return; }
    const int r = c.read((uint8_t*)rq.head + rq.len, n < room ? n : room);
    if (r <= 0) return;
    rq.len += r;
    rq.head[rq.len] = '\0';

    if (rq.bodyAt < 0)
    {
        char* end = strstr(rq.head, "\r\n\r\n");
        if (!end) return;                                   // headers not complete yet
        const uint16_t headEnd = (uint16_t)(end - rq.head);
        rq.bodyAt = headEnd + 4;
        const uint16_t have = rq.len - rq.bodyAt;
        char saved[WEB_HEAD_MAX];                           // webParseHead puts a '\0' at headEnd
        memcpy(saved, rq.head + rq.bodyAt, have);
        if (!webParseHead(headEnd)) { webSend(c, 400, "text/plain", "Bad request", 11); webFinish(); return; }
        memcpy(rq.head + rq.bodyAt, saved, have);
        rq.head[rq.len] = '\0';
        if (!strcmp(rq.method, "POST") && !strcmp(rq.path, "/api/ota"))
        {
            if (rq.viaXiao) { webSendError(c, 403, WEB_USE_XIAO_PAGE); webFinish(); return; }   // (the XIAO refuses it first)
            if (rxPassOn()) { otaRefuse(c, 409, "the receiver bridge is on (GPS tab): stop it first", have); webDone(); return; }
            apiOta(c, (const uint8_t*)rq.head + rq.bodyAt, have);
            webDone();
            return;
        }
        if (rq.contentLength > WEB_BODY_MAX) { webSend(c, 413, "text/plain", "Too large", 9); webFinish(); return; }
    }
    if ((uint32_t)(rq.len - rq.bodyAt) >= rq.contentLength)
    {
        rq.head[rq.bodyAt + rq.contentLength] = '\0';
        webDispatch();
    }
}
