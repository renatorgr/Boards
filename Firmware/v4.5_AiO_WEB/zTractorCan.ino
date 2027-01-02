/* zTractorCan.ino - a tractor sold ready for autosteer, steered through its own CAN bus (off by default).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   The messages of each brand, the set curve and its steps are those of the AgOpenGPS CANBUS firmware
   (github.com/AgOpenGPS-Official/Boards, CANBUS/CANBUS Firmware/AIO_v4_CANBUS_Firmware, version 04.05.2024, GPL v3), by
   Brian Tischler, MechanicTony (CommonRail), Ryan and others. Its original header is kept below. The Massey Ferguson 5S
   button is from Balázs Gunics' work on that firmware (github.com/gunicsba/AOG_CAN_Teensy4.1).
   Brought to this firmware 2026 by Claude (Anthropic) for renatorgr, with checks of its own (tcanSteerCheck, tcanFollowBad).
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
/*
   UDP Autosteer code for Teensy 4.1
   For AgOpenGPS and CANBUS Autosteer ready tractors
   4 Feb 2021, Brian Tischler
   Like all Arduino code - copied from somewhere else :)
   So don't claim it as your own
*/
// zTractorCan.ino
// Such a tractor has a steering controller (a Danfoss PVED valve on most) on a CAN bus of 250 kbit/s. It sends the curve
// the wheels are at and whether it is ready; a guidance system sends it the curve to drive and "steer" or "do not steer".
// The AiO's one CAN port (CAN3) goes on that bus. The brand is chosen on the page (Settings, Steering; tractorBrand,
// zSettings.h). With none chosen, a Keya on the bus or an implement's module nothing here runs and nothing is sent.
//
//  - first it listens: nothing is sent until some frame was heard (TCAN_BUS_MS). With CAN H and CAN L swapped, as some tractors
//    have them inside their diagnostic plug, the module hears nothing, and what it sent would be repeated without end by the CAN
//    chip (nobody acknowledges it) and disturb the tractor's own controllers.
//  - then the module claims its address on the bus (tcanClaim), the one the tractor expects a guidance system at.
//  - every steering loop, 25 Hz (steerLoopApply, as that firmware): the command, "do not steer" while autosteer is off.
//  - the wheel angle: the curve / counts per degree, plus the program's WAS offset. While it steers it is the curve
//    commanded, not the one measured, as in that firmware: the tractor closes the loop between the two. The PID's output
//    moves the commanded curve a step each loop (tcanPid), never past the set point.
//  - the tractor's own steer button: with the program's steer switch set to Button it turns autosteer on and off; else it
//    only turns it off. A Fendt's button is on another bus (the K-Bus), which the AiO does not have: it is engaged on the screen.
//
// Not from that firmware: autosteer goes off, and says why on the program's screen, when the controller is not heard for
// TCAN_LOST_MS or is not ready, when the wheels do not follow the commands (tcanFollowBad), when another guidance system
// steers on the same bus, or when a Keya answers there. Left out of it: the hitch, the work switch by CAN, the K-Bus and
// the ISOBUS (other CAN ports), its remote CAN module (brand 7) and its valve programming tool.
// The text and code are in flash (FLASHMEM, PSTR): RAM1 is short (firmware CLAUDE.md, gotcha 13).

#define TCAN_LOST_MS     1000     // no curve from the controller for this long: not heard
#define TCAN_NONE_MS     5000     // never heard since the start: said once
#define TCAN_BUS_MS      2000     // nothing at all on the bus for this long: nothing is sent either (longer than TCAN_LOST_MS)
#define TCAN_RIVAL_MS    1000     // another system's "steer" command this fresh: it steers
#define TCAN_AGAIN_MS    1000     // a button's message is sent several times: a new press after this long without one
#define TCAN_EARLY_MS    2000     // presses in the first moments after the controller is heard are not taken
#define TCAN_FOLLOW_DEG  5.0f     // the wheels this far from the command...
#define TCAN_FOLLOW_MS   3000     // ...and not TCAN_MOVE_DEG nearer in this time: they do not follow
#define TCAN_MOVE_DEG    1.0f
#define TCAN_FOLLOW_KMH  1.0f     // judged from this speed on (a Cat MT sends no curve below it)
#define TC_CENTRE        32128    // the curve with the wheels straight
#define TC_SPAN          32000    // the most a curve goes to either side (above 64255 a value means "error", J1939)

enum TcKind : uint8_t { TK_ZERO, TK_FF, TK_FENDT, TK_CAT };   // how the messages are built
struct TcBrand { uint32_t curveId, sendId; uint8_t address; uint8_t kind; };
static const TcBrand TC[TB_COUNT] PROGMEM = {
    { 0,          0,          0,    TK_ZERO  },
    { 0x0CAC1E13, 0x0CAD131E, 0x1E, TK_ZERO  },    // Claas
    { 0x0CAC1C13, 0x0CAD131C, 0x1C, TK_ZERO  },    // Valtra, Massey Ferguson, McCormick
    { 0x0CACAA08, 0x0CAD08AA, 0xAA, TK_FF    },    // Case IH, New Holland
    { 0x0CEF2CF0, 0x0CEFF02C, 0x2C, TK_FENDT },    // Fendt
    { 0x0CACAB13, 0x0CAD13AB, 0xAB, TK_FF    },    // JCB
    { 0x0CACF013, 0x0CAD13F0, 0xF0, TK_FF    },    // Lindner
    { 0x18EF1CF0, 0x1CEFF01C, 0x1C, TK_CAT   },    // Cat MT, late
    { 0x0CEFFF76, 0x0CEF762C, 0x2C, TK_CAT   }};   // Cat MT, early

static const char TC_NAME[TB_COUNT][38] PROGMEM = {
    "none", "Claas", "Valtra / Massey Ferguson / McCormick", "Case IH / New Holland", "Fendt", "JCB", "Lindner",
    "Cat MT (late)", "Cat MT (early)"};

// 45 characters at most: they follow "Autosteer off: " on the program's screen (60)
static const char TW_TEXT[TW_COUNT][46] PROGMEM = {
    "",
    "tractor's steering not heard on the CAN bus",
    "another brand's steering is on the CAN bus",
    "tractor's steering not ready: switched on?",
    "the tractor switched its steering off",
    "the tractor's steer button",
    "the tractor's wheels did not follow",
    "another guidance system steers on the bus",
    "a Keya answered: it steers, not the tractor"};

// A Fendt's curve is ten times finer, and its wheel angle is not straight-line (that firmware's outputWASFendt, Fendt 720 SCR)
static const float TC_FENDT_MAP[WAS_MAP_N] PROGMEM = { -60.00, -54.0, -48.0, -42.3, -36.1, -30.1, -23.4, -17.1, -11.0, -5.5, 0,
                                                        5.5, 11.0, 17.1, 23.4, 30.1, 36.1, 42.3, 48.0, 54.0, 60.0 };

bool    tcBlock    = false;
uint8_t tcBlockWhy = TW_NONE;
static uint8_t  tcWhy = TW_NONE;               // why it blocks now
static int32_t  tcEst = TC_CENTRE;             // the curve the tractor measures...
static int32_t  tcSet = TC_CENTRE;             // ...and the one commanded
static uint8_t  tcValve = 0;                   // the controller's state: 16 or 20 = ready
static bool     tcSteering = false;            // the last command said "steer"
static bool     tcTold = false;                // the last one the CAN chip took said "steer": it has still to hear "do not steer"
static bool     tcEarly = false;               // heard only just now (TCAN_EARLY_MS): its button is not taken yet
static bool     tcBus = false;                 // something is heard on the bus: the address is claimed
static bool     tcHeard = false, tcReadySaid = false, tcNoneSaid = false, tcCut = false, tcBack = false, tcUsed = false;
static uint32_t tcHeardMs = 0, tcSinceMs = 0, tcBeginMs = 0, tcReadyMs = 0;   // the last curve, heard since, the start, a ready line
static uint32_t tcRivalMs = 0, tcOtherMs = 0;  // another guidance system's "steer", another brand's curve
static uint8_t  tcOther = TB_NONE;
static uint32_t tcPressMs = 0, tcPresses = 0;  // the steer button
static uint32_t tcBtnMs[2] = {0, 0};           // [0] messages sent only on a press, [1] messages that carry the button's state
static bool     tcBtnDown[2] = {false, false}, tcBtnKnown[2] = {false, false};
static uint32_t tcSent = 0, tcFollowMs = 0;
static uint32_t tcStopMs = 0;                  // a Keya took over: since when the last "do not steer" waits to be sent
static int32_t  tcFollowFrom = 0;

const char* tcanWhyText(uint8_t why) { return TW_TEXT[why < TW_COUNT ? why : (uint8_t)TW_NONE]; }
const char* tcanBrandName(uint8_t brand) { return TC_NAME[brand < TB_COUNT ? brand : (uint8_t)TB_NONE]; }
const char* tcanBlockText() { return tcanWhyText(tcWhy); }

static uint8_t tcKind() { return TC[tractorBrand].kind; }
static bool tcReady() { return tcKind() == TK_FENDT || tcValve == 16 || tcValve == 20; }   // (a Fendt only says when it stops)
static int32_t tcScale() { return tcKind() == TK_FENDT ? 10 : 1; }
static float tcCounts() { return steerSettings.steerSensorCounts * tcScale(); }
static int32_t tcLimit(int32_t c) { return constrain(c, TC_CENTRE - TC_SPAN, TC_CENTRE + TC_SPAN); }

FLASHMEM static bool tcWrite(uint32_t id, const uint8_t* b, uint8_t len)
{
    if (!canMonitorHeard(millis(), TCAN_BUS_MS)) return false;
    CAN_message_t m;
    m.id = id;
    m.flags.extended = true;
    m.len = len;
    memcpy(m.buf, b, len);
    return Keya_Bus.write(m) > 0;
}

FLASHMEM static bool tcanClaim()
{
    static const uint8_t NAME[8] PROGMEM = { 0x00, 0x00, 0xC0, 0x0C, 0x00, 0x17, 0x02, 0x20 };
    return tcWrite(0x18EEFF00u | TC[tractorBrand].address, NAME, 8);
}

FLASHMEM void tcanBegin()
{
    tcBlock = tcSteering = tcTold = tcEarly = tcHeard = tcReadySaid = tcNoneSaid = tcCut = tcBack = tcUsed = false;
    tcWhy = tcBlockWhy = TW_NONE;
    tcEst = tcSet = TC_CENTRE;
    tcValve = 0;
    tcHeardMs = tcRivalMs = tcOtherMs = tcPressMs = tcPresses = tcSent = tcFollowMs = tcReadyMs = tcStopMs = 0;
    tcOther = TB_NONE;
    tcBtnMs[0] = tcBtnMs[1] = 0;
    tcBtnDown[0] = tcBtnDown[1] = tcBtnKnown[0] = tcBtnKnown[1] = false;
    tcBeginMs = millis();
    tcBus = false;                                // (tcanSteerCheck claims the address, with the first frame heard)
}

// The tractor's steer button. n: 0 a message sent only when it is pressed, 1 one that carries its state. strict: a press is a
// "not pressed" followed by a "pressed", nothing else (a Claas Arion 650 sends that message all the time).
FLASHMEM static void tcButton(uint8_t n, bool down, bool strict, uint32_t now)
{
    const bool gap = !tcBtnMs[n] || tmElapsed(now, tcBtnMs[n], TCAN_AGAIN_MS);
    const bool press = down && (tcBtnDown[n] ? !strict && gap : !strict || tcBtnKnown[n]);
    tcBtnMs[n] = msStamp(now);
    tcBtnDown[n] = down;
    tcBtnKnown[n] = true;
    if (!press || !tcHeard || tcEarly) return;
    tcPressMs = msStamp(now);
    tcPresses++;
}

bool tcanPressed(uint32_t now)
{
    if (!tcPressMs) return false;
    const bool fresh = !tmElapsed(now, tcPressMs, 300);
    tcPressMs = 0;
    return fresh && tractorSteer();
}

// The messages with the button: 0F 60 01 on most brands
FLASHMEM static void tcButtonFrame(uint32_t id, const uint8_t* b, uint8_t len, uint32_t now)
{
    if (len < 3) return;
    const bool f60 = b[0] == 0x0F && b[1] == 0x60;
    switch (tractorBrand)
    {
        case TB_CLAAS:
            if (id != 0x18EF1CD2) return;
            if (b[1] == 0 && (b[2] == 0 || b[2] == 125)) tcButton(1, b[0] & 4, true, now);
            else if (b[0] == 39 && b[2] == 241)          tcButton(1, b[1] & 1, true, now);
            return;
        case TB_VALTRA:
            if (id == 0x18FF8306) { if (len >= 6) tcButton(1, b[5] & 8, false, now); }        // McCormick's joystick
            else if (id == 0x18EF1CFC) { if (f60 && len >= 4) tcButton(0, b[3] == 255, false, now); }
            else if ((id == 0x18EF1C32 || id == 0x18EF1C00 || id == 0x18EF1C13) && f60) tcButton(0, b[2] == 1, false, now);
            return;
        case TB_CASE:    if (id == 0x18FFBB03) tcButton(1, b[0] & 4, false, now); return;
        case TB_JCB:     if ((id == 0x0CEFAB27 || id == 0x18EFAB27) && f60) tcButton(0, b[2] == 1, false, now); return;
        case TB_LINDNER: if (id == 0x0CEFF021 && f60) tcButton(0, b[2] == 1, false, now); return;
        case TB_CAT_LATE:
        case TB_CAT_EARLY: if (id == TC[tractorBrand].curveId && f60) tcButton(0, b[2] == 1, false, now); return;
        default: return;
    }
}

// KeyaCANBUS.ino: every 29-bit frame read
FLASHMEM void tcanFrame(uint32_t id, const uint8_t* b, uint8_t len, uint32_t now)
{
    if (!tractorSteer()) return;
    const TcBrand& t = TC[tractorBrand];
    bool curve = false;
    if (id == t.curveId)
    {
        if (t.kind == TK_FENDT)
        {
            if (len == 8 && b[0] == 5 && b[1] == 10) { tcEst = tcLimit((int32_t)(int16_t)(b[4] << 8 | b[5]) + TC_CENTRE); curve = true; }
            // it stopped steering. No curve in it: the wheels' angle is as old as it was, and autosteer waits for a new one
            else if (len == 3 && b[2] == 0) { tcValve = 80; if (tcSteering) tcCut = true; }
        }
        else if (t.kind == TK_CAT)
        {
            if (len >= 6 && b[0] == 0xF0 && b[1] == 0x20)
            {
                tcEst = gpsSpeed < 1.0f ? TC_CENTRE : tcLimit((int32_t)b[2] << 8 | b[3]);
                tcValve = b[4] == 5 ? 16 : 80;
                tcBack = (b[5] & 0x0F) == 2;
                curve = true;
            }
        }
        else if (len >= 3)
        {
            const int32_t c = (int32_t)b[1] << 8 | b[0];
            tcValve = c > TC_CENTRE + TC_SPAN + 127 ? 0 : b[2];       // (no curve in it: not ready)
            if (tcValve) tcEst = tcLimit(c);
            curve = true;
        }
    }
    else
    {
        // another guidance system's command to the same controller ("steer"), or another brand's controller
        const bool toUs = t.kind == TK_ZERO || t.kind == TK_FF ? (id & 0x00FFFF00) == (t.sendId & 0x00FFFF00) : id == t.sendId;
        if (toUs && len >= 5 && (t.kind == TK_CAT ? b[4] == 253 : t.kind == TK_FENDT ? b[2] == 3 : (b[2] & 3) == 1)) tcRivalMs = msStamp(now);
        for (uint8_t i = TB_NONE + 1; i < TB_COUNT; i++) if (id == TC[i].curveId) { tcOther = i; tcOtherMs = msStamp(now); }
    }
    if (curve) tcHeardMs = msStamp(now);
    tcButtonFrame(id, b, len, now);
}

// Every steering loop (Autosteer.ino, after the switch and the kickouts). True: autosteer must stay off. As for the Keya: blocked
// while the reason lasts and, with a steer switch, until the switch has been seen off.
FLASHMEM bool tcanSteerCheck(uint32_t now)
{
    if (!tractorSteer())
    {
        const bool keyaNow = tcUsed && isKeya;    // its heartbeat came while the tractor steered: off once, the Keya's rules from now on
        if (tcTold && !tcStopMs && tractorBrand != TB_NONE) tcStopMs = msStamp(now);
        // one last "do not steer": not left to its own timeout (tried for a second while the CAN chip is full)
        if (tcStopMs && (tcanDrive(0, false) || tmElapsed(now, tcStopMs, 1000))) { tcStopMs = 0; tcTold = false; }
        tcUsed = tcBlock = tcSteering = false;
        if (keyaNow)
        {
            steerLoopApply();                     // (the loop rate set on the page again)
            StatusLog.line(PSTR("[status] A Keya answers on the CAN bus: it steers, and the tractor brand chosen on the web page (%s) is not used - nothing more is sent to the tractor"),
                           tcanBrandName(tractorBrand));
            if (steerSwitch == 0) steerKick(SO_TRACTOR, TW_KEYA);
        }
        return keyaNow;
    }
    tcUsed = true;
    // The address is claimed with the first frame heard (a controller may stay silent until then); not taken by the CAN chip, again next loop
    tcBus = canMonitorHeard(now, TCAN_BUS_MS) && (tcBus || tcanClaim());
    // (let go of when old: after 25 days their age would read as fresh again)
    if (tcHeardMs && tmElapsed(now, tcHeardMs, TCAN_LOST_MS)) tcHeardMs = 0;
    if (tcRivalMs && tmElapsed(now, tcRivalMs, TCAN_RIVAL_MS)) tcRivalMs = 0;
    if (tcOtherMs && tmElapsed(now, tcOtherMs, 3000)) tcOtherMs = 0;
    if (tcEarly && tmElapsed(now, tcSinceMs, TCAN_EARLY_MS)) tcEarly = false;
    const bool silent = !tcHeardMs;
    if (!silent && !tcHeard)
    {
        tcHeard = true;
        tcSinceMs = now;
        tcEarly = true;
        tcReadySaid = tcReady();
        tcReadyMs = msStamp(now);
        tcanClaim();                              // (a controller that started after the module)
        StatusLog.line(PSTR("[status] %s steering heard on the CAN bus: %s"), tcanBrandName(tractorBrand), tcReadySaid ? PSTR("ready") : PSTR("not ready yet"));
    }
    else if (silent && tcHeard)
    {
        tcHeard = false;
        StatusLog.line(PSTR("[status] %s steering not heard for %u ms (CAN cable, plug, ignition?) - autosteer off and blocked"),
                       tcanBrandName(tractorBrand), (unsigned)TCAN_LOST_MS);
    }
    else if (silent && !tcNoneSaid && tmElapsed(now, tcBeginMs, TCAN_NONE_MS))
    {
        tcNoneSaid = true;
        StatusLog.line(PSTR("[status] No %s steering heard on the CAN bus (CAN H and CAN L, the ignition, the brand chosen on the web page?) - autosteer blocked"),
                       tcanBrandName(tractorBrand));
    }
    if (!silent && tcReady() != tcReadySaid && tmElapsed(now, tcReadyMs, 1000))
    {
        tcReadySaid = !tcReadySaid;
        tcReadyMs = msStamp(now);
        StatusLog.line(PSTR("[status] %s steering %s (state %u)"), tcanBrandName(tractorBrand), tcReadySaid ? PSTR("ready") : PSTR("not ready"), tcValve);
    }

    uint8_t why = TW_NONE;
    if (tcRivalMs) why = TW_RIVAL;
    else if (silent) why = tcOtherMs ? TW_BRAND : TW_SILENT;
    else if (tcCut || !tcReady()) why = TW_NOT_READY;
    tcCut = false;
    if (why != TW_NONE)
    {
        if (!tcBlock) tcBlockWhy = why == TW_NOT_READY && tcSteering ? (uint8_t)TW_STOPPED : why;
        tcBlock = true;
    }
    else if (tcBlock && (!steerConfig.SteerSwitch || digitalRead(STEERSW_PIN) == HIGH)) tcBlock = false;
    tcWhy = why;
    return tcBlock;
}

// The tractor's button in a steer switch mode other than Button (Autosteer.ino): off, and a steer switch left on must be seen off
FLASHMEM void tcanButtonOff()
{
    if (steerSwitch == 0)
    {
        steerKick(SO_TRACTOR, TW_BUTTON);
        steerSwitch = 1;
        currentState = 1;
        previous = 0;
        if (steerConfig.SteerSwitch) swWaitOpen = true;
    }
    else if (guidanceStatus & 1) return;         // (it goes off already)
    else hwMessage(PSTR("Tractor's steer button: choose Button in steer settings"), 5, false);
}

float tcanSteerAngle()
{
    if (!tcSteering) tcSet = tcEst;               // from where the wheels are, when it engages
    return (float)(tcSet - TC_CENTRE + steerSettings.wasOffset) / tcCounts();
}

float tcanMap(float angle) { return tcKind() == TK_FENDT ? wasMapTo(angle, TC_FENDT_MAP) : wasMap(angle); }

// That firmware's PID (AutosteerPID.ino there: the Max Limit lowered from 3 degrees on, Min To Move the least), in curve
// counts per loop: + = the curve must go down. The motor direction and the Danfoss setting of the program do not apply.
// Never past the set point in one step: a gain far too high would swing the wheels from side to side.
FLASHMEM int16_t tcanPid(float error)
{
    const float a = fabsf(error);
    if (a == 0) return 0;
    const int low = steerSettings.minPWM, high = steerSettings.highPWM;
    int most = a < 3.0f ? (int)(a * (high - low) / 3.0f) + low : high;
    if (most > high) most = high;
    const int whole = (int)(a * steerSettings.steerSensorCounts + 0.5f);      // (the nearest count: one more went past it and back)
    if (most > whole) most = whole;
    int step = (int)(steerSettings.Kp * a) + 1;
    if (step > most) step = most;
    return error > 0 ? step : -step;
}

FLASHMEM bool tcanDrive(int16_t step, bool steer)     // false: not taken by the CAN chip
{
    if (steer) tcSet = tcLimit(tcSet - (int32_t)step * tcScale());
    tcSteering = steer;
    const TcBrand& t = TC[tractorBrand];
    const uint16_t c = (uint16_t)tcSet;
    uint8_t b[8];
    uint8_t len = 8;
    if (t.kind == TK_FENDT)
    {
        const int16_t f = steer ? (int16_t)(tcSet - TC_CENTRE) : 0;
        b[0] = 5; b[1] = 9; b[2] = steer ? 3 : 2; b[3] = 10; b[4] = (uint8_t)((uint16_t)f >> 8); b[5] = (uint8_t)f;
        len = 6;
    }
    else if (t.kind == TK_CAT)
    {
        b[0] = 0xF0; b[1] = 0x1F; b[2] = (uint8_t)(c >> 8); b[3] = (uint8_t)c; b[4] = steer ? 253 : 252;
        b[5] = b[6] = b[7] = 0xFF;
    }
    else
    {
        b[0] = (uint8_t)c; b[1] = (uint8_t)(c >> 8); b[2] = steer ? 253 : 252;
        memset(b + 3, t.kind == TK_FF ? 0xFF : 0, 5);
    }
    if (!tcWrite(t.sendId, b, len)) return false;
    tcTold = steer;
    tcSent++;
    return true;
}

// The curve measured against the one commanded: the angle the program sees while it steers is the commanded one, so wheels
// that stand still would not show in it
FLASHMEM bool tcanFollowBad(bool on, float setPoint, uint32_t now)
{
    const float lock = aowMaxSteerDeg ? aowMaxSteerDeg + 2.0f : 35.0f;    // (past it the program drives them to a stop on purpose)
    const float off = (float)(tcSet - tcEst) / tcCounts();
    if (!on || !tractorSteer() || gpsSpeed < TCAN_FOLLOW_KMH || fabsf(setPoint) > lock || fabsf(off) < TCAN_FOLLOW_DEG) { tcFollowMs = 0; return false; }
    const float moved = (float)(tcEst - tcFollowFrom) / tcCounts() * (off > 0 ? 1.0f : -1.0f);
    if (!tcFollowMs || moved >= TCAN_MOVE_DEG) { tcFollowMs = msStamp(now); tcFollowFrom = tcEst; return false; }
    if (!tmElapsed(now, tcFollowMs, TCAN_FOLLOW_MS)) return false;
    tcFollowMs = 0;
    StatusLog.line(PSTR("[status] The tractor's wheels stay at %.1f deg while %.1f deg is commanded, for %u ms: autosteer off"),
                   (float)(tcEst - TC_CENTRE) / tcCounts(), (float)(tcSet - TC_CENTRE) / tcCounts(), (unsigned)TCAN_FOLLOW_MS);
    steerKick(SO_TRACTOR, TW_FOLLOW);
    tcBlockWhy = TW_FOLLOW;
    tcBlock = steerConfig.SteerSwitch;            // (a steer switch would turn it on again at once)
    return true;
}

bool tcanReverse() { return tractorSteer() && tcKind() == TK_CAT && tcBack; }
bool tcanAtRest()  { return tractorSteer() && tcKind() == TK_FENDT; }
bool tcanFault()   { return tractorSteer() && !tcHeard; }

FLASHMEM static float tcDeg(int32_t curve)
{
    float a = (float)(curve - TC_CENTRE + steerSettings.wasOffset) / tcCounts();
    if (a < 0) a *= steerSettings.AckermanFix;
    return tcanMap(a);
}

// "tractor" in the steering object of /api/status: only with a brand chosen
FLASHMEM void tcanJson(Json& j, uint32_t now)
{
    if (tractorBrand == TB_NONE) return;
    j.obj(PSTR("tractor"));
    j.i(PSTR("brand"), tractorBrand);
    j.str(PSTR("name"), tcanBrandName(tractorBrand));
    j.bo(PSTR("used"), tractorSteer());                  // false: a Keya, or an implement's module
    if (tractorSteer())
    {
        j.bo(PSTR("heard"), tcHeard);
        j.bo(PSTR("ready"), tcHeard && tcReady());
        j.i(PSTR("state"), tcValve);
        j.num(PSTR("now"), tcDeg(tcEst), 1);             // where the wheels are, by the tractor...
        j.num(PSTR("cmd"), tcDeg(tcSet), 1);             // ...and where they are sent
        j.bo(PSTR("on"), tcSteering);
        j.u(PSTR("sent"), tcSent);
        j.u(PSTR("presses"), tcPresses);
        j.bo(PSTR("block"), tcBlock);
        j.str(PSTR("why"), tcanBlockText());
        if (tcOtherMs && !tmElapsed(now, tcOtherMs, 3000)) j.str(PSTR("other"), tcanBrandName(tcOther));
    }
    j.close();
}
