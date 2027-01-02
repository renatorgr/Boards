/* sim-sprayer.js - the web page simulator: the sprayer module's page (Sprayer/Sprayer_ESP32/sPage.h) with a pretend ESP32 behind it.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator, see README.md there).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The sprayer module's answers (zNet.ino: apiStatus, apiSettingsGet, apiWifiPost, apiScan, apiCalibPost, apiSprayPost, apiTotalPost,
// apiRestartPost, apiUpdateCheck, apiRcPost, apiRcMovePost, the program update on /api/update). The sections the program asks for and the sprayer's readings come
// from the pretend tractor of sim-common.js, the same the Teensy page's Machine tab shows: the 8 m sprayer's 8 sections
// on the ESP32_Relay_X8 board (8 relays from the program's pin config, both sensors, on the tractor's Wi-Fi).
// The own-network password is the module's default, agopengps.
"use strict";
(function () {
const S = window.AioSim, KEY = S.SPRAYER_KEY, MKEY = "aiosim.sprayer.module", M = S.Module(MKEY);
const B = S.BUILD.sprayer || {}, FW = B.name || "Sprayer_ESP32", VER = B.version || "0.5";
const IMPL = S.IMPL, RELAYS = 8;
const AP = "Sprayer-4E7C";                                      // from the ESP32's factory MAC, as zSettings.ino makes it
// sta: on the tractor's Wi-Fi; lost: was, until LOST_AT s; ap: the tractor's Wi-Fi not set
const NET = S.opt.wifi, LOST_AT = 24;
// the spraying settings (Settings tab): Renato's red nozzles give 1.6 L/min at 3 bar (sim-common.js), the module's default, and
// the target is what the pretend tractor sprays with them at 8 km/h (16 x 1.6 L/min on 8 m); the rest are the module's defaults
const SPRAY = {rate: IMPL.rate, nzSp: 0.5, nzFl: IMPL.nozzleLpm, nzBar: 3, pLow: 1, pHigh: 6, fTol: 20};
const TOOL_CM = Array.from({length: IMPL.sections}, () => Math.round(IMPL.width / IMPL.sections * 100));   // PGN 235, kept in flash
const X = S.load(KEY, () => ({t0: Date.now() - S.RUNNING * 1000, ap: AP, pass: "agopengps", staOn: NET !== "ap", sta: NET === "ap" ? "" : "Farm WiFi",
 staPassSet: NET !== "ap", host: "sprayer", subnet: "192.168.5", ipLast: 123, sensors: 3,
 ppl: 450, pmax: 10, pdiv: 0.5, totalBase: 0, secTop: 0, ev: [], evAt: -1, ...SPRAY}));
if (X.sensors === undefined) X.sensors = 3;                         // kept from a page opened before v0.7.2
if (X.ipLast === undefined) Object.assign(X, {ipLast: 123, secTop: 0});   // and before v0.8
if (X.rate === undefined) Object.assign(X, SPRAY);                  // and before v0.10
// and before Renato's red nozzles: the target and nozzle flow still at the old defaults take the new ones (sim-common.js), saved
// at once: while the module restarts no answer saves it, and the Teensy page's Machine tab reads the target from it
if (S.sprayerRedNozzles(X)) S.save(KEY, X);
// rate control (zRateControl.ino): no valve and off, as the module comes. The valve can go on the board's two valve pins
// (outputs 9 and 10 here, after the 8 relays) or on two relays
const VALVE_PINS = [21, 22], RC_OUTPUTS = RELAYS + VALVE_PINS.length;
if (!X.rc) X.rc = {on: 0, up: 0, down: 0, by: 0, band: 3, gain: 5, travel: 7, pulses: 0, upMs: 0, downMs: 0, moveT: -9, dir: 0, pushT: -1, pushDir: 0};
const T = () => (Date.now() - X.t0) / 1000;
S.bar("Made-up values, no board behind this page. Password agopengps. Park the tractor to close the sections.",
 ["wifi", "other", "park"], [KEY, MKEY]);

// on the tractor's Wi-Fi from 3.2 s; the program talks (PGN 239 at 10 Hz) from 5.5 s
const cut = () => NET === "ap" || (NET === "lost" && T() > LOST_AT);
const staUp = () => X.staOn && !!X.sta && T() > 3.2 && !cut();
const linkOk = () => staUp() && T() > 5.5;
const ip = () => X.subnet + "." + X.ipLast;
const apIp = () => X.subnet === "192.168.4" ? "192.168.40.1" : "192.168.4.1";   // apIp() of the program
const reach = () => NET !== "ap" && X.staOn && !!X.sta;            // set up to be on the tractor network
const talking = () => !reach() ? 0 : Math.max(0, Math.min(T(), NET === "lost" ? LOST_AT : Infinity) - 5.5);   // s the program has talked

// the module's own messages: m:ss and the text, the last 12, as logEvent() keeps them
function event(x, t) {
 const s = Math.max(0, Math.floor(t === undefined ? T() : t));
 X.ev.push(Math.floor(s / 60) + ":" + String(s % 60).padStart(2, "0") + " " + x);
 if (X.ev.length > 12) X.ev.shift();
}
function events() {
 const sta = X.staOn && !!X.sta;
 const L = [[0.2, "own network '" + X.ap + "' at " + apIp() + (sta ? ", joining the tractor network" : ", tractor network not set")],
  [0.3, "ready: module IP " + ip() + " on the tractor network, page at " + apIp()]];
 if (sta && NET !== "ap") {
  L.push([3.2, "joined '" + X.sta + "', IP " + ip() + ", -58 dBm"]);
  L.push([5.6, "machine config from the program: lift off, raise 2 s, lower 4 s, outputs normal"]);
  // the module logs the first eight; AgOpenWeb's pin config has sections 1-8 here
  L.push([5.7, "output functions from the program: relays 1 2 3 4 5 6 7 8"]);
  if (NET === "lost") L.push([LOST_AT, "lost the tractor network '" + X.sta + "'"]);
  // the "Other modules" choice (zPgnPeers.ino): a seed drill module at .124, or one left at .123
  if (S.opt.other !== "0") L.push([4.2, "seed drill module " + OTHER + " at " + X.subnet + (S.opt.other === "ok" ? ".124" : ".123") + ", sections 1-19"]);
 }
 // the same IP as the other module is logged when it changes, as peersTick() does: when the other module is first heard,
 // and when this module's IP changes it later (always: the line goes in, at its time, unlike the rest)
 const same = peers().sameIp;
 if (same !== (X.pSame || "")) {
  L.push([Math.max(4.3, X.evAt), same ? "same IP " + ip() + " as " + same + ": change one of them (Module tab)" : "no other module has IP " + ip() + " now", true]);
  X.pSame = same;
 }
 L.sort((a, b) => a[0] - b[0]);
 const tB = T();
 for (const [t, x, always] of L) if (always || (t > X.evAt && t <= tB)) event(x, t);
 X.evAt = tB;
}
// the module restarts: offMs without an answer, then up again from 0
function restart(offMs) {
 setTimeout(() => { X.t0 = Date.now() + offMs; X.ev = []; X.evAt = -1; X.secTop = 0; X.pSame = ""; X.start = "restart asked"; X.ft = null; X.peak = null;
  Object.assign(X.rc, {pulses: 0, upMs: 0, downMs: 0, moveT: -9, pushDir: 0, pushT: -1}); S.save(KEY, X); }, 500);
}

// what the sprayer is doing: the program's request, the relays (they follow at once, applyOutputs), the readings
function sprayer() {
 const link = linkOk(), sp = M.sprayerAt(link ? undefined : NET === "lost" ? LOST_AT : 0);
 const req = link || NET === "lost" ? sp.cmd : 0, on = link ? sp.cmd : 0;     // the request stays as last heard while the program is silent
 const bar = !(X.sensors & 1) ? 0 : on ? sp.bar : link && sp.main ? 3.3 : NET === "lost" ? 3.3 : 0.1;  // pump pressure with the valves closed
 const flow = X.sensors & 2, lpm = flow && on ? S.nozzles(on) * IMPL.nozzleLpm * Math.sqrt(sp.bar / 3) : 0;
 return {req: req, on: on, bar: bar, lpm: lpm, total: flow ? Math.max(0, sp.total - X.totalBase) : 0, kmh: sp.main ? M.tractor(Math.max(0, M.T())).kmh : 0, raw: sp.total};
}

// zRate.ino rateTick(): open width and nozzles, L/ha, the pressure for the target and the speed hint, the alarms
// (worked out at 1 Hz, as the module does)
const held = [0, 0, 0, 0, 0];
let lastOpen = -1, since = 0, alarms = 0, lastRateT = -1;
function rate(sp, link) {
 let width = 0, noz = 0;
 TOOL_CM.forEach((cm, i) => { if ((sp.on >> i) & 1) { width += cm / 100; if (X.nzSp > 0) noz += Math.round(cm / 100 / X.nzSp); } });
 const p = X.sensors & 1 ? sp.bar : 0, chart = X.nzFl > 0 && X.nzBar > 0;
 const expected = chart && X.sensors & 1 && noz ? noz * X.nzFl * Math.sqrt(p / X.nzBar) : -1;
 const kmh = link ? Math.round(sp.kmh * 10) / 10 : 0, moving = kmh >= 1 && width > 0;   // PGN 239 has the speed in 0.1 km/h
 const lha = moving && X.sensors & 2 ? sp.lpm * 600 / (kmh * width) : -1;
 let need = -1, hint = -1;
 if (moving && X.rate > 0) {
  const needL = X.rate * kmh * width / 600;
  if (chart && noz) need = X.nzBar * (needL / (noz * X.nzFl)) ** 2;
  else if (X.sensors === 3 && sp.lpm > 0.5 && p > 0) need = p * (needL / sp.lpm) ** 2;
  if (need > 0 && X.pHigh > 0 && need > X.pHigh) hint = kmh * Math.sqrt(X.pHigh / need);
  else if (need > 0 && X.pLow > 0 && need < X.pLow) hint = kmh * Math.sqrt(X.pLow / need);
 }
 const sec = Math.floor(T());
 if (sec !== lastRateT) {
  lastRateT = sec;
  since = sp.on !== lastOpen ? 0 : since + 1; lastOpen = sp.on;
  const settled = since >= 3, spraying = sp.on !== 0, tol = Math.max(1, X.fTol) / 100;
  let raw = 0;
  if (X.sensors & 1 && spraying && X.pLow > 0 && p < X.pLow) raw |= 1;
  if (X.sensors & 1 && X.pHigh > 0 && p > X.pHigh) raw |= 2;
  if (X.sensors & 2 && spraying && settled && expected > 0.5) raw |= sp.lpm < expected * (1 - tol) ? 4 : sp.lpm > expected * (1 + tol) ? 8 : 0;
  if (X.sensors & 2 && !spraying && settled && sp.lpm > 0.5) raw |= 16;
  alarms = 0;
  for (let b = 0; b < 5; b++) { held[b] = raw & (1 << b) ? held[b] + 1 : 0; if (held[b] >= 3) alarms |= 1 << b; }
 }
 return {lha: lha < 0 ? -1 : S.r2(lha, 1), target: X.rate, needBar: need > 0 ? S.r2(need, 2) : -1, hintKmh: hint > 0 ? S.r2(hint, 1) : -1,
  width: S.r2(width, 2), nozzles: noz, expected: expected < 0 ? -1 : S.r2(expected, 2), alarms: alarms, minBar: X.pLow, maxBar: X.pHigh};
}

// what relay i does (relayFn): the regulating valve's two relays first, then the program's pin config, AgOpenWeb's default
// here (sections 1-8)
const relayFn = i => X.rc.up && i + 1 === X.rc.up ? 106 : X.rc.up && i + 1 === X.rc.down ? 107 : i < 8 ? i + 1 : 0;
// Rate control's part of the status (rcTick). The pretend pump does not follow the valve: its pressure and flow are the pretend
// tractor's. So automatic says "on target" while the rate is within the band, and outside it pushes for one and a half
// travel times and then says the valve is at its end, as the module would with a valve that changes nothing.
function rcStatus(r, link, on, kmh) {
 const c = X.rc, t = T();
 let state = 0, why = "", err = 0;
 if (c.up && !c.on) state = 1;
 else if (c.up) {
  // what it follows (rcWait): the flow meter, or (c.by) the pressure and the nozzle chart, for a sprayer with no flow meter
  why = !link ? "the program is silent" : !on ? "every section is closed" : kmh < 1 ? "stopped" : X.rate <= 0 ? "no target rate (Settings)"
   : !c.by && !(X.sensors & 2) ? "the flow meter is not ticked (Settings)" : c.by && !(X.sensors & 1) ? "no pressure sensor"
   : c.by && r.expected < 0 ? "no nozzle chart values (Settings)" : "";
  if (why) state = 2;
  else {
   err = c.by ? (r.expected / (X.rate * kmh * r.width / 600) - 1) * 100 : (r.lha / X.rate - 1) * 100;
   const dir = Math.abs(err) <= c.band ? 0 : err < 0 ? 1 : -1;
   if (dir !== c.pushDir) { c.pushDir = dir; c.pushT = t; }
   state = !dir ? 3 : t - c.pushT > c.travel * 1.5 ? 8 : dir > 0 ? 4 : 5;
  }
 }
 if (state < 3) { c.pushDir = 0; c.pushT = -1; }
 return {on: c.on, up: c.up, down: c.down, by: c.by, state: state, why: why, err: S.r2(err, 1), dir: t - c.moveT < 0.3 ? c.dir : 0,
  pulses: c.pulses, upMs: c.upMs, downMs: c.downMs};
}
const OTHER = "Seeder-91D0";                                     // the seed drill module of the "Other modules" choice
// the other modules on the tractor network, as their "I am here" tells (zPgnPeers.ino, peersJson), the "Other modules" choice:
// none; the seed drill module at .124; or the seed drill module left at .123, as it came. Sections are compared between seed
// drill modules only: a sprayer and a seed drill on the same sections is no mistake
function peers() {
 if (S.opt.other === "0" || !staUp() || T() < 4) return {list: [], sameIp: "", twice: "0", twiceWith: ""};
 const at = S.opt.other === "ok" ? ".124" : ".123";
 return {list: [{name: OTHER, kind: "seed drill", ip: X.subnet + at, secs: "7ffff", ago: 0}],
  sameIp: X.subnet + at === ip() ? OTHER : "", twice: "0", twiceWith: ""};
}
const hex = v => v.toString(16);                                    // sections as the module sends them (jsonHex)
// the sections of the boom (the tool's, or the most asked for) that no relay follows (noRelaySections): all 64, as the
// module's (the pretend program asks for 31 at most)
function noRelay(fn) {
 let covered = 0n;
 fn.forEach(f => { if (f >= 1 && f <= 64) covered |= 1n << BigInt(f - 1); });
 const want = (1n << BigInt(Math.min(64, Math.max(TOOL_CM.length, X.secTop)))) - 1n;
 return want & ~covered;
}

function status() {
 const t = T(), up = staUp(), link = linkOk(), sp = sprayer(), tr = M.tractor(Math.max(0, M.T()));
 const silent = NET === "lost" && t > LOST_AT ? Math.floor(t - LOST_AT) : -1;     // s since the program was last heard
 const many = IMPL.sections > 16, fn = Array.from({length: RELAYS}, (_, i) => relayFn(i));
 let bits = 0, on = 0;                                              // the relays on, and the sections they open
 fn.forEach((f, i) => { if (f >= 1 && f <= 31 && (sp.on >> (f - 1)) & 1) { bits += 2 ** i; on |= 1 << (f - 1); } });
 for (let k = 31; k > X.secTop; k--) if ((sp.req >> (k - 1)) & 1) { X.secTop = k; break; }
 const pk = peak(sp, t, on);
 const rt = rate({on: on, bar: sp.bar, lpm: sp.lpm, kmh: sp.kmh}, link);
 return {fw: FW, ver: X.ver || VER, built: X.built || B.built || S.BUILD.built || "Oct 25 2026 09:00:00", board: "ESP32_Relay_X8", kind: "Sprayer", up: Math.floor(t), start: X.start || "power on", startBad: false, heap: 231000 + Math.round(S.wob(t, 1500, 0.2)), name: X.ap,
  wifi: {ap: X.ap, apIp: apIp(), apCl: 1, staOn: X.staOn, sta: X.sta, up: up, ip: up ? ip() : "", ipLast: X.ipLast,
   rssi: up ? -58 + Math.round(S.wob(t, 3, 0.1)) : 0, host: X.host, subnet: X.subnet},
  aog: {link: link, via: "", ago239: link ? 0 : silent, agoHello: link ? 0 : silent, kmh: S.r2(sp.kmh, 1), hyd: link ? (tr.moving && !tr.straight ? 2 : 1) : 0,
   tram: 0, geo: 0, uturn: link && tr.moving && !tr.straight ? 1 : 0, req: hex(sp.req), secTop: X.secTop, ago229: !many ? -1 : link ? 0 : silent,
   n239: Math.floor(talking() * 10), n229: many ? Math.floor(talking() * 10) : 0, nHello: Math.floor(talking()),
   crcErr: 0, beside: 0, invert: 0, hydEn: 0, raise: 2, lower: 4},
  out: {bits: bits + rcRelayBit(t), on: hex(on), noRelay: hex(noRelay(fn)), onHigh: true, fn: fn}, peers: peers(),
  spr: {bar: S.r2(sp.bar, 2), lpm: S.r2(sp.lpm, 2), total: S.r2(sp.total, 1), master: true, volts: X.sensors & 1 ? S.r2(0.5 + sp.bar / X.pmax * 4, 2) : 0,
   pulses: Math.round(sp.total * X.ppl), noise: 0, peak: S.r2(pk.bar, 2), peakAgo: Math.max(0, Math.floor(t - pk.t)), peakOpen: pk.open},
  cal: {sensors: X.sensors, ppl: X.ppl, pmax: X.pmax, pdiv: X.pdiv}, ft: flowTest(),
  rate: rt, rc: rcStatus(rt, link, on, sp.kmh),
  tool: {n: TOOL_CM.length, n235: link ? 1 : 0, cm: TOOL_CM},
  log: X.ev.slice()};
}
const settings = () => ({apSsid: X.ap, staOn: X.staOn, staSsid: X.sta, staPassSet: X.staPassSet, host: X.host, sensors: X.sensors, ppl: X.ppl,
 ipLast: X.ipLast, subnet: X.subnet, pmax: X.pmax, pdiv: X.pdiv, rate: X.rate, nzSp: X.nzSp, nzFl: X.nzFl, nzBar: X.nzBar, pLow: X.pLow,
 pHigh: X.pHigh, fTol: X.fTol, rcOn: X.rc.on, rcUp: X.rc.up, rcDown: X.rc.down, rcBy: X.rc.by, rcBand: X.rc.band, rcGain: X.rc.gain,
 rcTravel: X.rc.travel, relays: RELAYS, valvePins: VALVE_PINS});
const number = (v, lo, hi) => /^\d{1,5}$/.test(String(v)) && +v >= lo && +v <= hi;   // argNumber

const printable = (v, lo, hi) => typeof v === "string" && v.length >= lo && v.length <= hi && /^[\x20-\x7E]*$/.test(v);
// "192.168.1" -> "192.168.1" with the numbers tidied, or "" when it is not three numbers 0-255 (parseSubnet) or starts
// with 0, 127 or 224 and above (subnetUsable)
function subnet(text) {
 const m = /^(\d+)\.(\d+)\.(\d+)$/.exec(String(text || "").trim());
 if (!m) return "";
 const n = m.slice(1).map(Number);
 return n.every(v => v <= 255) && n[0] !== 0 && n[0] !== 127 && n[0] < 224 ? n.join(".") : "";
}
// a Wi-Fi network's name: 1 to 32 bytes, no control characters; letters with accents are taken (networkName)
const networkName = v => typeof v === "string" && !/[\x00-\x1F\x7F]/.test(v) && (n => n >= 1 && n <= 32)(new TextEncoder().encode(v).length);
function wifiPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 if (!printable(b.apSsid || "", 1, 32)) return S.err(400, "own network name: 1 to 32 characters");
 if (b.apPass && !printable(b.apPass, 8, 63)) return S.err(400, "own network password: 8 to 63 characters");
 const staOn = b.staOn === "1", staSsid = b.staSsid || "";
 if (staOn && !networkName(staSsid)) return S.err(400, "tractor network name: 1 to 32 characters (a letter with an accent counts as 2)");
 if (b.staPass && !printable(b.staPass, 8, 63)) return S.err(400, "tractor network password: 8 to 63 characters");
 if (!/^[A-Za-z0-9](?:[A-Za-z0-9-]{0,22}[A-Za-z0-9])?$/.test(b.host || "")) return S.err(400, "name: 1 to 24 letters, digits or -, no spaces");
 const net = subnet(b.subnet);
 if (!net) return S.err(400, "subnet: three numbers, like 192.168.1 (the first 1 to 223, not 127)");
 if (b.ipLast !== undefined && !number(b.ipLast, 2, 254)) return S.err(400, "module IP last number: 2 to 254");
 if (+b.ipLast === 126 || +b.ipLast === 130) return S.err(400, "module IP last number: 126 and 130 are the AiO boards' own");
 if (b.staPass || staSsid !== X.sta) X.staPassSet = !!b.staPass;   // a new network without a password: an open one
 Object.assign(X, {ap: b.apSsid, staOn: staOn, sta: staSsid, host: b.host, subnet: net, ipLast: b.ipLast === undefined ? X.ipLast : +b.ipLast});
 if (b.apPass) X.pass = b.apPass;
 event("network settings saved from the page, restarting");
 restart(3000);
 return S.ok({ok: true, restart: true});
}
// "Search for networks" (GET /api/scan, zNet.ino apiScan): busy for 2 s, then the networks the pretend module hears
let scanAt = -1;
function scan() {
 const t = T();
 if (scanAt < 0 || t - scanAt > 10) { scanAt = t; return S.ok({busy: true}); }
 if (t - scanAt < 2) return S.ok({busy: true});
 scanAt = -1;
 return S.ok({busy: false, list: [{s: "Farm WiFi", r: -58, c: 6, open: false}, {s: "Phone hotspot", r: -66, c: 1, open: false},
  {s: "Workshop", r: -77, c: 11, open: false}, {s: "Guest", r: -84, c: 6, open: true}]});
}
// apiCalibPost: the pulses per litre comes only when the page changed that field; a change is refused while a flow meter
// test runs, and from then on the value is not a test's
function calibPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 const ppl = b.ppl === undefined ? X.ppl : parseFloat(b.ppl) || 0, pmax = b.pmax === undefined ? X.pmax : parseFloat(b.pmax) || 0, pdiv = b.pdiv === undefined ? X.pdiv : parseFloat(b.pdiv) || 0;
 const sensors = b.sensors === undefined ? X.sensors : parseInt(b.sensors, 10);
 if (!(ppl > 1 && ppl < 100000)) return S.err(400, "pulses per litre: 1 to 100000");
 if (!(pmax > 0.5 && pmax < 100)) return S.err(400, "sensor range: 0.5 to 100 bar");
 if (!(pdiv > 0.1 && pdiv <= 1)) return S.err(400, "divider: 0.1 to 1");
 if (!(sensors >= 0 && sensors <= 3)) return S.err(400, "sensors: 0 to 3");
 if (ppl !== X.ppl) {
  if (X.ft && X.ft.run) return S.err(400, "a flow meter test is running: stop or cancel it before changing the pulses per litre");
  X.ftUsed = 0;
 }
 Object.assign(X, {sensors: sensors, ppl: ppl, pmax: pmax, pdiv: pdiv});
 event("saved: " + ["no sensors", "pressure sensor", "flow meter", "pressure sensor + flow meter"][sensors] + ", " + ppl.toFixed(1) + " pulses/L, " + pmax.toFixed(1) + " bar sensor, divider " + pdiv.toFixed(3));
 return S.ok();
}
// apiSprayPost: target rate, nozzles, pressure limits, flow tolerance (argFloat: digits and one dot)
function sprayPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 const num = (k, lo, hi) => { if (b[k] === undefined) return X[k]; const v = String(b[k]);   // (what does not come stays)
  return /^\d*\.?\d*$/.test(v) && v.length >= 1 && v.length <= 8 && v !== "." && +v >= lo && +v <= hi ? +v : null; };
 const v = {rate: num("rate", 0, 2000), nzSp: num("nzSp", 0, 5), nzFl: num("nzFl", 0, 50), nzBar: num("nzBar", 0.1, 50), pLow: num("pLow", 0, 50), pHigh: num("pHigh", 0, 50), fTol: num("fTol", 1, 100)};
 if (v.rate === null) return S.err(400, "target rate: 0 to 2000 L/ha");
 if (v.nzSp === null) return S.err(400, "nozzle spacing: 0 to 5 m");
 if (v.nzFl === null) return S.err(400, "nozzle flow: 0 to 50 L/min");
 if (v.nzBar === null) return S.err(400, "chart pressure: 0.1 to 50 bar");
 if (v.pLow === null) return S.err(400, "minimum pressure: 0 to 50 bar");
 if (v.pHigh === null) return S.err(400, "maximum pressure: 0 to 50 bar");
 if (v.pHigh > 0 && v.pLow >= v.pHigh) return S.err(400, "the minimum pressure must be below the maximum");
 if (v.fTol === null) return S.err(400, "flow tolerance: 1 to 100 %");
 v.fTol = Math.round(v.fTol);
 Object.assign(X, v);
 event("saved: target " + v.rate.toFixed(0) + " L/ha, nozzles every " + v.nzSp.toFixed(2) + " m, " + v.nzFl.toFixed(2) + " L/min at " + v.nzBar.toFixed(1) +
  " bar, " + v.pLow.toFixed(1) + "-" + v.pHigh.toFixed(1) + " bar, flow +-" + v.fTol + " %");
 return S.ok();
}
// apiRcPost: the regulating valve's two outputs, what the control follows, and on or off; on is refused without what it needs
function rcPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 const int = (k, lo, hi) => b[k] === undefined ? X.rc[k] : number(b[k], lo, hi) ? +b[k] : null;   // (what does not come stays)
 const on = int("on", 0, 1), up = int("up", 0, RC_OUTPUTS), down = int("down", 0, RC_OUTPUTS), by = int("by", 0, 1), band = int("band", 1, 20), gain = int("gain", 1, 10);
 const tv = String(b.travel), travel = b.travel === undefined ? X.rc.travel : /^\d*\.?\d*$/.test(tv) && tv.length >= 1 && tv.length <= 8 && tv !== "." && +tv >= 2 && +tv <= 60 ? +tv : null;
 if (on === null) return S.err(400, "automatic: 0 or 1");
 if (up === null || down === null) return S.err(400, "the valve: two outputs of this board, or none and none for no valve");
 if (!up !== !down || (up && up === down)) return S.err(400, "the valve needs two different outputs (none and none: no valve)");
 if (up && (up > RELAYS) !== (down > RELAYS)) return S.err(400, "the valve goes on two relays or on the two valve pins, not one of each");
 if (by === null) return S.err(400, "follows: 0 the flow meter, 1 the pressure");
 if (band === null) return S.err(400, "hold within: 1 to 20 %");
 if (gain === null) return S.err(400, "response: 1 to 10");
 if (travel === null) return S.err(400, "valve travel: 2 to 60 s");
 if (on && !up) return S.err(400, "automatic needs the valve's two outputs");
 if (on && X.rate <= 0) return S.err(400, "automatic needs a target rate (Spraying card)");
 if (on && by === 0 && !(X.sensors & 2)) return S.err(400, "following the flow meter needs it ticked (Sensors card)");
 if (on && by === 1 && !(X.sensors & 1 && X.nzFl > 0 && X.nzSp > 0)) return S.err(400, "following the pressure needs the sensor and the nozzle values");
 Object.assign(X.rc, {on: on, up: up, down: down, by: by, band: band, gain: gain, travel: travel, pushDir: 0, pushT: -1, moveT: -9});
 event(!up ? "saved: rate control, no valve" : "saved: rate control " + (on ? "on" : "off") + ", valve on " + (up > RELAYS ? "outputs " : "relays ") + up + " (raise) and " + down +
  " (lower), by " + (by ? "pressure" : "flow") + ", within " + band + " %, " + travel.toFixed(0) + " s, response " + gain);
 return S.ok();
}
// + and - beside the valve (apiRcMovePost, rcJog): one pulse of 0.3 s
// the valve's relay that is on now (rcRelayBits): for the 0.3 s after a press of + or -, when the valve is on relays
function rcRelayBit(t) {
 const c = X.rc, n = t - c.moveT < 0.3 ? (c.dir > 0 ? c.up : c.down) : 0;
 return n && n <= RELAYS ? 2 ** (n - 1) : 0;
}
function rcMovePost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 if (b.dir !== "up" && b.dir !== "down") return S.err(400, "dir: up or down");
 const c = X.rc;
 if (!c.up) return S.err(409, "no valve: set its two outputs first");
 c.pulses++; c.dir = b.dir === "up" ? 1 : -1; c.moveT = T();
 if (c.dir > 0) c.upMs += 300; else c.downMs += 300;
 return S.ok();
}
// The highest pressure so far, when, and whether a section was open then (zSensors.ino pressurePeakTick); followed at
// each status. A module that started again, or a pressure sensor unticked, starts it again.
function peak(sp, t, on) {
 const bar = X.sensors & 1 ? sp.bar : 0;
 if (!X.peak || t < X.peak.t || !(X.sensors & 1) || bar > X.peak.bar) X.peak = {bar: bar, t: t, open: on !== 0};
 return X.peak;
}
// "Forget" beside the highest pressure (apiPeakPost)
function peakPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 X.peak = null;
 event("highest pressure forgotten from the page");
 return S.ok();
}
function totalPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 X.totalBase = sprayer().raw;
 event("total set to 0 from the page");
 return S.ok();
}
// zSensorTest.ino: the flow meter test. The pretend meter gives METER_PPL pulses a litre whatever the page's value says,
// counted from Start to Stop; the tests saved are kept (the newest first, 10 at most), a restart loses a test not saved
const METER_PPL = 450, TESTS_KEPT = 10;
function ftNow() {
 const f = X.ft;
 if (!f) return {pulses: 0, s: 0, bar: -1};
 if (!f.run) return {pulses: f.pulses, s: f.s, bar: f.bar};
 const sp = sprayer();
 return {pulses: Math.max(0, Math.round((sp.raw - f.raw0) * METER_PPL)), s: Math.max(0, Math.round(T() - f.t0)), bar: X.sensors & 1 ? S.r2(sp.bar, 2) : -1};
}
function flowTest() {
 const f = X.ft, n = ftNow(), kept = X.tests || [];
 return {run: !!(f && f.run), done: !!(f && !f.run), pulses: n.pulses, s: n.s, bar: n.bar, at: f ? f.at : "", kept: kept.length, tested: !!X.ftUsed && X.ppl === X.ftUsed};
}
function flowTestPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 const f = X.ft, n = ftNow();
 if (b.do === "start") {
  if (!(X.sensors & 2)) return S.err(400, "the flow meter is not ticked as fitted (Sensors)");
  if (f && f.run) return S.err(400, "a test is already running");
  if (f) return S.err(400, "the last test waits for its litres: save it or cancel it first");
  const at = printable(b.at || "", 0, 19) ? b.at || "" : "";
  X.ft = {run: true, at: at, raw0: sprayer().raw, t0: T()};
  event("flow meter test started" + (at ? " at " + at : ""));
 } else if (b.do === "stop") {
  if (!f || !f.run) return S.err(400, "no test running");
  X.ft = {run: false, at: f.at, pulses: n.pulses, s: n.s, bar: n.bar};
  event("flow meter test stopped: " + n.pulses + " pulses in " + n.s + " s");
 } else if (b.do === "cancel") {
  if (!f) return S.err(400, "no test to cancel");
  event("flow meter test cancelled: " + n.pulses + " pulses in " + n.s + " s not kept");
  X.ft = null;
 } else if (b.do === "save") {
  if (!f || f.run) return S.err(400, "no test to save: start one and stop it first");
  if (b.pulses !== undefined && +b.pulses !== f.pulses) return S.err(409, "another test waits now: look at its pulses and save again");
  const litres = /^\d*\.?\d*$/.test(b.litres || "") && String(b.litres || "").length <= 8 ? parseFloat(b.litres) : NaN;   // argFloat
  if (!(litres >= 0.1 && litres <= 10000)) return S.err(400, "litres measured: 0.1 to 10000");
  if (!f.pulses) return S.err(400, "the meter counted no pulses: is it wired, and did the liquid go through it?");
  const ppl = f.pulses / litres, use = b.use === "1";
  if (!(ppl > 1 && ppl < 100000)) return S.err(400, "that gives under 1 or over 100000 pulses per litre: check the litres");
  X.tests = [{at: f.at, pulses: f.pulses, s: f.s, l: S.r2(litres, 2), ppl: S.r2(ppl, 1), bar: f.bar, before: X.ppl, used: use}].concat(X.tests || []).slice(0, TESTS_KEPT);
  event("flow meter test: " + f.pulses + " pulses / " + litres.toFixed(2) + " L = " + ppl.toFixed(1) + " pulses/L, " + (use ? "now in use" : "not used")
   + " (was " + X.ppl.toFixed(1) + ")");
  if (use) X.ppl = X.ftUsed = S.r2(ppl, 1);
  X.ft = null;
  return S.ok({ok: true, ppl: S.r2(ppl, 1), used: use, ft: flowTest()});
 } else return S.err(400, "do: start, stop, cancel or save");
 return S.ok({ok: true, ft: flowTest()});
}
function restartPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 event("restart from the page");
 restart(3000);
 return S.ok({ok: true, restart: true});
}
// a new program (.bin in a form, the password in the address): the Update library takes only an ESP32 image (first byte
// 0xE9); after the restart the module runs it (which program, version and build: the text its /api/status starts with)
async function updatePost(q, body) {
 if (q.get("pw") !== X.pass) return S.err(403, "wrong password");
 const f = body instanceof FormData ? body.get("bin") : null;
 event("program update: " + ((f && f.name) || "file"));
 const h = f && f.size ? new Uint8Array(await f.slice(0, 1).arrayBuffer()) : [];
 if (h[0] !== 0xE9) { event("update: failed"); return S.err(500, "update failed, the old program stays"); }
 const m = /\{"fw":"([^"]+)","ver":"([^"]*)","built":"([^"]*)"/.exec(new TextDecoder("latin1").decode(await f.arrayBuffer()));
 event("update: " + f.size + " bytes written, restarting");
 if (m && m[1] === FW) { X.ver = m[2]; X.built = m[3]; }
 restart(4000);
 return S.ok({ok: true, restart: true});
}

S.hook(async (method, path, q, body) => {
 if (T() < 0) return S.OFFLINE;
 events();
 const b = S.form(body), get = method === "GET", post = method === "POST";
 let r = null;
 if (get && path === "/api/status") r = S.ok(status());
 else if (get && path === "/api/settings") r = S.ok(settings());
 else if (post && path === "/api/wifi") r = wifiPost(b);
 else if (get && path === "/api/scan") r = scan();
 else if (post && path === "/api/calib") r = calibPost(b);
 else if (post && path === "/api/spray") r = sprayPost(b);
 else if (post && path === "/api/total") r = totalPost(b);
 else if (post && path === "/api/flowtest") r = flowTestPost(b);
 else if (get && path === "/api/flowtests") r = S.ok({tests: X.tests || []});
 else if (post && path === "/api/peak") r = peakPost(b);
 else if (post && path === "/api/rc") r = rcPost(b);
 else if (post && path === "/api/rc/move") r = rcMovePost(b);
 else if (post && path === "/api/restart") r = restartPost(b);
 else if (post && path === "/api/update-check") r = b.pw !== X.pass ? S.err(403, "wrong password") : S.ok();   // apiUpdateCheck: nothing changed
 S.save(KEY, X);
 return r;
});
// the program update comes as an upload with progress (XMLHttpRequest)
S.hookXhr(async (path, q, body) => {
 if (T() < 0) return S.OFFLINE;
 if (path !== "/api/update") return S.err(404, "Not found");
 const r = await updatePost(q, body);
 S.save(KEY, X);
 return r;
});
})();
