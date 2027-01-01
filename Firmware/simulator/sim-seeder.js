/* sim-seeder.js - the web page simulator: the seed drill module's page (Seeder/Seeder_ESP32/dPage.h) with a pretend Relay24_ESP32 behind it.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator, see README.md there).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The seed drill module's answers (zNet.ino: apiStatus, apiSettingsGet, apiWifiPost, apiScan, apiRelaysPost, apiRestartPost, the
// program update on /api/update, apiUpdateCheck). The sections the program asks for come from the pretend tractor of sim-common.js, the
// same the Teensy page's Machine tab shows: Renato's no-till seed drill, 19 sections on the Relay24_ESP32 board (24 relays,
// relay 1 follows section 1 and so on, "Sections on the seed drill" set to 19 on its Settings tab), on the network cable.
// No pressure or flow sensor.
// The own-network password is the module's default, agopengps.
"use strict";
(function () {
const S = window.AioSim, KEY = "aiosim.seeder", MKEY = "aiosim.seeder.module", M = S.Module(MKEY);
const B = S.BUILD.seeder || {}, FW = B.name || "Seeder_ESP32", VER = B.version || "0.1";
const IMPL = S.IMPL, RELAYS = 24, BOARD = "Relay24_ESP32";
const AP = "Seeder-4E7C";                                       // from the ESP32's factory MAC, as zSettings.ino makes it
// sta: on the tractor network (the cable); lost: was, until LOST_AT s (the cable unplugged); ap: the cable not plugged in
const NET = S.opt.wifi, LOST_AT = 24;
const X = S.load(KEY, () => ({t0: Date.now() - S.RUNNING * 1000, ap: AP, pass: "agopengps", staOn: false, sta: "", staPassSet: false,
 host: "seeder", subnet: "192.168.5", ipLast: 123, first: 1, secs: IMPL.sections, secTop: 0, ev: [], evAt: -1}));
const T = () => (Date.now() - X.t0) / 1000;
S.bar("Made-up values, no board behind this page. Password agopengps. Park the tractor to close the sections." +
 " \"Tractor network lost\" = the network cable unplugged.",
 ["wifi", "other", "park"], [KEY, MKEY]);

// on the tractor network from 2.5 s on the cable (3.2 s on the tractor's Wi-Fi, when chosen on the page instead);
// the program talks (PGN 239 at 10 Hz, and 229 with it on the 19 sections) from 5.5 s
const cut = () => NET === "ap" || (NET === "lost" && T() > LOST_AT);
const staUp = () => X.staOn && !!X.sta && T() > 3.2 && !cut();
const ethUp = () => !X.staOn && T() > 2.5 && !cut();
const netUp = () => staUp() || ethUp();
const linkOk = () => netUp() && T() > 5.5;
const ip = () => X.subnet + "." + X.ipLast;
const apIp = () => X.subnet === "192.168.4" ? "192.168.40.1" : "192.168.4.1";   // apIp() of the program
const reach = () => NET !== "ap" && (!X.staOn || !!X.sta);          // set up to be on the tractor network
const talking = () => !reach() ? 0 : Math.max(0, Math.min(T(), NET === "lost" ? LOST_AT : Infinity) - 5.5);   // s the program has talked

// the module's own messages: m:ss and the text, the last 12, as logEvent() keeps them
function event(x, t) {
 const s = Math.max(0, Math.floor(t === undefined ? T() : t));
 X.ev.push(Math.floor(s / 60) + ":" + String(s % 60).padStart(2, "0") + " " + x);
 if (X.ev.length > 12) X.ev.shift();
}
function events() {
 const sta = X.staOn && !!X.sta, eth = !X.staOn;
 const L = [[0.2, "own network '" + X.ap + "' at " + apIp() + (X.staOn ? ", joining the tractor's Wi-Fi" : ", tractor network on the cable")],
  [0.3, "ready: module IP " + ip() + " on the tractor network, page at " + apIp()]];
 if (sta && NET !== "ap") L.push([3.2, "joined '" + X.sta + "', IP " + ip() + ", -58 dBm"]);
 if (eth && NET !== "ap") L.push([2.5, "network cable connected, IP " + ip() + ", 100 Mbit/s"]);
 if ((sta || eth) && NET !== "ap") {
  L.push([5.6, "machine config from the program: lift off, raise 2 s, lower 4 s, outputs normal"]);
  // the module logs the first eight; AgOpenWeb's pin config has sections 1-8 here
  L.push([5.7, "output functions from the program: relays 1 2 3 4 5 6 7 8" + (X.first ? " (not used: the relays follow the sections in a row)" : "")]);
  if (NET === "lost") L.push([LOST_AT, sta ? "lost the tractor network '" + X.sta + "'" : "network cable: no link (unplugged, or the switch is off)"]);
 }
 if ((sta || eth) && NET !== "ap" && S.opt.other === "ok") L.push([4, "sprayer module Sprayer-2B61 at " + X.subnet + ".124"]);
 if ((sta || eth) && NET !== "ap" && S.opt.other === "clash") {
  const n = Math.min(RELAYS, X.secs || 31);
  L.push([4, "seed drill module " + OTHER + " at " + X.subnet + ".123, sections " + sectionList(2 ** n - 1)]);
 }
 // what the other modules show is logged when it changes, as peersTick() does: when the other module is first heard,
 // and when this module's IP or its relay 1 changes it later (always: the line goes in, at its time, unlike the rest)
 const p = peers(Array.from({length: RELAYS}, (_, i) => relayFn(i))), at = Math.max(4.1, X.evAt);
 if (p.sameIp !== (X.pSame || "")) {
  L.push([at, p.sameIp ? "same IP " + ip() + " as " + p.sameIp + ": change one of them (Module tab)" : "no other module has IP " + ip() + " now", true]);
  X.pSame = p.sameIp;
 }
 if (p.twice + "|" + p.twiceWith !== (X.pTwice || "0|")) {
  const tw = parseInt(p.twice, 16), one = (tw & (tw - 1)) === 0;
  L.push([at + 0.01, tw ? (one ? "section " : "sections ") + sectionList(tw) + ": the relays of the other module " + p.twiceWith + " follow " +
   (one ? "it" : "them") + " too" : "no section on two modules now", true]);
  X.pTwice = p.twice + "|" + p.twiceWith;
 }
 L.sort((a, b) => a[0] - b[0]);
 const tB = T();
 for (const [t, x, always] of L) if (always || (t > X.evAt && t <= tB)) event(x, t);
 X.evAt = tB;
}
// sections as the module's log writes them (sectionList): 1-19, or 1, 3-5
function sectionList(m) {
 const r = [];
 for (let k = 1; k <= 31; k++) {
  if (!((m >>> (k - 1)) & 1)) continue;
  let e = k;
  while (e < 31 && ((m >>> e) & 1)) e++;
  r.push(e > k ? k + "-" + e : String(k));
  k = e;
 }
 return r.join(", ");
}
// the module restarts: offMs without an answer, then up again from 0
function restart(offMs) {
 setTimeout(() => { X.t0 = Date.now() + offMs; X.ev = []; X.evAt = -1; X.secTop = 0; X.pSame = ""; X.pTwice = "0|"; S.save(KEY, X); }, 500);
}

// what the seed drill is doing: the program's request and the relays (they follow at once, applyOutputs)
function seeder() {
 const link = linkOk(), sp = M.sprayerAt(link ? undefined : NET === "lost" ? LOST_AT : 0);
 const req = link || NET === "lost" ? sp.cmd : 0, on = link ? sp.cmd : 0;     // the request stays as last heard while the program is silent
 return {req: req, on: on, kmh: sp.main ? M.tractor(Math.max(0, M.T())).kmh : 0};
}

// what relay i does (relayFn): with X.first, sections in a row from that one; else the program's pin config (sections 1-8);
// nothing past the seed drill's last section (X.secs; 0 = no limit)
const top = () => X.secs || 64;
const relayFn = i => X.first ? (X.first + i <= top() ? X.first + i : 0) : i < 8 && i + 1 <= top() ? i + 1 : 0;
const hex = v => v.toString(16);                                    // sections as the module sends them (jsonHex)
// the sections this module should drive that no relay follows (noRelaySections, all 64 as the module's): with the pin config, or
// with another seed drill module heard, the drill's and those asked for that neither this module's relays nor the other
// module's follow; with the relays in a row and no other module, only those asked for past the drill (all, when relay 1
// is past it)
function noRelay(fn) {
 const mask = n => (1n << BigInt(Math.min(64, Math.max(0, n)))) - 1n;
 const drill = mask(X.secs), asked = mask(X.secTop);
 let mine = 0n;
 fn.forEach(f => { if (f >= 1 && f <= 64) mine |= 1n << BigInt(f - 1); });
 const others = peers(fn).list.filter(q => q.kind === "seed drill"), theirs = others.reduce((s, q) => s | BigInt("0x" + q.secs), 0n);
 if (!X.first || others.length) return (drill | asked) & ~mine & ~theirs;
 if (!X.secs) return 0n;
 return X.first > X.secs ? drill : asked & ~drill;
}

const OTHER = "Seeder-91D0";                                     // the second seed drill module of the "Other modules" choice
// the other modules on the tractor network, as their "I am here" tells (zPgnPeers.ino, peersJson), the "Other modules" choice:
// none; a sprayer at .124 (a front tank); or a second seed drill module left as it came: IP .123, relay 1 follows section 1
function peers(fn) {
 const none = {list: [], sameIp: "", twice: "0", twiceWith: ""};
 if (S.opt.other === "0" || !netUp() || T() < 4) return none;      // heard a second or so after the network is up
 if (S.opt.other === "ok") return {list: [{name: "Sprayer-2B61", kind: "sprayer", ip: X.subnet + ".124", secs: "ff", ago: 0}], sameIp: "", twice: "0", twiceWith: ""};
 let mine = 0, theirs = 0;
 fn.forEach(f => { if (f >= 1 && f <= 31) mine |= 1 << (f - 1); });
 for (let k = 1; k <= Math.min(RELAYS, X.secs || 31); k++) theirs |= 1 << (k - 1);      // its relays 1-24 follow sections 1-24
 const name = OTHER, twice = (mine & theirs) >>> 0;
 return {list: [{name: name, kind: "seed drill", ip: X.subnet + ".123", secs: hex(theirs >>> 0), ago: 0}], sameIp: X.ipLast === 123 ? name : "",
  twice: hex(twice), twiceWith: twice ? name : ""};
}

function status() {
 const t = T(), up = netUp(), link = linkOk(), sd = seeder(), tr = M.tractor(Math.max(0, M.T()));
 const silent = NET === "lost" && t > LOST_AT ? Math.floor(t - LOST_AT) : -1;     // s since the program was last heard
 const many = IMPL.sections > 16, fn = Array.from({length: RELAYS}, (_, i) => relayFn(i));
 let bits = 0, on = 0;                                              // the relays on, and the sections they open
 fn.forEach((f, i) => { if (f >= 1 && f <= 31 && (sd.on >> (f - 1)) & 1) { bits += 2 ** i; on |= 1 << (f - 1); } });
 for (let k = 31; k > X.secTop; k--) if ((sd.req >> (k - 1)) & 1) { X.secTop = k; break; }
 return {fw: FW, ver: X.ver || VER, built: X.built || B.built || S.BUILD.built || "Oct 25 2026 09:00:00", board: BOARD, kind: "Seeder", up: Math.floor(t),
  heap: 231000 + Math.round(S.wob(t, 1500, 0.2)), name: X.ap,
  wifi: {ap: X.ap, apIp: apIp(), apCl: 1, staOn: X.staOn, sta: X.sta, up: up, staUp: staUp(), eth: true, ethUp: ethUp(), ip: up ? ip() : "", ipLast: X.ipLast,
   rssi: staUp() ? -58 + Math.round(S.wob(t, 3, 0.1)) : 0, host: X.host, subnet: X.subnet},
  aog: {link: link, via: "", ago239: link ? 0 : silent, agoHello: link ? 0 : silent, kmh: S.r2(sd.kmh, 1), hyd: link ? (tr.moving && !tr.straight ? 2 : 1) : 0,
   tram: 0, geo: 0, uturn: link && tr.moving && !tr.straight ? 1 : 0, req: hex(sd.req), secTop: X.secTop, ago229: !many ? -1 : link ? 0 : silent,
   n239: Math.floor(talking() * 10), n229: many ? Math.floor(talking() * 10) : 0, nHello: Math.floor(talking()),
   crcErr: 0, beside: 0, invert: 0, hydEn: 0, raise: 2, lower: 4},
  out: {bits: bits, on: hex(on), first: X.first, secs: X.secs, noRelay: hex(noRelay(fn)), onHigh: true, fn: fn},
  peers: peers(fn), log: X.ev.slice()};
}
const settings = () => ({apSsid: X.ap, staOn: X.staOn, staSsid: X.sta, staPassSet: X.staPassSet, host: X.host, eth: true, ipLast: X.ipLast,
 first: X.first, secs: X.secs, subnet: X.subnet});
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
function relaysPost(b) {
 if (b.pw !== X.pass) return S.err(403, "wrong password");
 if (b.first !== undefined && !number(b.first, 0, 64)) return S.err(400, "first section: 0 to 64");
 if (b.secs !== undefined && !number(b.secs, 0, 64)) return S.err(400, "sections: 0 to 64");
 const secs = b.secs !== undefined ? +b.secs : X.secs, first = b.first !== undefined ? +b.first : X.first;
 if (first && secs && first > secs) return S.err(400, "relay 1 cannot follow section " + first + ": the seed drill has " + secs + " sections");
 X.first = first;
 if (b.secs !== undefined) X.secs = +b.secs;
 event(X.first ? "relays 1-" + RELAYS + " follow sections " + X.first + "-" + Math.min(top(), X.first + RELAYS - 1) : "relays follow the program's pin config");
 if (X.secs) event("the seed drill has " + X.secs + " sections");
 return S.ok();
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
 else if (post && path === "/api/relays") r = relaysPost(b);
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
