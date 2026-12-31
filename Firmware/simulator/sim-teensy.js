/* sim-teensy.js - the web page simulator: the Teensy page (zWebPage.h) with a pretend module behind it.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator, see README.md there).
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// The page's requests, as zWeb.ino webDispatch() takes them, answered by the pretend module of sim-common.js;
// the firmware update (POST /api/ota) as an upload with its progress; the strip at the top with the choices.
"use strict";
(function () {
const S = window.AioSim, KEY = "aiosim.teensy", M = S.Module(KEY);
S.bar("Made-up values, no module behind this page. Park the tractor to try the update and the calibrations.",
 ["gps", "imu", "motor", "prog", "xiao", "wimu", "can", "mach", "impl", "park"], [KEY]);
// Our machine modules have a page of their own (the seed drill's, the sprayer's): a link to the one of the chosen
// implement at the end of the Machine tab's card, the way its IP on the Machine tab would open it on the tractor.
// Not with the official module (no page).
if (S.opt.mach === "nano" || S.opt.mach === "two") {
 const link = () => {
  const card = document.querySelector("#t-machine .card");
  if (!card) return;
  const p = document.createElement("p"), a = document.createElement("a"), seeder = S.opt.impl === "seeder";
  p.className = "note";p.id = "simModuleLink";
  const q = new URLSearchParams();
  if (S.opt.park !== S.CHOICES.park.dflt) q.set("park", S.opt.park);
  a.href = (seeder ? "../seeder/" : "../sprayer/") + (q.toString() ? "?" + q.toString() : "");
  a.textContent = seeder ? "the seed drill module's own page" : "the sprayer module's own page";
  p.append("In the simulator: open ", a, ". On the tractor it is at http://" + M.st.net + ".123/ (its own Wi-Fi network: http://192.168.4.1/).");
  card.appendChild(p);
 };
 if (document.body) link(); else document.addEventListener("DOMContentLoaded", link);
}
S.hook((method, path, q, body) => {
 if (M.offline()) return S.OFFLINE;
 M.progress();
 const b = S.form(body), after = parseInt(q.get("after") || "0", 10) || 0, get = method === "GET", post = method === "POST";
 let r = null;
 // the receiver bridge has the loop: only its own POSTs and a restart (zWeb.ino webDispatch)
 if (post && M.st.pass && path !== "/api/rxpass" && path !== "/api/reboot") r = S.err(409, "the receiver bridge is on (GPS tab): stop it first");
 else if (get && path === "/api/status") r = S.ok(M.status(true));
 else if (get && path === "/api/log") r = S.ok(M.log(after));
 else if (get && path === "/api/settings") r = S.ok(M.settingsJson());
 else if (post && path === "/api/settings") r = M.settingsPost(b);
 else if (get && path === "/api/diag") r = S.ok(M.diag());
 else if (get && path === "/api/gps") r = S.ok(M.gps());
 else if (post && path === "/api/gps") r = M.gpsPost(b);
 else if (get && path === "/api/um982") r = S.ok(M.umGet(after));
 else if (post && path === "/api/um982") r = M.umPost(b);
 else if (post && path === "/api/imu") r = M.imuPost(b);
 else if (get && path === "/api/note") r = S.ok(M.noteJson());
 else if (post && path === "/api/note") r = M.notePost(typeof body === "string" ? body : "");
 else if (get && path === "/api/can") r = !q.has("from") ? S.ok(M.canGet()) : /^\d{1,14}$/.test(q.get("from")) && +q.get("from") <= 0xFFFFFFFF ? {text: M.canLogGet(+q.get("from"))} : S.err(400, "invalid value for from");
 else if (post && path === "/api/can") r = M.canPost(b);
 else if (post && path === "/api/keya") r = M.keyaPost(b);
 else if (get && path === "/api/wimu") r = {text: M.wimuCsv(Math.max(0, parseInt(q.get("from") || "0", 10) || 0))};
 else if (get && path === "/api/rxdump") r = {code: 404, text: "No settings read yet"};
 else if (get && path === "/api/rxpass") r = S.ok(M.rxPassGet());
 else if (post && path === "/api/rxpass") r = M.rxPassPost(b);
 else if (post && path === "/api/revert") r = M.revert("web");
 else if (post && path === "/api/reboot") { M.line("[web] restart requested"); M.restart(3000); r = S.ok(); }
 M.save();
 return r;
});
S.hookXhr(async (path, q, body) => {
 if (M.offline()) return S.OFFLINE;
 if (path !== "/api/ota") return S.err(404, "Not found");
 if (M.st.pass) return S.err(409, "the receiver bridge is on (GPS tab): stop it first");
 const r = await M.ota(q, body);
 M.save();
 return r;
});
})();
