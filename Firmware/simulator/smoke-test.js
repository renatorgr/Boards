// smoke-test.js - opens the built simulator in a browser and goes through its pages, as a check before it is published.
// Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator, see README.md there).
// Written 2026 by Claude (Anthropic) for renatorgr.
// The history of changes is in the README changelog and in the git log.
// Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
// SPDX-License-Identifier: GPL-3.0-or-later
//
// node Firmware/simulator/smoke-test.js <site folder> [screenshot folder]   (needs the playwright package)
//
// Serves the site under /Boards/ as GitHub Pages does, opens the Teensy page with each receiver, the XIAO
// page and the seed drill and sprayer modules' pages, waits for the pretend module, clicks every tab and fails on
// a script error in the page or a tab that shows nothing. GitHub itself is not asked: the version check gets the
// site's firmware.json (or a copy with a newer build in it) instead of https://renatorgr.github.io/Boards/firmware.json. Also installs the firmware's own .hex on a parked module, end to end, saves the first section the
// seed drill's relays follow and the sprayer's calibration (the pages' own password question is answered). Also opens the sprayer
// and Teensy pages inside a frame with the sandbox of an AgOpenWeb web card, where the browser's confirm() and prompt() do
// nothing: the pages' own question box must show there, fit the card and answer. A browser dialog on any page fails the check.
// Enter in a password box does what its button does; an empty box or a held Enter does nothing.
// An installation with a wrong password is told in its box at once, before anything is downloaded or sent.
"use strict";
const fs = require("fs"), path = require("path"), http = require("http");
const {chromium} = require("playwright");
const site = path.resolve(process.argv[2] || "_site"), shots = process.argv[3] ? path.resolve(process.argv[3]) : "";
const TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css"};
const fail = [];
// an AgOpenWeb web card's frame (AgOpenWeb Docs/ADD_ON_CARDS.md): no allow-modals, so alert / confirm / prompt show nothing in it
const CARD_SANDBOX = "allow-scripts allow-same-origin allow-forms allow-popups allow-downloads";
// the whole check takes about five minutes on GitHub, its two halves side by side, and grows with every page feature it opens
// (9 minutes one after the other in December 2026); a browser that hangs must not hold the Action for hours
const watchdog = setTimeout(() => { console.log("FAILED: the check did not finish in 10 minutes"); process.exit(1); }, 10 * 60 * 1000);

const server = http.createServer((q, r) => {
 const u = decodeURIComponent(q.url.split("?")[0]);
 if (!u.startsWith("/Boards/")) { r.writeHead(404); r.end(); return; }
 if (u === "/Boards/_card") {   // the check only: a pretend AgOpenWeb web card around a page of the site (?src=/Boards/...), served from
  // the same address as the page because Chromium refuses a loopback page inside a frame of a page from nowhere (about:blank)
  const src = (new URL(q.url, "http://127.0.0.1").searchParams.get("src") || "").replace(/"/g, "&quot;");
  r.writeHead(200, {"Content-Type": "text/html; charset=utf-8"});
  r.end('<!doctype html><html><body style="margin:0"><iframe sandbox="' + CARD_SANDBOX + '" src="' + src + '" style="width:480px;height:320px;border:0;display:block"></iframe></body></html>');
  return;
 }
 let f = path.join(site, u.slice("/Boards/".length));
 if (!f.startsWith(site)) { r.writeHead(403); r.end(); return; }
 if (fs.existsSync(f) && fs.statSync(f).isDirectory()) f = path.join(f, "index.html");
 if (!fs.existsSync(f)) { r.writeHead(404); r.end(); return; }
 r.writeHead(200, {"Content-Type": TYPES[path.extname(f)] || "application/octet-stream"});
 r.end(fs.readFileSync(f));
});

// what the version check finds on GitHub: the site's firmware.json, or a copy changed by `newer`
const published = newer => { const j = JSON.parse(fs.readFileSync(path.join(site, "firmware.json"), "utf8")); if (newer) newer(j); return JSON.stringify(j); };
const LATER = "Dec 31 2099 23:59:59";

async function page(browser, url, what, newer) {
 // a browser context of its own (as browser.newPage makes), in which a check can open a second tab (otherTab)
 const ctx = await browser.newContext({viewport: {width: 1000, height: 1100}}), pg = await ctx.newPage();
 pg.once("close", () => { ctx.close().catch(() => {}); });
 pg.on("pageerror", e => fail.push(what + ": " + e));
 pg.on("console", m => { if (m.type() === "error" && !/Failed to load resource|net::ERR/.test(m.text())) fail.push(what + ": console " + m.text()); });
 // inside an AgOpenWeb web card the browser's alert / confirm / prompt show nothing (the frame has no allow-modals): the pages ask
 // with their own question box (#ask) instead, so a browser dialog is a fault
 pg.on("dialog", d => { fail.push(what + ": the browser's own dialog opened («" + d.message() + "»); it would show nothing in a web card"); d.dismiss(); });
 await ctx.route(/^https:\/\/(api\.github\.com|github\.com|raw\.githubusercontent\.com)\//, r => r.abort());
 await ctx.route("https://renatorgr.github.io/Boards/firmware.json", r => r.fulfill({status: 200, contentType: "application/json",
  headers: {"Access-Control-Allow-Origin": "*"}, body: published(newer)}));
 await pg.goto(url);
 return pg;
}
const shot = async (pg, name) => { if (shots) await pg.screenshot({path: path.join(shots, name + ".png"), fullPage: true}); };
async function expect(pg, what, sel, re) {
 const t = (await pg.locator(sel).first().textContent() || "").trim();
 if (!re.test(t)) fail.push(what + ": " + sel + " shows «" + t + "», expected " + re);
}
// the same, for what comes a moment after a click (the module's answer, its events): waits up to ms for it
async function expectSoon(pg, what, sel, re, ms = 5000) {
 try {
  await pg.waitForFunction(([s, src, fl]) => new RegExp(src, fl).test(((document.querySelector(s) || {}).textContent || "").trim()),
   [sel, re.source, re.flags], {timeout: ms});
 } catch (e) { /* reported by expect() below */ }
 await expect(pg, what, sel, re);
}
// what a page's save sends, without the password: only what was changed on it, or a page left open puts back what another page
// changed meanwhile (a maximum pressure, the WAS check). `save`: what the page runs, `url`: where it goes
async function saveSends(pg, what, url, save, want) {
 const sent = await pg.evaluate(async ([u, run]) => {
  const f = window.fetch; let body = null;
  window.fetch = (a, o) => { if (String(a) === u && o && o.method === "POST") body = String(o.body); return f(a, o); };
  new Function(run)(); for (let i = 0; i < 60 && body === null; i++) await new Promise(r => setTimeout(r, 50));
  window.fetch = f; return body === null ? "(nothing)" : [...new URLSearchParams(body)].filter(x => x[0] !== "pw").map(x => x.join("=")).join("&"); }, [url, save]);
 if (sent !== want) fail.push(what + ": the save sends «" + sent + "», expected «" + want + "»");
}
// a value saved, then put back and saved again while the first save is on its way (1 s): the module ends with the last one. `el`: the
// field, `save`: what the page runs, `key`: the setting in GET `url0`
async function savedTwice(pg, what, el, save, url, url0, key) {
 const [was, now] = await pg.evaluate(async ([el, run, url, url0, key]) => {
  const f = window.fetch, e = document.querySelector(el), was = e.value, other = e.options ? [...e.options].map(o => o.value).find(v => v !== was) : String(+was + 1);
  window.fetch = async (a, o) => { if (String(a) === url && o && o.method === "POST") await new Promise(r => setTimeout(r, 1000)); return f(a, o); };
  e.value = other; new Function(run)(); await new Promise(r => setTimeout(r, 300)); e.value = was; new Function(run)();
  await new Promise(r => setTimeout(r, 4000)); window.fetch = f;
  const j = await (await f(url0)).json(), s = j.settings || j; return [was, String(s[key])]; }, [el, save, url, url0, key]);
 if (now !== was) fail.push(what + ": a value put back while its save was on its way is lost: the module has «" + now + "», not «" + was + "»");
}
// a module that stops answering part way: the readings go pale instead of staying as if they were now, and come back with it
async function goesPale(pg, what, tab, ms) {
 await pg.evaluate(() => { window.__f = window.fetch;
  window.fetch = (u, o) => new Promise((yes, no) => { if (o && o.signal) o.signal.addEventListener("abort", () => no(new DOMException("aborted", "AbortError"))); }); });
 const is = async o => { try { await pg.waitForFunction(([t, v]) => getComputedStyle(document.querySelector(t)).opacity === v, [tab, o], {timeout: ms + 4000}); return true; } catch (e) { return false; } };
 if (!await is("0.45")) fail.push(what + ": the last readings stay as if they were now with the module silent");
 await pg.evaluate(() => { window.fetch = window.__f; });
 if (!await is("1")) fail.push(what + ": the readings stay pale with the module answering again");
}
// no text leaves its card on the open tab, in three columns and on a phone: one value too long to stay on one line (dd.nw) pushes the
// card's whole column out (the drill's RTCM card, 23 Dec 2026). `patch`: put in each /api/status first, for the long values that
// the pretend module does not play
async function inCards(pg, what, patch) {
 await pg.evaluate(p => { const f = window.__fetch0 = window.fetch; window.fetch = async (u, o) => { const r = await f(u, o);
  if (!/\/api\/status/.test(String(u)) || !r.ok) return r;
  const j = await r.json(); for (const k in p) if (j[k]) Object.assign(j[k], p[k]);
  return new Response(JSON.stringify(j), {status: 200, headers: {"Content-Type": "application/json"}}); }; }, patch);
 await pg.waitForTimeout(1500);
 const was = pg.viewportSize();
 for (const width of [1100, 360]) {
  await pg.setViewportSize({width, height: was.height}); await pg.waitForTimeout(150);
  const out = await pg.evaluate(() => { const l = [];
   for (const dd of document.querySelectorAll("section:not(.hidden) .card dd")) {
    if (!dd.offsetParent) continue;
    const g = document.createRange(); g.selectNodeContents(dd);
    const by = Math.round(g.getBoundingClientRect().right - dd.closest(".card").getBoundingClientRect().right);
    if (by > 0) l.push("#" + dd.id + " «" + dd.textContent + "» by " + by + " px"); }
   return l; });
  if (out.length) fail.push(what + ", " + width + " px wide: text leaves its card: " + out.join(", "));
 }
 await pg.setViewportSize(was);
 await pg.evaluate(() => { window.fetch = window.__fetch0; });
}
// the CAN tab's "Record": through its steps with "Next step", then the saved file: SavvyCAN's CSV, every frame of the recording in
// order of time, and its notes at the end with the tractor, the identifiers by name and a marker for each step
async function canRecording(pg, what) {
 what += ": Record";
 if (await pg.isVisible("#crGo")) fail.push(what + ": the recording is not folded away at first");
 await pg.click("#crDet summary");
 await pg.fill("#crWho", "Test tractor, 100% stock");
 await pg.click("#crGo");
 await expectSoon(pg, what, "#crStep", /wheels straight/);
 await expectSoon(pg, what, "#crNote", /^step 1 of 6 · \d+ s left · \d+ frames of 6 identifiers$/);
 for (let k = 2; k <= 6; k++) { await pg.waitForTimeout(300); await pg.click("#crNext"); await expectSoon(pg, what, "#crNote", new RegExp("^step " + k + " of 6 ")); }
 if (await pg.isVisible("#crNext")) fail.push(what + ": the last step still offers a next one");
 let t = "";
 try {
  const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 8000}), pg.click("#crStop")]);
  if (!/^can-recording-\d{8}-\d{4}\.csv$/.test(dl.suggestedFilename())) fail.push(what + ": the file is named " + dl.suggestedFilename());
  t = fs.readFileSync(await dl.path(), "utf8");
 } catch (e) { fail.push(what + ": no file saved: " + e.message); return; }
 await expect(pg, what, "#crNote", /^\d+ frames of 6 identifiers saved in Downloads \(can-recording-[\d-]+\.csv\)$/);
 const L = t.split("\n"), rows = L.filter(l => /^\d/.test(l)), notes = L.filter(l => l[0] === "#");
 if (L[0] !== "Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8") fail.push(what + ": not SavvyCAN's first line: " + L[0]);
 const bad = rows.find(l => !/^\d{9},[0-9A-F]{8},(true|false),Rx,0,8,([0-9A-F]{2},){8}$/.test(l));
 if (bad || rows.length < 100) fail.push(what + ": " + rows.length + " frames, one of them wrong: " + bad);
 if (rows.some((l, i) => i && +l.slice(0, 9) < +rows[i - 1].slice(0, 9))) fail.push(what + ": the frames are not in order of time");
 // the Keya sends 50 Hz: none left out between two answers of the module
 const keya = rows.filter(l => l.slice(10, 18) === "07000001").map(l => +l.slice(0, 9)), gap = Math.max(...keya.slice(1).map((v, i) => v - keya[i]));
 if (keya.length < 2) fail.push(what + ": " + keya.length + " frames of the Keya");
 const ids = new Set(rows.map(l => l.slice(10, 18))).size; if (ids !== 6) fail.push(what + ": " + ids + " identifiers in the file, not 6");
 if (gap > 21000) fail.push(what + ": a hole of " + gap + " us between two frames of the Keya");
 for (const w of ["# # SavvyCAN log notes v1", "# Test tractor%2C 100%25 stock", "# - 0x0CAC1CD2: ", "# ## Markers", " s: wheels straight", " s: other guidance steering"])
  if (!notes.some(l => l.indexOf(w) >= 0)) fail.push(what + ": the notes lack " + w);
 if (notes.some(l => l.indexOf(",") >= 0) || L.indexOf(notes[0]) <= L.lastIndexOf(rows[rows.length - 1])) fail.push(what + ": the notes are not at the end, or hold a comma");
 const marks = l => l.map(x => /^# - (\d+\.\d{6}) s: /.exec(x)).filter(m => m).map(m => +m[1]), m1 = marks(notes);
 if (m1.length !== 6 || m1[0] > 0.2 || m1.some((v, i) => i && v < m1[i - 1] + 0.25)) fail.push(what + ": the steps' times are " + m1.join(", "));
 // the bus silent after the first answer, then the module restarts, seen by the page's status first: the steps keep their times and the
 // file is saved before the page is loaded again
 what += ", silent bus and restart";
 await pg.evaluate(() => { window.__old = 1; const f = window.fetch; let n = -1; window.fetch = async (u, o) => {
  if (!/\/api\/can\?from=/.test(String(u))) return f(u, o);
  if (n >= 0) return new Response([n, n, 0].map(v => String(v).padStart(10, "0")).join(",") + "\n");
  await new Promise(r => setTimeout(r, 300)); const t = await (await f(u, o)).text(); n = +t.split(",")[1]; return new Response(t); }; });
 await pg.click("#crGo");
 await expectSoon(pg, what, "#crNote", /^step 1 of 6 · \d+ s left · [1-9]/);
 await pg.waitForTimeout(700); await pg.click("#crNext");
 try {
  const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 15000}), pg.evaluate(() => fetch("/api/reboot", {method: "POST"}))]);
  const n = fs.readFileSync(await dl.path(), "utf8").split("\n").filter(l => l[0] === "#"), m2 = marks(n);
  if (!n.some(l => /Cut short: the module restarted$/.test(l))) fail.push(what + ": the file does not say that the module restarted");
  if (m2.length !== 2 || m2[1] < m2[0] + 0.7) fail.push(what + ": the steps' times are " + m2.join(", "));
  if (await pg.evaluate(() => { crRun(); return !!cr; })) fail.push(what + ": a new recording starts while the page is about to load again");
  await pg.waitForFunction(() => !window.__old, null, {timeout: 8000});
 } catch (e) { fail.push(what + ": " + e.message); }
 // the restart seen by the frames' own answer first: the file is saved then, and the browser still gets its 2 s to take it
 what = what.replace("silent bus and restart", "restart seen by the frames first");
 await pg.reload(); await pg.waitForTimeout(1500); await pg.click('nav button[data-t="can"]');
 if (!(await pg.isVisible("#crGo"))) await pg.click("#crDet summary");
 await pg.evaluate(() => { window.__old = 1; const f = window.fetch; window.__low = 0; window.fetch = async (u, o) => {
  if (window.__low && /\/api\/can\?from=/.test(String(u))) return new Response("0000000000,0000000000,0000000000\n");
  const r = await f(u, o); if (!window.__low || !/\/api\/status/.test(String(u))) return r;
  const s = JSON.parse(await r.text()); s.up = 1; for (let i = 0; i < 200 && cr; i++) await new Promise(r => setTimeout(r, 25));   // the frames' answer first
  return new Response(JSON.stringify(s)); }; });
 await pg.click("#crGo");
 await expectSoon(pg, what, "#crNote", /^step 1 of 6 · \d+ s left · [1-9]/);
 try {
  await Promise.all([pg.waitForEvent("download", {timeout: 8000}), pg.evaluate(() => { window.__low = 1; })]);
  await pg.waitForTimeout(1500);
  if (await pg.evaluate(() => !!cr)) fail.push(what + ": the recording had not ended 1.5 s after its file");
  if (!(await pg.evaluate(() => window.__old))) fail.push(what + ": the page is loaded again before the file is taken");
  await pg.waitForFunction(() => !window.__old, null, {timeout: 8000});
 } catch (e) { fail.push(what + ": " + e.message); }
 // the pretend module, not asked for its frames for 6 s (the CAN tab asks): those left out are told, the ones kept keep their numbers
 await pg.waitForTimeout(1500); await pg.click('nav button[data-t="log"]');
 const g = await pg.evaluate(async () => { const row = async n => (await (await fetch("/api/can?from=" + n)).text()).split("\n");
  let a = await row(JSON.parse(await (await fetch("/api/can")).text()).row); await new Promise(r => setTimeout(r, 1000));
  a = await row(+a[0].split(",")[1]); await new Promise(r => setTimeout(r, 6000)); const n = +a[0].split(",")[1], b = await row(n);
  return [n, +b[0].split(",")[0], parseInt(a[a.length - 2], 16), parseInt(b[1], 16)]; });
 if (!(g[1] > g[0] && g[3] > g[2])) fail.push(what + ": after a pause the module gives " + g.join(", "));
}
// the pages' own question box (ask / askText / askShow in the pages) answered with OK as soon as it opens, as a person would;
// `text` is typed into its field first (the module's password, when it asks for one). What each box said is kept for asked()
// below. Stays on after the page reloads itself (a restart); holdAsk(pg, true) leaves the boxes to the check for a while
// the dot a page puts on its Firmware button when a newer firmware is on GitHub: the class, and the dot itself drawn (::after)
async function dotShown(pg, sel) {
 return pg.evaluate(s => { const b = document.querySelector(s); if (!b || !b.classList.contains("new")) return false;
  const a = getComputedStyle(b, "::after");
  return a.content !== "none" && a.display !== "none" && a.visibility === "visible" && parseFloat(a.width) > 0 && parseFloat(a.height) > 0
   && a.backgroundColor !== "rgba(0, 0, 0, 0)" && a.backgroundColor !== "transparent"; }, sel);
}
async function answerAsk(pg, text) {
 const js = "(()=>{if(window.__askAuto)return;window.__askAuto=1;window.__asked=[];" +
  "const go=()=>{const a=document.getElementById('ask');if(!a||a.hidden||window.__askHold)return;" +
  "window.__asked.push(document.getElementById('askBox').innerText);const i=document.getElementById('askIn');" +
  "if(i&&!i.hidden)i.value=" + JSON.stringify(text || "") + ";document.getElementById('askYes').click();};" +
  "const start=()=>{const a=document.getElementById('ask');if(!a)return;new MutationObserver(go).observe(a,{attributes:true,attributeFilter:['hidden']});go();};" +
  "document.readyState==='loading'?document.addEventListener('DOMContentLoaded',start):start();})()";
 await pg.addInitScript(js);
 await pg.evaluate(js);
}
// what the boxes answered by answerAsk said since the last call (title, rows, verdict, text and buttons, one string each)
async function asked(pg) { return pg.evaluate(() => { const a = window.__asked || []; window.__asked = []; return a; }); }
async function holdAsk(pg, on) { await pg.evaluate(v => { window.__askHold = v; }, on); }
// the last box answered says `re`
async function askedSays(pg, what, re) {
 const a = await asked(pg);
 if (!a.length || !re.test(a[a.length - 1])) fail.push(what + ": the box should say " + re + ", it said " + JSON.stringify(a.length ? a[a.length - 1] : "nothing"));
}
// a page of the site inside an AgOpenWeb web card: the server's /Boards/_card, an iframe with the card's sandbox at the smallest
// card size, 480 x 320. There the browser's confirm() and prompt() return false / null without showing anything, which the check
// first makes sure of (otherwise the frame is not testing what a card does). Gives the page and its frame (null: not loaded)
async function card(browser, port, src, what) {
 const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/_card?src=" + encodeURIComponent(src), what);
 pg.removeAllListeners("dialog"); pg.removeAllListeners("console");
 let native = 0, probing = true;   // the check's own confirm() and prompt() below: Chromium logs "Ignored call to 'confirm()'" for them
 pg.on("dialog", d => { native++; d.dismiss(); });
 pg.on("console", m => { if (m.type() === "error" && !/Failed to load resource|net::ERR/.test(m.text()) && !(probing && /Ignored call to '(confirm|prompt)\(\)'/.test(m.text()))) fail.push(what + ": console " + m.text()); });
 await pg.waitForTimeout(2500);
 const base = "http://127.0.0.1:" + port + src.split("#")[0], fr = pg.frames().find(f => f.url().startsWith(base));
 if (!fr) { fail.push(what + ": the page did not load inside the frame"); return [pg, null]; }
 const r = await fr.evaluate(() => [window.confirm("test"), window.prompt("test")]);
 if (native || r[0] !== false || r[1] !== null) fail.push(what + ": the frame does not behave as a web card (confirm " + r[0] + ", prompt " + r[1] + ", dialogs " + native + ")");
 await pg.waitForTimeout(300); probing = false;
 return [pg, fr];
}
// the box shown (true) or gone (false) within 200 ms, or up to 5 s more on a busy runner: a chosen file is read before its box opens,
// which took over 200 ms on GitHub on 24 Dec 2026 (the sprayer's, in the main run after the .hex): the check failed, nothing was
// published and the module pages kept offering the build before
async function askState(fr, shown) {
 await fr.waitForTimeout(200);
 try { await fr.locator("#ask").waitFor({state: shown ? "visible" : "hidden", timeout: 5000}); } catch (e) { /* reported below */ }
 return (await fr.locator("#ask").isVisible()) === shown;
}
// the question box open in the card: its text, whether it asks to type something, inside the 480 x 320, the OK button 44 px high
async function askShown(fr, what, re, withInput, title) {
 if (!(await askState(fr, true))) { fail.push(what + ": the question box did not open"); return; }
 await expect(fr, what, "#askText", re);
 if (title) await expect(fr, what, "#askTitle", title);
 if ((await fr.locator("#askIn").isVisible()) !== withInput) fail.push(what + ": the question " + (withInput ? "has no field to type in" : "should not ask to type anything"));
 const b = await fr.locator(".askBox").boundingBox(), y = await fr.locator("#askYes").boundingBox();
 if (!b || b.x < 0 || b.y < 0 || b.x + b.width > 480 || b.y + b.height > 320) fail.push(what + ": the question box does not fit the card (" + JSON.stringify(b) + ")");
 if (!y || y.height < 44) fail.push(what + ": the OK button is under 44 px high (" + (y && y.height) + ")");
}
async function askClosed(fr, what, how) {
 if (!(await askState(fr, false))) fail.push(what + ": " + how + " does not close the question");
}
// an install box open: a wrong password typed and Install pressed. The page asks the module first (POST /api/update-check), so
// the box stays open and says so under the field, which is emptied, and Install is on again: nothing is sent (24 Nov 2026)
async function wrongPassword(fr, what) {
 await fr.fill("#askIn", "wrongpass"); await fr.click("#askYes");
 await expectSoon(fr, what, "#askErr", /^Wrong password: nothing was sent\. Type it again\.$/);
 if (!(await fr.locator("#ask").isVisible())) fail.push(what + ": the box closed with a wrong password (the file would be refused only after it went up)");
 if (await fr.inputValue("#askIn") !== "") fail.push(what + ": the wrong password stays in the box");
 if (await fr.locator("#askYes").isDisabled()) fail.push(what + ": Install stays off after a wrong password");
 // the line is in sight, not under the box's buttons (they stay at its bottom in a small web card)
 const seen = await fr.evaluate(() => { const e = document.getElementById("askErr"), r = e.getBoundingClientRect();
  const at = document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2); return r.height > 0 && !!at && (at === e || e.contains(at)); });
 if (!seen) fail.push(what + ": the wrong-password line is hidden (under the buttons or out of the box)");
}

// the pretend module (its state in the tab's sessionStorage under `key`) given an own-network password that is not its default,
// then the page opened again: a box that offered the default by itself, not the password typed, is then caught. The pretend
// module saves its state after every answer, so the page going away is kept from writing the old one back
async function simPassword(fr, what, key, pw) {
 await fr.evaluate(([k, v]) => { const x = JSON.parse(sessionStorage.getItem(k)); x.pass = v; sessionStorage.setItem(k, JSON.stringify(x));
  const set = Storage.prototype.setItem; Storage.prototype.setItem = function (a, b) { if (a !== k) set.call(this, a, b); };
  location.reload(); }, [key, pw]);
 await fr.waitForTimeout(2500);
 const now = await fr.evaluate(k => { try { return JSON.parse(sessionStorage.getItem(k)).pass; } catch (e) { return null; } }, key);
 if (now !== pw) fail.push(what + ": the pretend module's password could not be changed for the check (" + now + ")");
}
// another tab of the same browser opens the page: the password typed in the first is not offered there (kept in that tab only,
// in sessionStorage; localStorage is shared by every tab and outlives them)
async function otherTab(pg, port, src, what) {
 const tab = await pg.context().newPage();
 await tab.goto("http://127.0.0.1:" + port + src); await tab.waitForTimeout(1500);
 if (await tab.inputValue("#pwW") !== "") fail.push(what + ": another tab of the same browser offers the password (it must stay in its own tab)");
 await tab.close();
}
// the password kept, on a module page (`key`: its sessionStorage key, `pw`: the module's password; from the Firmware tab): the
// refusal of a request sent with an older password does not take away a newer one; a password another web card of the page in
// this tab kept is the one offered in the next box; Save and restart with a new own-network password whose answer is lost
// leaves none offered (the module may have the new one or the old one). The module restarts at the end (saved with `pw` again)
async function pwRules(fr, what, key, pw) {
 const kept = await fr.evaluate(async () => {   // Restart module sent with a wrong password, a newer one typed before the refusal comes
  pwSet("older123");
  const f = window.fetch; let go; const gate = new Promise(r => { go = r; });
  window.fetch = async (u, o) => { const r = await f(u, o); window.fetch = f; await gate; return r; };
  const sent = post("/api/restart", {}, "msgProg", "older123");
  await new Promise(r => setTimeout(r, 100)); pwSet("newer123"); go(); await sent;
  return $("pwW").value; });
 if (kept !== "newer123") fail.push(what + ": the refusal of an older password took away the newer one (" + JSON.stringify(kept) + ")");
 await fr.evaluate(k => sessionStorage.setItem(k, "another1"), key);   // as a second card of the page in this tab would
 await fr.click("#restart");
 await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
 if (await fr.inputValue("#askIn") !== "another1") fail.push(what + ": the password another card of the page kept is not the one offered");
 // the other card keeps another one while the box is open: the box shows it, unless something was typed there
 await fr.evaluate(k => { sessionStorage.setItem(k, "another2"); dispatchEvent(new StorageEvent("storage", {key: k})); }, key);
 if (await fr.inputValue("#askIn") !== "another2") fail.push(what + ": an open box keeps offering the password the other card replaced");
 await fr.fill("#askIn", "typed123");
 await fr.evaluate(k => { sessionStorage.setItem(k, "another3"); dispatchEvent(new StorageEvent("storage", {key: k})); }, key);
 if (await fr.inputValue("#askIn") !== "typed123") fail.push(what + ": the other card's password replaced one typed in the open box");
 await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
 await fr.click('nav button[data-t="module"]'); await fr.waitForTimeout(300);
 await fr.fill("#pwW", pw); await fr.fill("#apPass", pw);
 await fr.evaluate(() => { const f = window.fetch; window.fetch = async (u, o) => { const r = await f(u, o);
  if (String(u).endsWith("/api/wifi")) { window.fetch = f; throw new TypeError("Failed to fetch"); } return r; }; });
 await fr.click("button:has-text('Save and restart the module')");
 await askShown(fr, what, /^Save and restart the module\? Its Wi-Fi goes off/, false);
 await fr.click("#askYes");
 await expectSoon(fr, what, "#msgWifi", /^no answer$/);
 if (await fr.inputValue("#pwW") !== "") fail.push(what + ": Save with a new password and its answer lost, a password is still offered");
}
async function teensy(browser, port, q, name) {
 const what = "Teensy page " + (q || "(defaults)");
 const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/" + q, what);
 await pg.waitForTimeout(2500);
 await expect(pg, what, "#ghVer", /^[\d.]+(, built .+)? installed$/);
 if (await pg.locator('nav button[data-t="firmware"].new').count()) fail.push(what + ": the Firmware tab is marked new with nothing newer");
 await expect(pg, what, "#hdr", /_AiO_WEB · 192\.168\.5\.126/);
 await expect(pg, what, "#ttl", /^Teensy · Tractor$/);   // the role in the title, and in the tab with the module's name
 const tab = "Simulator · Teensy · Tractor · " + await pg.evaluate(async () => (await (await fetch("/api/status")).json()).net.mdns);   // the module's own name
 if (!/ · AiO-[0-9A-F]{4}$/.test(tab) || await pg.title() !== tab) fail.push(what + ": the tab's title should be «" + tab + "», not «" + await pg.title() + "»");
 if (await pg.evaluate(() => getComputedStyle(document.querySelector("header")).boxShadow) !== "none") fail.push(what + ": a tractor's page has the implement's orange band");
 if (!q) {   // before the module first answers: "connecting…" in the title and the tab, never a role it does not know yet
  const w = what + ", before the module answers", p2 = await page(browser, "about:blank", w);
  await p2.addInitScript(() => {   // /api/status held until the test lets it go: the pretend module's fetch hook is wrapped as the page sets it
   let f = window.fetch, go; const held = new Promise(r => { go = r; }); window.statusGo = go;
   Object.defineProperty(window, "fetch", {configurable: true, get: () => f,
    set: v => { f = async (u, o) => { if (String((u && u.url) || u).includes("/api/status")) await held; return v(u, o); }; }});
  });
  await p2.goto("http://127.0.0.1:" + port + "/Boards/teensy/");
  await p2.waitForTimeout(1500);
  const b = await p2.evaluate(() => ({tab: document.title, ttl: $("ttl").textContent, hdr: $("hdr").textContent}));
  if (b.tab !== "Simulator · Teensy · connecting…" || b.ttl !== "Teensy · connecting…" || b.hdr !== "")
   fail.push(w + ": the tab, the title and the grey line should read «Simulator · Teensy · connecting…», «Teensy · connecting…» and nothing, not " + JSON.stringify(b));
  await p2.evaluate(() => window.statusGo());
  await expectSoon(p2, w, "#ttl", /^Teensy · Tractor$/);   // and the role once it answers
  await p2.close();
 }
 await expect(pg, what, "#simBar", /SIMULATOR/);
 if (!(await pg.locator("#dot.on, #dot.warn").count())) fail.push(what + ": the page is not connected to the pretend module");   // orange: no program talking yet
 await shot(pg, name + "-status");
 for (const t of ["log", "settings", "gps", "imu", "machine", "firmware", "status"]) {
  const b = pg.locator('nav button[data-t="' + t + '"]');
  if (!(await b.isVisible())) continue;
  await b.click();
  await pg.waitForTimeout(t === "gps" ? 2500 : 700);
  if (!(await pg.locator("#t-" + t).isVisible())) fail.push(what + ": tab " + t + " does not show");
  if (t !== "status") await shot(pg, name + "-" + t);
 }
 await expect(pg, what, "#log", /\[boot\]/);
 const spr = /impl=sprayer/.test(q), ours = !/mach=(aog|v26|0)/.test(q);   // our module chosen (not the official one, the AiO v26, none)
 if (!/mach=0|park=1|wimu=port/.test(q)) {   // the seed drill's 19 sections (PGN 229 and its module's PGN 237), or the sprayer's 8 (parked, or
  // autosteer waiting for the wheel IMU's first turn: nothing asked yet)
  const n = spr ? 8 : 19;
  if ((await pg.locator("#mSec span").count()) !== n) fail.push(what + ": the Machine tab does not show " + n + " sections");
  await expect(pg, what, "#mSecFrom", /mach=aog/.test(q) ? /^hello reply/ : /^PGN 237/);
  await expect(pg, what, "#mIp", /mach=two/.test(q) ? /^192\.168\.5\.123, 192\.168\.5\.124$/ : /^192\.168\.5\.123$/);
 }
 // our module: the Machine tab links to its page (the seed drill's or the sprayer's)
 const la = pg.locator("#simModuleLink a"), link = (await la.count()) ? await la.getAttribute("href") : null;
 if (!!link !== ours) fail.push(what + ": the link to the module's page " + (ours ? "is missing" : "shows without our module"));
 else if (ours && !(spr ? /^\.\.\/sprayer\//.test(link) : /^\.\.\/seeder\//.test(link))) fail.push(what + ": the module link goes to " + link);
 const p160 = ours && spr;   // only the sprayer has sensors: the seed drill's module sends no PGN 160
 if ((await pg.locator("#mSprayCard").count()) !== 1) fail.push(what + ": the Machine tab has no Sprayer (PGN 160) card");
 else if ((await pg.locator("#mSprayCard.hidden").count() === 0) !== p160) fail.push(what + ": the Sprayer (PGN 160) card " + (p160 ? "is missing" : "shows without PGN 160"));
 if (p160) await expect(pg, what, "#mAlarms", /^none$/);   // its PGN 161 read too: the alarm bits
 if (p160) await expect(pg, what, "#mRate", / · target 240 L\/ha$/);   // and its target, the sprayer page's (Renato's red nozzles)
 if (p160) {
  // the target saved on the sprayer page (this tab's session), read at each answer: another target, saved with other choices (the
  // sprayer page's link carries only the tractor's); none (0: the module sends none); a state from before Renato's red nozzles,
  // which this page takes as the sprayer page does and saves at once, with the choices it has
  const seed = (r, red, opt) => pg.evaluate(([r, red, opt]) => { const S = window.AioSim, k = S.SPRAYER_KEY, x = S.load(k, () => ({}));
   x.rate = r; x.nzFl = red ? 1.6 : 0.8; if (red) x.redNozzles = true; else delete x.redNozzles; if (opt) x.opt = opt; S.save(k, x); }, [r, red, opt]);
  await seed(180, true, "the sprayer page's other choices");
  await expectSoon(pg, what + ", a target of 180 saved on the sprayer page", "#mRate", / · target 180 L\/ha$/);
  await seed(0, true);
  await expectSoon(pg, what + ", a target of 0 saved on the sprayer page", "#mRate", /^[^·]+$/);
  await seed(120, false, "the sprayer page's other choices");
  await expectSoon(pg, what + ", a sprayer state from before the red nozzles", "#mRate", / · target 240 L\/ha$/);
  const x = await pg.evaluate(() => JSON.parse(sessionStorage.getItem(window.AioSim.SPRAYER_KEY)));
  if (x.rate !== 240 || x.nzFl !== 1.6 || !x.redNozzles || x.opt !== "the sprayer page's other choices")
   fail.push(what + ": the sprayer state from before the red nozzles is saved as "
    + JSON.stringify({rate: x.rate, nzFl: x.nzFl, redNozzles: x.redNozzles, opt: x.opt}) + ", not as the sprayer page takes it, with its choices");
  // no sensor ticked on the sprayer page: the module sends no PGN 160, so the card goes; ticked again, it is back
  const sensors = n => pg.evaluate(n => { const S = window.AioSim, k = S.SPRAYER_KEY, x = S.load(k, () => ({})); x.sensors = n; S.save(k, x); }, n);
  const card = shown => pg.waitForFunction(shown => document.querySelector("#mSprayCard").classList.contains("hidden") !== shown, shown, {timeout: 6000});
  await sensors(0);
  await card(false).catch(() => fail.push(what + ": the Sprayer card stays with no sensor ticked on the sprayer page"));
  await sensors(3);
  await card(true).catch(() => fail.push(what + ": the Sprayer card is not back with the sensors ticked again"));
 }
 return pg;
}

// the firmware's own .hex, if the version folder has one (the Arduino IDE's export, vX.Y_AiO_WEB.ino.hex)
const hex = fs.readdirSync(path.join(__dirname, "..")).filter(d => /^v[\d.]+_AiO_WEB$/.test(d)).sort().map(d => path.join(__dirname, "..", d))
 .map(d => fs.readdirSync(d).filter(f => f.endsWith(".hex")).map(f => path.join(d, f))).flat().pop();

// the start page, the AgOpenGPS settings page and the Teensy page
async function teensyPages(browser, port) {
 const start = await page(browser, "http://127.0.0.1:" + port + "/Boards/", "start page");
 await expect(start, "start page", "h1", /simulator/);
 await shot(start, "start");
 await start.close();
 // the AgOpenGPS settings page (AgOpenWeb's planner makes its own turns since December 2026): Renato's sprayer and seed drill,
 // the fields in AgOpenGPS's names and centimetres, the drawing, a wrong input refused
 {
  const what = "AgOpenGPS settings page";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/aow-settings/", what);
  await pg.waitForTimeout(500);
  await expect(pg, what, "h1", /^Set up AgOpenGPS from your measures$/);
  await expect(pg, what, "#aowNote", /^For AgOpenGPS, not for AgOpenWeb any more\..*Radius, the Distance from boundary and the Settling distance/);
  // it opens on Renato's Case and front sprayer, in AgOpenGPS's centimetres: AutoSteer steers the Maxxum no further than 23°
  if ((await pg.inputValue("#steer")) !== "23") fail.push(what + ": the Maxxum should open with its Max Steer Angle, 23°");
  if ((await pg.inputValue("#wheelbase")) !== "270" || (await pg.inputValue("#axleToTool")) !== "480") fail.push(what + ": the fields should be in cm: the Maxxum's 270 cm wheelbase, the boom's Hitch Length 270 + 210 cm");
  await expect(pg, what, "#steerLabel", /^Max Steer Angle \(°\)AutoSteer\. AgOpenGPS never steers further/);
  await expect(pg, what, "#axleToToolLabel", /^Hitch Length \(cm\)Tool › Hitch\. From the rear axle \(the pivot\)/);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^7\.7 m$/);        // 1.2 × (2.7 ÷ tan 23°) = 7.6, up to 7.7
  await expect(pg, what, "#results tbody tr[data-key=radius] td:first-child", /^U-Turn → U-Turn Radius$/);
  // the rest: a tractor whose AutoSteer steers to 42°, so the drawbar and the roller's stop set the radius
  await pg.fill("#steer", "42"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^3\.6 m$/);       // 1.2 × (2.7 ÷ tan 42°) = 3.6: no 4 m floor in AgOpenGPS
  await expect(pg, what, "#results tbody tr[data-key=distance] td.v", /^6\.4 m$/);     // distance from boundary: the 8 m boom's end plus the 1 m margin
  await expect(pg, what, "#results tbody tr[data-key=extension] td.v", /^8 m$/);       // AgOpenGPS's tip: 2 × the radius, whole metres
  await expect(pg, what, "#results tbody tr[data-key=smoothing] td.v", /^14 \(leave it\)$/);
  await expect(pg, what, "#results tbody tr[data-key=tram] td.v", /^800 cm \(every 1 pass\)$/);
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Wide\), skip 0$/);
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^16 m \(2 tool widths\)$/);
  await expect(pg, what, "#legend", /the turn line, the Distance from boundary \(6\.4 m\) inside the edge/);
  if (await pg.locator("#results tbody tr[data-key=hitch], #results tbody tr[data-key=goAround], #edge").count()) fail.push(what + ": AgOpenWeb's rows and its field edge choice should be gone");
  if ((await pg.$$eval("#results tbody tr[data-key]", trs => trs.map(t => t.dataset.key).join(","))) !== "extension,smoothing,radius,distance,tram,style,headland,spacing,rMin") fail.push(what + ": the rows should come in AgOpenGPS's order");
  // the reasons hide behind an arrow on each row, and the header's arrow opens them all
  if (await pg.locator("#results tbody tr.why:visible").count()) fail.push(what + ": the reasons should start hidden");
  await pg.click("#results tbody tr[data-key=radius] button.why"); await pg.waitForTimeout(200);
  await expect(pg, what, "#results tbody tr[data-key=radius] + tr.why td", /tightest radius 3 m/);
  if ((await pg.locator("#results tbody tr.why:visible").count()) !== 1) fail.push(what + ": one arrow should open one reason");
  await pg.click("#allWhy"); await pg.waitForTimeout(200);
  if ((await pg.locator("#results tbody tr.why:visible").count()) !== (await pg.locator("#results tbody tr[data-key]").count())) fail.push(what + ": the header arrow should open every reason");
  await pg.click("#allWhy"); await pg.waitForTimeout(200);
  if (await pg.locator("#results tbody tr.why:visible").count()) fail.push(what + ": the header arrow should close every reason again");
  if ((await pg.locator("#turns tbody tr").count()) !== 2) fail.push(what + ": the sprayer should list a Wide turn and the K-turn (the K button works on a wide pass too)");
  if (!(await pg.locator("#draw svg").count())) fail.push(what + ": no drawing");
  if (await pg.locator("#draw svg circle[stroke-dasharray]").count()) fail.push(what + ": the drawing should show the implement's ends, not a reach circle");
  await expect(pg, what, "#legend", /^Black line: the centre of the rear axle/);
  await expect(pg, what, ".ver", /^version \d+\.\d+$/);
  if ((await pg.locator("#legend li").count()) < 8) fail.push(what + ": the legend should have one line per colour");
  await shot(pg, "aow-settings-sprayer");
  await pg.click("button:has-text('3 m no-till drill')"); await pg.waitForTimeout(300);
  if ((await pg.inputValue("#hitch")) !== "170") fail.push(what + ": the drill's pivot is the Vehicle's Hitch Length, 170 cm");
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Omega\), skip 1$/);   // the smallest headland; backing it up folds it onto a tyre: no K-turn
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^18\.3 m \(6 tool widths\)$/);
  await expect(pg, what, "#results tbody tr[data-key=tram] td.v", /^no match$/);     // tramlines: 8 ÷ 3.05 is not whole
  if ((await pg.locator("#turns tbody tr").count()) !== 3) fail.push(what + ": expected three turns for the drill (Omega skip 0-1, Wide skip 2)");
  await expect(pg, what, "#turns tbody tr:first-child", /U-turn \(Omega\), skip 1.*8\.8 m.*3\.4 m.*18\.3 m \(6 tool widths\)/);
  await expect(pg, what, "#turnsNote", /^No K-turn: /);
  await expect(pg, what, "#draw svg text:last-child", /^next pass 6\.1 m away: U-turn \(Omega\), radius 4\.3 m, 8\.8 m deep$/);
  await pg.click("#turns tbody tr:has-text('Wide), skip 2')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^21\.35 m \(7 tool widths\)$/);   // the rows follow the pick
  await expect(pg, what, "#draw svg text:last-child", /^next pass 9\.15 m away: U-turn \(Wide\), radius 4\.3 m, 4\.3 m deep$/);   // 3 × 3.05, no float tail
  await pg.click("#turns tbody tr:has-text('Omega), skip 0')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#draw svg text:last-child", /^next pass 3\.05 m away: U-turn \(Omega\), radius 4\.3 m, 10\.6 m deep$/);
  await shot(pg, "aow-settings-drill");
  // Renato's one-axle manure spreader, then two examples with typical measures: a trailed disc harrow, a reversible plough
  await pg.click("button:has-text('10 m manure spreader')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#presetNote", /^Renato's manure spreader: one axle 4\.2 m behind the drawbar pin/);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^5 m$/);     // its drawbar pin inside the rear tyres: they set the radius (the tyre at the drawbar's 50 cm height)
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Wide\), skip 0$/);
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^30 m \(3 tool widths\)$/);
  await expect(pg, what, "#results tbody tr[data-key=fold] td.v", /^touches the tyres at 71°$/);     // its 540/65 R38 rear tyres
  if (!(await pg.locator("#drawbarHeight").isVisible())) fail.push(what + ": a trailed implement needs the drawbar's height");
  if (!(await pg.locator("#hitch").isVisible())) fail.push(what + ": a trailed implement needs the Vehicle's Hitch Length");
  await shot(pg, "aow-settings-spreader");
  // the tractor buttons: the Farmall fills the Vehicle card and moves the spreader to its own drawbar pin, then back to the Maxxum
  await expect(pg, what, "#tractors button.on", /^Case IH Maxxum 135$/);
  await expect(pg, what, "#implements button.on", /^10 m manure spreader/);
  await pg.click("button:has-text('Case IH Farmall 115C')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#tractors button.on", /^Case IH Farmall 115C$/);
  await expect(pg, what, "#tractorNote", /^Renato's Case IH Farmall 115C: 230 cm wheelbase/);
  if ((await pg.inputValue("#wheelbase")) !== "230" || (await pg.inputValue("#hitch")) !== "74") fail.push(what + ": the Farmall button should set its wheelbase and its drawbar pin, in cm");
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^4\.7 m$/);     // its lower 540/65 R34 tyres let the drawbar fold to 76°
  await expect(pg, what, "#results tbody tr[data-key=fold] td.v", /^touches the tyres at 76°$/);
  await shot(pg, "aow-settings-farmall-spreader");
  await pg.click("button:has-text('Case IH Puma 180 CVX')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#tractors button.on", /^Case IH Puma 180 CVX$/);
  if ((await pg.inputValue("#wheelbase")) !== "288" || (await pg.inputValue("#steer")) !== "33" || (await pg.inputValue("#hitch")) !== "90") fail.push(what + ": the Puma button should set its wheelbase, its steering and its drawbar pin");
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^5\.4 m$/);     // 33° from its manual: the tractor sets the radius, the drawbar only folds to 82.5°
  await expect(pg, what, "#results tbody tr[data-key=fold] td.v", /^touches the tyres at 82\.5°$/);
  await pg.click("button:has-text('Case IH Maxxum 135')"); await pg.waitForTimeout(300);
  if ((await pg.inputValue("#hitch")) !== "70") fail.push(what + ": the Maxxum button should put the spreader back on its 70 cm pin");
  if ((await pg.inputValue("#steer")) !== "23") fail.push(what + ": the Maxxum button should set its Max Steer Angle, 23°");
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^7\.7 m$/);     // AutoSteer steers it to 23° at most: the tractor sets the radius
  await pg.fill("#steer", "42"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^5 m$/);     // steered to 42°, the tyres set it again
  // Renato's centre-pivot mower conditioner comes with the Farmall, on its lower links, swung across in the turn, onto the next pass; then back to the Maxxum
  await pg.click("button:has-text('3.2 m centre-pivot mower conditioner')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#implements button.on", /^3\.2 m centre-pivot mower conditioner$/);
  await expect(pg, what, "#tractors button.on", /^Case IH Farmall 115C$/);
  await expect(pg, what, "#presetNote", /^Renato's centre-pivot mower conditioner, used with the Farmall/);
  if ((await pg.inputValue("#wheelbase")) !== "230" || (await pg.inputValue("#hitch")) !== "155" || (await pg.inputValue("#width")) !== "320" || (await pg.inputValue("#turnSwingDeg")) !== "25") fail.push(what + ": the mower button should press the Farmall, put the mower's swivel 155 cm behind its rear axle and swing it 25° in the turn");
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^3\.5 m$/);     // swung across, the tongue clears the tyres at 3.5 m
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Omega\), skip 0$/);     // the preset picks the next pass: the tractor drives on the strip just mown
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^31 m \(10 tool widths\)$/);     // the long mower straight across on the next pass
  await expect(pg, what, "#results tbody tr[data-key=fold] td.v", /^touches the tyres at 120°, swung 25° in the turn$/);
  await shot(pg, "aow-settings-mower");
  await pg.fill("#turnSwingDeg", "0"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Omega\), skip 0$/);     // held straight, still the turn onto the next pass
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^6\.8 m$/);     // held, its 6.5 m tongue ÷ sin 75°
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^27\.9 m \(9 tool widths\)$/);
  await pg.click("button:has-text('Case IH Maxxum 135')"); await pg.waitForTimeout(300);
  if ((await pg.inputValue("#hitch")) !== "155") fail.push(what + ": the mower is on the lower links: another tractor should keep its 155 cm swivel");
  await pg.fill("#steer", "42"); await pg.waitForTimeout(300);     // the implements below on a tractor AutoSteer steers to 42°
  await pg.click("button:has-text('4 m disc harrow')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Wide\), skip 2$/);
  if ((await pg.inputValue("#turnSwingDeg")) !== "0") fail.push(what + ": only the centre-pivot mower is swung in the turn");
  await pg.click("button:has-text('4-furrow reversible plough')"); await pg.waitForTimeout(300);
  if (await pg.locator("#drawbarHeight").isVisible()) fail.push(what + ": the drawbar height is for trailed implements only");
  if (await pg.locator("#hitch").isVisible()) fail.push(what + ": the Vehicle's Hitch Length is for trailed implements only, as in AgOpenGPS");
  if (!(await pg.locator("#trackWidth").isVisible())) fail.push(what + ": the rear track gives the tractor's width for every implement");
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^K-turn, skip 0$/);   // the preset picks the K-turn: a plough skips no rows
  await expect(pg, what, "#results tbody tr[data-key=distance] td.v", /^10\.7 m$/);     // backing up, past the turn line (AgOpenGPS puts only the forward arc on it)
  await expect(pg, what, "#draw svg text:last-child", /^next pass 1\.6 m away: K-turn, radius 3\.6 m, 3\.6 m deep, backing up to 7\.7 m$/);
  if ((await pg.locator("#draw svg polyline[stroke-dasharray='1 4']").count()) !== 1) fail.push(what + ": the plough's rear corner should be drawn dotted");
  await expect(pg, what, "#legend", /Blue dots: the implement's outer rear corner/);
  await expect(pg, what, "#legend", /only the forward arc: the backing up goes past it/);
  if (!(await pg.locator("#length").isVisible())) fail.push(what + ": the plough needs its length");
  await shot(pg, "aow-settings-plough");
  await pg.click("button:has-text('3.2 m roller')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^4\.2 m$/);     // its own 60° stop sets the radius
  await expect(pg, what, "#results tbody tr[data-key=fold] td.v", /^touches the tyres at 116°, at most 60°$/);
  await pg.fill("#foldClearanceDeg", "10"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^4\.6 m$/);     // more room before the stop: a wider turn
  await shot(pg, "aow-settings-roller");
  await pg.click("button:has-text('2.7 m quick disc harrow')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Wide\), skip 2$/);
  if ((await pg.locator("#turns tbody tr").count()) !== 6) fail.push(what + ": expected six turns for the quick harrow: the U-turn and the K-turn, each with skip 0 to 2");
  await pg.fill("#overlap", "300"); await pg.waitForTimeout(300);     // cm, like the 270 cm width
  await expect(pg, what, "#problems", /overlap must be less than the implement width/);
  // the front sprayer on a tractor with 35° on the stop: the next pass too close for a Wide turn, an Omega turn and a K-turn
  await pg.click("button:has-text('8 m sprayer')"); await pg.waitForTimeout(200);
  await pg.selectOption("#mount", "front"); await pg.fill("#steer", "35"); await pg.fill("#overhang", "150"); await pg.fill("#axleToTool", "470"); await pg.waitForTimeout(300);
  if (await pg.locator("#length").isVisible()) fail.push(what + ": the implement length is for rear and trailed implements only");
  await expect(pg, what, "#results tbody tr[data-key=distance] td.v", /^6\.2 m$/);                     // distance from boundary
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^16 m \(2 tool widths\)$/);   // Wide, skip 1; the boom on the next pass 4.7 m back
  await shot(pg, "aow-settings-front-sprayer");
  await pg.click("#turns tbody tr[data-key=kturn0]"); await pg.waitForTimeout(300);
  await expect(pg, what, "#draw svg text:last-child", /^next pass 8 m away: K-turn, radius 4\.7 m, 4\.7 m deep, backing up to 5\.8 m$/);
  if ((await pg.locator("#draw svg path[stroke-dasharray='7 5']").count()) !== 1) fail.push(what + ": the K-turn's backing up should be drawn dashed");
  await shot(pg, "aow-settings-front-kturn");
  await pg.fill("#axleToTool", "200"); await pg.waitForTimeout(300);     // measured from the front axle: AgOpenGPS wants it from the rear axle
  await expect(pg, what, "#problems", /behind the nose .* the wheelbase \+ the front axle to the boom/);
  if (await pg.locator("#results tbody tr[data-key]").count()) fail.push(what + ": a boom behind the nose should give no suggestions");
  await pg.click("button:has-text('Case IH Puma 180 CVX')"); await pg.waitForTimeout(300);
  if ((await pg.inputValue("#axleToTool")) !== "200") fail.push(what + ": a Hitch Length typed by hand should stay when a tractor button is pressed");
  await pg.click("button:has-text('8 m sprayer')"); await pg.waitForTimeout(300);     // the implement's button fills it again
  if ((await pg.inputValue("#axleToTool")) !== "498") fail.push(what + ": on the Puma the sprayer's Hitch Length should be its 288 cm wheelbase + 210 cm");
  // the filled-in Hitch Length follows the pivot: a harvester's is its front axle; the wheelbase; the Tool Type back to Front fixed
  await pg.selectOption("#machine", "harvester"); await pg.waitForTimeout(200);
  if ((await pg.inputValue("#axleToTool")) !== "210") fail.push(what + ": on a harvester the front sprayer's Hitch Length should be 210 cm, from its front axle");
  await pg.selectOption("#machine", "tractor"); await pg.waitForTimeout(200);
  if ((await pg.inputValue("#axleToTool")) !== "498") fail.push(what + ": back on the Puma tractor the sprayer's Hitch Length should follow, 288 + 210 cm (" + await pg.inputValue("#axleToTool") + ")");
  await pg.fill("#wheelbase", "290"); await pg.waitForTimeout(200);
  if ((await pg.inputValue("#axleToTool")) !== "500") fail.push(what + ": the sprayer's filled-in Hitch Length should follow the wheelbase, 290 + 210 cm");
  await pg.selectOption("#mount", "rear"); await pg.fill("#wheelbase", "288"); await pg.selectOption("#mount", "front"); await pg.waitForTimeout(200);
  if ((await pg.inputValue("#axleToTool")) !== "498") fail.push(what + ": back to Front fixed the sprayer's Hitch Length should follow the wheelbase changed meanwhile");
  await pg.fill("#axleToTool", "498"); await pg.fill("#wheelbase", "290"); await pg.waitForTimeout(200);     // typed, even the same number
  if ((await pg.inputValue("#axleToTool")) !== "498") fail.push(what + ": a Hitch Length typed by hand, even the filled-in number, should stay when the wheelbase changes");
  await pg.fill("#axleToTool", "450"); await pg.fill("#wheelbase", "288"); await pg.waitForTimeout(200);
  if ((await pg.inputValue("#axleToTool")) !== "450") fail.push(what + ": a typed Hitch Length should stay when the wheelbase changes");
  await pg.fill("#overhang", ""); await pg.waitForTimeout(200);
  await expect(pg, what, "#problems", /^Fill in Front overhang: empty or not a number\.$/);
  if (await pg.locator("#results tbody tr[data-key]").count()) fail.push(what + ": an empty box should give no suggestions");
  await pg.click("button:has-text('Case IH Puma 180 CVX')"); await pg.selectOption("#mount", "rear"); await pg.fill("#axleToTool", "180"); await pg.waitForTimeout(200);
  await pg.click("button:has-text('Case IH Maxxum 135')"); await pg.waitForTimeout(300);
  if ((await pg.inputValue("#axleToTool")) !== "180") fail.push(what + ": a tractor button should not overwrite a Rear fixed tool's Hitch Length with the front sprayer's");
  // Renato's Maxxum and seed drill as he sows (5 Dec 2026): AutoSteer steers no further than 23°, so the turn can be no
  // tighter than 6.4 m; the 4.3 m the page gave with 42° ran the tractor 2.8 m wide of the turn, towards the fence
  await pg.click("button:has-text('Case IH Maxxum 135')"); await pg.click("button:has-text('3 m no-till drill')"); await pg.waitForTimeout(300);
  await expect(pg, what, "#results tbody tr[data-key=radius] td.v", /^7\.7 m$/);
  await pg.click("#results tbody tr[data-key=radius] button.why"); await pg.waitForTimeout(200);
  await expect(pg, what, "#results tbody tr[data-key=radius] + tr.why td", /tightest radius 6\.4 m \(2\.7 ÷ tan 23°\)/);
  await expect(pg, what, "#results tbody tr[data-key=style] td.v", /^U-turn \(Wide\), skip 5$/);     // 5 rows skipped: a Wide turn at 7.7 m
  await expect(pg, what, "#results tbody tr[data-key=headland] td.v", /^21\.35 m \(7 tool widths\)$/);
  await expect(pg, what, "#results tbody tr[data-key=extension] td.v", /^16 m$/);
  await shot(pg, "aow-settings-maxxum-drill");
  await pg.fill("#drawbarWidth", ""); await pg.waitForTimeout(200);     // an empty box is not taken as 0
  await expect(pg, what, "#problems", /^Fill in Drawbar width: empty or not a number\.$/);
  await pg.close();
 }
 for (const [q, name] of [["", "um982"], ["?gps=x20p&xiao=0&mach=0", "x20p"], ["?gps=f9p&imu=bno&motor=keya&prog=aog&mach=aog&wimu=1", "f9p"],
  ["?gps=dualf9p&imu=rvc&motor=ibt2&prog=aog&mach=v26", "dualf9p"], ["?imu=none&motor=danfoss&impl=sprayer&mach=two", "noimu"], ["?mach=two", "two"], ["?wimu=port", "port3"]]) {
  const pg = await teensy(browser, port, q, name);
  // tabs and cards show only with something on them: the CAN tab with a frame heard, the IMU tab with a TM171, the XIAO card with
  // a XIAO, the dual heading's settings with two antennas, the Keya's angle row and its soft step with a Keya; the radio's rows never here
  const on = await pg.evaluate(() => Object.fromEntries(["navCan", "navImu", "xiaoCard", "dualSet", "gpsWas", "ksRow", "radioKB", "radio"].map(i => [i, !document.getElementById(i).classList.contains("hidden")])));
  const want = {navCan: name === "f9p", navImu: !["f9p", "dualf9p", "noimu"].includes(name), xiaoCard: !["x20p", "dualf9p"].includes(name),
   dualSet: !["x20p", "f9p"].includes(name), gpsWas: name === "f9p", ksRow: name === "f9p", radioKB: false, radio: true};
  for (const i in want) if (on[i] !== want[i]) fail.push("Teensy page " + (q || "(default)") + ": #" + i + (want[i] ? " does not show" : " shows with nothing on it"));
  // a wheel IMU node on the CAN bus beside the Keya (zWheelImu.ino): its card on Status, waiting for the tractor IMU's direction
  if (/wimu=1/.test(q)) { await pg.click('nav button[data-t="status"]'); await expect(pg, "Teensy page " + q, "#wimuState", /^wheel IMU: drive a turn of 90 deg or more$/);
   await expect(pg, "Teensy page " + q, "#wimuSteps", /^✓ node on the CAN bus\s+✓ tractor's own IMU\s+▸ drive a turn\s+○ drive straight 5 m$/); }
  // the wheel's TM171 straight on the radio port (port3): its first step names the port, and the Settings tab has the choice
  if (name === "port3") { await pg.click('nav button[data-t="status"]');
   await expect(pg, "Teensy page " + q, "#wimuSteps", /^✓ TM171 on the radio port\s+✓ tractor's own IMU\s/);
   await inCards(pg, "Teensy page " + q + ", Status", {});
   await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(200);
   if (await pg.evaluate(() => document.querySelector('[name="port3"]').value) !== "1") fail.push("Teensy page " + q + ": Settings does not show the wheel's TM171 on the radio port"); }
  // the Keya set soft near the set point: saved, its Messages say it, and the choice is there when the tab opens again
  if (name === "f9p") { await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(300);
   await pg.selectOption('[name="keyaSoft"]', "4"); await pg.click('#fs button[type="submit"]');
   await expectSoon(pg, "Teensy page " + q, "#setMsg", /^Saved/);
   await pg.click('nav button[data-t="log"]');
   await expectSoon(pg, "Teensy page " + q, "#log", /Keya soft near the set point: its Min To Move comes in over 3\.0 deg/);
   await pg.reload(); await pg.waitForTimeout(2500); await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(300);
   if (await pg.evaluate(() => document.querySelector('[name="keyaSoft"]').value) !== "4") fail.push("Teensy page " + q + ": the Keya's soft step was not kept"); }
  // the longest values: everything through the XIAO's WiFi, a radio and NTRIP at once, then a sprayer silent for 12 minutes
  if (name === "noimu") {
   const radio = {radio: true, radioKB: 12520, radioBps: 1318, radioOk: 123600, radioBad: 12410, radioTypes: "1006 1008 1033 1075 1085 1095 1125 1230"};
   await pg.click('nav button[data-t="status"]');
   await inCards(pg, "Teensy page " + q + ", Status", {net: Object.assign({aogWifi: true, rtcmViaXiao: true, rtcmKB: 12520, share: "held", shareOk: 4000, shareFailed: 12}, radio)});
   await pg.click('nav button[data-t="machine"]');
   await inCards(pg, "Teensy page " + q + ", Machine", {mach: {here: false, wifi: true, ago: 754, helloAgo: 754, secAgo: 754, sprayAgo: 754, pdAgo: 754, sprayN: 12345}});
   if (!(await pg.isVisible("#mSprayCard"))) fail.push("Teensy page " + q + ": no Sprayer card once the module is silent");
  }
  await pg.close();
 }
 // the CAN tab with steer-ready tractors of the "CAN bus" choice: it names the steering controller, and each identifier the
 // pretend tractor sends has a name in the page's list (the AgOpenGPS CANBUS firmware's identifiers)
 for (const [can, re, tip] of [["claas", /^Heard: Claas steering controller \(0x0CAC1E13, 50 Hz\)$/, /^A Keya|^To steer it: Tractor's own steering, Claas, in Settings$/],
  ["xerion", /^Heard: Claas Xerion steering controller \(0x0CAC1CD2, 1 Hz\)$/, /^This firmware does not steer it: .* Another guidance system talks to it \(0x0CADD21C\)\.$/],
  ["mccormick", /^Heard: Valtra \/ Massey Ferguson \/ McCormick steering controller/], ["fendt", /^Heard: Fendt steering controller/],
  ["jcb", /^Heard: JCB steering controller/], ["catearly", /^Heard: Cat MT \(early\) steering controller/]]) {
  const q = "?motor=keya&can=" + can, what = "Teensy page " + q;
  const pg = await teensy(browser, port, q, "can-" + can);
  await pg.click('nav button[data-t="can"]');
  await expectSoon(pg, what, "#canFind", re);
  if (tip) await expect(pg, what, "#trTip", tip);
  const unnamed = await pg.$$eval("#canTbl tbody tr", rs => rs.map(r => [r.cells[0].textContent, r.cells[1].textContent])
   .filter(c => !c[1] || /^PGN /.test(c[1])).map(c => c[0]));
  if (unnamed.length) fail.push(what + ": the CAN tab does not name " + unnamed.join(", "));
  if (can === "xerion") {
   // every button of the tabs has one of the page's looks: one without a class is the browser's own small grey button
   const bare = await pg.$$eval("button:not([class]):not(nav button):not(#ask button)", bs => bs.map(x => x.id || x.textContent));
   if (bare.length) fail.push(what + ": buttons without the page's look: " + bare.join(", "));
   await canRecording(pg, what);
  }
  await pg.close();
 }
 // nothing at all on the CAN bus, as with CAN H and CAN L swapped: the tab, opened from Settings, says what to try
 {
  const what = "Teensy page (nothing on the CAN bus)", pg = await teensy(browser, port, "?park=1", "can-nothing");
  await answerAsk(pg);
  await pg.click('nav button[data-t="settings"]');
  await pg.click('#fs a[data-go="can"]');
  await expectSoon(pg, what, "#canFind", /^Nothing heard on the CAN bus$/);
  await expect(pg, what, "#trTip", /^Not one frame since start-up\. .* swap CAN H and CAN L/);
  await pg.close();
 }
 // a tractor steered through its own CAN bus (zTractorCan.ino): its brand chosen on the Settings tab, after the page's own question
 // (what the bus says, what then happens), its card on the CAN tab, and another brand than the one heard
 {
  const q = "?can=claas&park=1", what = "Teensy page " + q;
  const pg = await teensy(browser, port, q, "tractor-can"), nav = t => pg.click('nav button[data-t="' + t + '"]');
  await answerAsk(pg);
  await nav("can");
  await expectSoon(pg, what, "#trTip", /^To steer it: Tractor's own steering, Claas, in Settings$/);
  await pg.click("#trTip a");
  for (const [brand, ask, big, tip] of [["1", /^Steer a Claas through its own CAN bus\?\s+Its steering controller is heard/, /^Claas: ready$/, /^The module steers it through this bus\.$/],
   ["3", /^Steer a Case IH \/ New Holland .*\s+Careful: the CAN bus has a Claas steering controller, not this one/, /^Case IH \/ New Holland: autosteer blocked$/, /^Another brand's steering is on the CAN bus\. Heard: Claas\. Choose the tractor's brand in Settings$/]]) {
   await pg.waitForTimeout(500);   // (the tab reads the settings again as it opens)
   await pg.selectOption('#fs select[name="tractorBrand"]', brand);
   await pg.click('#fs button[type="submit"]');
   await expectSoon(pg, what, "#setMsg", /^Saved\.$/);
   const said = (await asked(pg)).join(" | ");
   if (!ask.test(said)) fail.push(what + ": brand " + brand + ": the question says «" + said + "»");
   await nav("can");
   await expectSoon(pg, what, "#canFind", big); await expect(pg, what, "#trTip", tip);
   await nav("settings");
  }
  await nav("status");
  await expectSoon(pg, what, "#alert", /Autosteer blocked: another brand's steering is on the CAN bus \(Case IH \/ New Holland\)/);
  await pg.close();
 }
 {
  const q = "?motor=can", what = "Teensy page " + q, pg = await teensy(browser, port, q, "tractor-can-steers");
  await pg.click('nav button[data-t="can"]');
  await expectSoon(pg, what, "#canFind", /^Case IH \/ New Holland: steering$/);
  await expect(pg, what, "#trDeg", /^measured -?[\d.]+° · commanded -?[\d.]+°$/);
  await expect(pg, what, "#trBtn", /^heard · pressed 1×$/);
  // blocked: what the card says (its status changed by hand here). The unlock only with the chosen brand's controller, or none, heard
  const notReady = {why: "tractor's steering not ready: switched on?", heard: true}, unlock = " Switched on and wired, and still so? Some newer tractors need their maker's unlock before another make's guidance can steer them.",
   brand = " Heard: Claas. Choose the tractor's brand in Settings", first = "Tractor's steering not ready: switched on?.";
  for (const [t, says] of [[notReady, first + unlock], [Object.assign({other: "Claas"}, notReady), first + unlock + brand],
   [{why: "another brand's steering is on the CAN bus", heard: false, other: "Claas"}, "Another brand's steering is on the CAN bus." + brand]]) {
   const said = await pg.evaluate(t => { Object.assign(lastS.steer.tractor, {on: false, ready: false, block: true, other: undefined}, t); renderTr(); return document.getElementById("trTip").textContent; }, t);
   if (said !== says) fail.push(what + ": #trTip says «" + said + "», not «" + says + "»");
  }
  await pg.close();
 }
 // a restart with an X20P (Renato, 8 Dec 2026): until the receiver is identified again (its UBX-MON-VER answer), the GPS tab
 // showed the UM982 command card and Status the dual-antenna heading card. Unknown receiver: neither shows; a UM982: both, once known
 for (const [q, um] of [["?gps=x20p", false], ["?gps=um982", true]]) {
  const what = "Teensy page " + q + ", restarted";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/" + q, what);
  await answerAsk(pg);
  await pg.waitForTimeout(1500);
  await pg.click('nav button[data-t="firmware"]'); await pg.click("#reboot");
  let unknown = false, seen = [];
  for (const t0 = Date.now(); Date.now() - t0 < 14000;) {
   for (const [t, id, model, none] of [["gps", "gUm", "gModel", /^(not identified|asking…)$/], ["status", "dualCard", "rxModel", /^–$/]]) {
    await pg.click('nav button[data-t="' + t + '"]'); await pg.waitForTimeout(120);
    const st = await pg.evaluate(([c, m]) => { const e = document.getElementById(c), r = document.getElementById(m);   // none while the page reloads
     return e && r ? {card: !e.closest(".hidden"), model: r.textContent.trim()} : null; }, [id, model]).catch(() => null);
    if (!st) continue;
    const no = none.test(st.model); unknown = unknown || no;     // the card and the model's row come from the same answer of the module
    if (st.card) seen.push(id + (no ? " (not identified)" : ""));
   }
  }
  if (!unknown) fail.push(what + ": the receiver was never seen not identified after the restart");
  if (!um && seen.length) fail.push(what + ": a UM982 card showed with an X20P: " + [...new Set(seen)].join(", "));
  if (um && seen.includes("gUm (not identified)")) fail.push(what + ": the UM982 command card showed before the receiver was identified");   // the dual card may: an HPR says two antennas
  if (um && !(await pg.locator("#dualCard").isVisible())) fail.push(what + ": the dual-antenna heading card is missing with the UM982 identified");
  await pg.click('nav button[data-t="gps"]'); await pg.waitForTimeout(300);
  if (um && !(await pg.locator("#gUm").isVisible())) fail.push(what + ": the UM982 command card is missing with the UM982 identified");
  await pg.close();
 }
 // a parked tractor: the settings saved, a gyro calibration, the firmware's own .hex installed, the previous one put back
 {
  const what = "Teensy page, parked";
  const pg = await teensy(browser, port, "?park=1", "parked");
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(500);
  await pg.click("#fs button[type=submit]");
  await expectSoon(pg, what, "#setMsg", /^Nothing was changed on this page/);
  await pg.click('nav button[data-t="status"]'); await goesPale(pg, what, "#t-status", 8000); await pg.click('nav button[data-t="settings"]');
  await pg.waitForTimeout(1000);                       // (the tab reads the settings as it opens)
  await pg.selectOption('#fs select[name="steerMaxKmh"]', {index: 1});
  await saveSends(pg, what, "/api/settings", 'document.getElementById("fs").requestSubmit()', "steerMaxKmh=" + await pg.inputValue('#fs select[name="steerMaxKmh"]'));
  await expectSoon(pg, what, "#setMsg", /^Saved/);
  await savedTwice(pg, what, '#fs select[name="steerMaxKmh"]', 'document.getElementById("fs").requestSubmit()', "/api/settings", "/api/settings", "steerMaxKmh");
  await pg.evaluate(() => { window.__f = window.fetch; window.fetch = async () => { throw new Error("gone"); }; document.getElementById("fs").requestSubmit(); });
  await expectSoon(pg, what, "#setMsg", /^No connection to the module/); await pg.evaluate(() => { window.fetch = window.__f; });
  await answerAsk(pg);
  await pg.click('nav button[data-t="imu"]'); await pg.waitForTimeout(300);
  await pg.click("#tmCalBtn"); await pg.waitForTimeout(2500);
  await expect(pg, what, "#tmCal2", /in progress|starting/);
  if (hex) {
   await pg.click('nav button[data-t="firmware"]'); await pg.waitForTimeout(300);
   await expect(pg, what, "#prevFw", /^none kept yet/);
   await expect(pg, what, "#fwSize", /^\d+ kB \(max\. 2048 kB\)$/);
   if (!(await pg.locator("#revert").isDisabled())) fail.push(what + ": Go back is offered with no previous firmware kept");
   await asked(pg);
   await pg.setInputFiles("#hexFile", hex);   // Install from a file…: the box says what is inside, OK installs it
   await pg.waitForTimeout(1500);
   await askedSays(pg, what + " (Install from a file…)", /^Install this file\?\n[\s\S]*Inside\s+v[\d.]+_AiO_WEB, built [\s\S]*Runs now\s+v[\d.]+_AiO_WEB, built [\s\S]*Autosteer must be off and the tractor stopped/);
   await pg.waitForFunction(() => /Updated\. Running/.test(document.getElementById("fwMsg").textContent), null, {timeout: 60000}).catch(() => {});
   await expect(pg, what, "#fwMsg", /Updated\. Running/);
   await pg.waitForFunction(() => /_AiO_WEB, built/.test(document.getElementById("prevFw").textContent), null, {timeout: 10000}).catch(() => {});   // the next status poll fills it
   await expect(pg, what, "#prevFw", /_AiO_WEB, built/);   // the firmware that ran before is kept
   await shot(pg, "parked-updated");
   await pg.click("#revert");
   await pg.waitForFunction(() => /Going back/.test(document.getElementById("fwMsg").textContent), null, {timeout: 5000}).catch(() => {});
   await askedSays(pg, what + " (Go back)", /^Go back to the previous firmware\?\nPrevious\s+v[\d.]+_AiO_WEB, built /);
   await pg.waitForFunction(() => /Updated\. Running/.test(document.getElementById("fwMsg").textContent), null, {timeout: 60000}).catch(() => {});
   await expect(pg, what, "#fwMsg", /Updated\. Running/);
   await expect(pg, what, "#prevFw", /^none kept yet/);    // used up by going back
  }
  await pg.close();
 }
 // the installation notes: the box and its button stay off until the module's note has been read (left blank by a read that
 // failed, with Save on, a save put an empty note over the one kept), and come on when the tab opened again reads it
 {
  const what = "Teensy page, the notes not read";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?park=1", what);   // a page whose Settings tab was never opened
  await pg.waitForTimeout(2500);
  await pg.evaluate(() => { const f = window.fetch;
   window.fetch = (u, o) => String(u).indexOf("/api/note") >= 0 && !window.noteAnswers ? Promise.reject(new Error("no answer")) : f(u, o); });
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(600);
  if (!(await pg.locator("#noteTxt").isDisabled()) || !(await pg.locator("#noteSave").isDisabled()))
   fail.push(what + ": the notes can be typed or saved though the module's note was not read");
  await expect(pg, what, "#noteMsg", /could not be read/);
  await pg.evaluate(() => { window.noteAnswers = true; });
  await pg.click('nav button[data-t="status"]'); await pg.waitForTimeout(200);
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(600);
  if ((await pg.locator("#noteTxt").isDisabled()) || (await pg.locator("#noteSave").isDisabled()))
   fail.push(what + ": the notes stay off after the module's note was read");
  await pg.close();
 }
 // the receiver bridge on (GPS tab): the module then refuses installs, so the Firmware tab's install buttons are greyed out and
 // its note says why (Renato 13 Dec: the button to install should not be active then)
 {
  const what = "Teensy page, receiver bridge on";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?park=1", what);
  await answerAsk(pg);
  await pg.waitForTimeout(2500);
  await pg.click('nav button[data-t="firmware"]'); await pg.waitForTimeout(300);
  for (const id of ["ghInstall", "fileBtn", "revert"])
   if (await pg.locator("#" + id).evaluate(e => e.classList.contains("locked"))) fail.push(what + ": #" + id + " is greyed out before the bridge is on");
  await pg.click('nav button[data-t="gps"]'); await pg.waitForTimeout(300);
  if (!(await pg.evaluate(() => document.getElementById("rpDet").open))) await pg.click("#rpSum");   // closed on the right firmware: opened by a tap
  await pg.click("#rpStart");
  await expectSoon(pg, what, "#rpState", /^ON, GPS port/);
  // Stop while a program on the PC is connected (an update running): it says what it cuts and waits for a tick
  await pg.evaluate(() => { window.__askHold = 1; const f = window.fetch; window.__fetch0 = f;
   window.fetch = async (u, o) => { const r = await f(u, o); if (String(u).indexOf("/api/rxpass") < 0 || (o && o.method === "POST")) return r;
    const j = await r.clone().json(); if (j.on) Object.assign(j, {conn: true, peer: "192.168.5.20"}); return new Response(JSON.stringify(j), {headers: {"Content-Type": "application/json"}}); }; });
  await pg.click("#rpStop");
  await pg.waitForFunction(() => !document.getElementById("ask").hidden, null, {timeout: 3000}).catch(() => {});
  if (!/^A program on the PC is connected to the bridge \(192\.168\.5\.20\): if it is updating the receiver, Stop cuts the update/.test(await pg.locator("#askText").innerText())) fail.push(what + ": Stop with a PC connected does not say it cuts the update");
  if (await pg.locator("#askForce").isHidden() || !(await pg.locator("#askYes").isDisabled())) fail.push(what + ": Stop with a PC connected does not wait for «Stop it anyway»");
  await pg.click("#askNo");
  await pg.evaluate(() => { window.fetch = window.__fetch0; window.__askHold = 0; });
  await expect(pg, what, "#rpState", /^ON, GPS port/);
  await pg.click('nav button[data-t="firmware"]');
  await pg.waitForFunction(() => document.getElementById("ghInstall").classList.contains("locked"), null, {timeout: 5000}).catch(() => {});
  for (const id of ["ghInstall", "fileBtn", "revert"])
   if (!(await pg.locator("#" + id).evaluate(e => e.classList.contains("locked")))) fail.push(what + ": #" + id + " is not greyed out");
  await expect(pg, what, "#t-firmware [data-locknote]", /^Some buttons are greyed out while the receiver bridge is on \(GPS tab\): stop it there first\.$/);
  const chooser = pg.waitForEvent("filechooser", {timeout: 1000}).then(() => true, () => false);
  await pg.click("#fileBtn", {force: true});   // a click on a greyed button does nothing: no file chooser
  if (await chooser) fail.push(what + ": a click on the greyed Install from a file… opened the file chooser");
  await shot(pg, "bridge-on-firmware");
  await pg.close();
 }
 // the update command on the bridge card (GPS tab, Renato 13 Dec): the one that updated his X20P, with the module's address,
 // the receiver's speed and the file for the receiver on the chosen port; none for the UM982
 {
  const what = "Teensy page, update command";
  const cmd = async pg => (await pg.locator("#rpCmd").inputValue());
  const has = async (pg, where, want) => { const c = await cmd(pg); for (const w of want) if (c.indexOf(w) < 0) fail.push(what + " (" + where + "): the command lacks " + w + ": " + c); };
  // the .bat the card saves: its name and text (cmd wants ASCII and CRLF)
  const bat = async (pg, where, name, want, not = []) => {
   try {
    const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 5000}), pg.click("#rpBat")]);
    if (dl.suggestedFilename() !== name) fail.push(what + " (" + where + "): the .bat is named " + dl.suggestedFilename());
    const t = fs.readFileSync(await dl.path(), "latin1");
    if (/[^\x20-\x7e\r\n]/.test(t) || /[^\r]\n/.test(t) || !t.endsWith("\r\n")) fail.push(what + " (" + where + "): the .bat is not ASCII with CRLF");
    for (const w of want) if (t.indexOf(w) < 0) fail.push(what + " (" + where + "): the .bat lacks " + w);
    for (const w of not) if (t.indexOf(w) >= 0) fail.push(what + " (" + where + "): the .bat has " + w);
   } catch (e) { fail.push(what + " (" + where + "): «Download the update file (.bat)» saves nothing: " + e.message); }
  };
  let pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?gps=x20p", what);
  await pg.waitForTimeout(6000);
  await pg.click('nav button[data-t="gps"]'); await pg.waitForTimeout(600);
  const x20Cmd = '"%USERPROFILE%\\Downloads\\ubxfwupdate.exe" -p 192.168.5.126:2218 -b 460800:9600:460800 --no-fis 1 -s 1 -t 1 -C 1 -R 1 -v 2 ' +
   '"%USERPROFILE%\\Downloads\\UBX_20_HPG212.5c1b96e8ee887898483da8b094ad196c.bin"';
  if ((await cmd(pg)) !== x20Cmd) fail.push(what + " (X20P): the command is not exactly " + x20Cmd + ": " + (await cmd(pg)));
  if (!/^ZED-X20P: /.test(await pg.locator(".rpFor:not(.hidden)").innerText())) fail.push(what + ": the note is not the X20P's");
  // an X20P on HPG 2.11 (the simulator's): the card open, its line says why; the program and the file on their own lines
  if (!(await pg.evaluate(() => document.getElementById("rpDet").open))) fail.push(what + ": the card is closed with an X20P on HPG 2.11");
  await expect(pg, what, "#rpSum", /^HPG 2\.11 on the ZED-X20P: HPG 2\.12 is out\. The update command is below\.$/);
  await expect(pg, what, "#rpExeName", /^ubxfwupdate\.exe$/);
  await expect(pg, what, "#rpExeWhere", /^in Downloads: «Download ubxfwupdate\.exe»$/);
  await expect(pg, what, "#rpFileName", /^UBX_20_HPG212\.5c1b96e8ee887898483da8b094ad196c\.bin$/);
  await expect(pg, what, "#rpFileWhere", /^in Downloads, from u-blox's ZED-X20P page$/);
  if (await pg.locator("#rpCmd").isVisible()) fail.push(what + ": the long command is shown before it is asked for");
  if (!(await pg.locator("#rpGet").isHidden())) fail.push(what + ": «Download UBX113.bin» offered for an X20P");
  if (await pg.locator("#rpGetExe").isHidden()) fail.push(what + ": no «Download ubxfwupdate.exe»");
  await bat(pg, "X20P", "aio-update-x20p-gps.bat", ['@echo off\r\n', 'set "EXE=%~dp0ubxfwupdate.exe"', 'set "BIN=%~dp0UBX_20_HPG212.5c1b96e8ee887898483da8b094ad196c.bin"',
   'set "SYS=%SystemRoot%\\System32"', '"%SYS%\\curl.exe" -fL --connect-timeout 20 -m 600 -o "%EXE%" "https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/ubxfwupdate.exe"',
   '"%EXE%" -p 192.168.5.126:2218 -b 460800:9600:460800 --no-fis 1 -s 1 -t 1 -C 1 -R 1 -v 2 "%BIN%"\r\nif errorlevel 1 goto failed\r\n', "save it from u-blox's ZED-X20P page",
   "\r\necho No receiver data on the GPS tab a minute after Stop: cut the board's power for 10 s.\r\ngoto end\r\n",
   '\r\n:ask\r\npause\r\n"%PS%" -NoProfile -Command "try{$j=(Invoke-WebRequest -UseBasicParsing -TimeoutSec 5 \'http://192.168.5.126/api/rxpass\').Content|ConvertFrom-Json}catch{exit 2};if($j.on -and $j.port -eq 0 -and $j.rawBaud -eq 460800){exit 0};exit 1"\r\nif errorlevel 2 goto nomodule\r\nif errorlevel 1 goto nobridge\r\n',
   '"%PS%" -NoProfile -Command "if((Get-FileHash -Algorithm SHA256 -LiteralPath $env:EXE).Hash -ne \'cd9dc0b3584eb3341d1731e05f9dc15a4816193a150d11266059fafff3466f93\'){exit 1}" || goto badexe',
   '"%PS%" -NoProfile -Command "if((Get-FileHash -Algorithm MD5 -LiteralPath $env:BIN).Hash -ne \'5c1b96e8ee887898483da8b094ad196c\'){exit 1}" || goto badbin'], ["UBX113.bin", "certutil", "find.exe", "\r\ncurl", "Not checked"]);
  await expectSoon(pg, what, "#rpMsg", /^aio-update-x20p-gps\.bat saved in Downloads/);
  // a file named UBX113.bin for an X20P: never the F9P's hash
  await pg.click("#rpWhereDet summary"); await pg.fill("#rpFile", "UBX113.bin");
  await bat(pg, "X20P, UBX113.bin", "aio-update-x20p-gps.bat", ["echo Not checked: the firmware file is one of your own"], ["6a4ba458"]);
  await pg.fill("#rpFile", ""); await pg.click("#rpWhereDet summary");
  await pg.selectOption("#rpSpeed", "38400");
  await has(pg, "38400", ["-b 38400:9600:460800 "]);
  await pg.click("#rpWhereDet summary");
  await pg.fill("#rpFile", '"C:\\fw\\new.bin"');
  await has(pg, "a whole path", ['-v 2 "C:\\fw\\new.bin"']);
  await expect(pg, what, "#rpFileName", /^new\.bin$/);
  await expect(pg, what, "#rpFileWhere", /^in C:\\fw$/);
  // u-center 2 somewhere else: its folder (or the whole path to the program); empty again: u-center 2's own folder
  await pg.fill("#rpExe", "D:\\tools\\u-center2\\utilities\\");
  await has(pg, "another program folder", ['"D:\\tools\\u-center2\\utilities\\ubxfwupdate.exe" -p 192.168.5.126:2218 ']);
  await expect(pg, what, "#rpExeWhere", /^in D:\\tools\\u-center2\\utilities$/);
  await pg.fill("#rpExe", "");
  await has(pg, "an empty program box", ['"%USERPROFILE%\\Downloads\\ubxfwupdate.exe" -p ']);
  // copied: through the clipboard where the page may use it (127.0.0.1), and the old way on the module's plain http
  await pg.context().grantPermissions(["clipboard-read", "clipboard-write"], {origin: "http://127.0.0.1:" + port});
  await pg.click("#rpCopy");
  await expectSoon(pg, what, "#rpMsg", /^Command copied/);
  if ((await pg.evaluate(() => navigator.clipboard.readText())) !== (await cmd(pg))) fail.push(what + ": the clipboard does not hold the command");
  await shot(pg, "update-command");
  await pg.evaluate(() => { Object.defineProperty(navigator, "clipboard", {value: undefined}); document.getElementById("rpCmdDet").open = false;
   document.execCommand = c => { const t = document.activeElement; window.copied = c === "copy" && t ? t.value.slice(t.selectionStart, t.selectionEnd) : null; return true; }; });
  await pg.click("#rpCopy");
  if ((await pg.evaluate(() => window.copied)) !== (await cmd(pg))) fail.push(what + ": without the clipboard API the whole command is not what is copied");
  if (!(await pg.locator("#rpCmd").isVisible())) fail.push(what + ": the old way of copying leaves the command folded away");
  // the file name typed stays when the receiver is drawn again; before the module's address is known there is nothing to copy
  await pg.fill("#rpFile", "mine.bin");
  await pg.selectOption("#rpPort", "1"); await pg.selectOption("#rpPort", "0");
  await has(pg, "a name typed in", ['\\Downloads\\mine.bin"']);
  // the module silent for a moment: the last command stays on the card (as the other cards keep their last state), Copy waits
  const silent = await pg.evaluate(() => { online = false; renderRpCmd(); return [document.getElementById("rpCmd").value, document.getElementById("rpCopy").disabled]; });
  if (silent[0].indexOf("-p 192.168.5.126:2218 ") < 0 || !silent[1]) fail.push(what + ": while the module does not answer the last command should stay, with Copy greyed: " + silent);
  // an empty file box: the receiver's own file (and its name as the box's hint)
  await pg.evaluate(() => { online = true; });
  await pg.fill("#rpFile", "");
  await has(pg, "an empty file box", ['\\Downloads\\UBX_20_HPG212.5c1b96e8ee887898483da8b094ad196c.bin"']);
  const early = await pg.evaluate(() => { lastS = null; renderRpCmd(); return [document.getElementById("rpCmd").value, document.getElementById("rpCopy").disabled]; });
  if (early[0] !== "" || !early[1]) fail.push(what + ": a command to copy before the module's address is known");
  // the X20P on HPG 2.12: the card closes by itself; opened by hand it stays open; the bridge on opens it
  const fold = await pg.evaluate(() => { const d = document.getElementById("rpDet"), r = [];
   gpsJ = Object.assign({}, gpsJ, {fw: "HPG 2.12"}); renderRpCmd(); r.push(d.open, document.getElementById("rpSum").textContent);
   d.open = true; renderRpCmd(); r.push(d.open);
   d.open = false; rpJ = Object.assign({}, rpJ || {}, {on: true, rawBaud: 460800}); renderRpCmd(); r.push(d.open); return r; });
  if (fold[0] || fold[1] !== "HPG 2.12 on the ZED-X20P: the right firmware, nothing to update." || !fold[2] || !fold[3])
   fail.push(what + ": closed on the right firmware, open by hand, open with the bridge on: " + JSON.stringify(fold));
  const fold2 = await pg.evaluate(() => { const d = document.getElementById("rpDet"), r = []; rpJ = Object.assign({}, rpJ, {on: false});
   gpsJ = Object.assign({}, gpsJ, {fw: "HPG 2.10"}); renderRpCmd(); r.push(d.open); d.open = false;
   gpsJ = Object.assign({}, gpsJ, {fw: "HPG 2.11"}); renderRpCmd(); r.push(d.open); d.open = false;
   gpsJ = Object.assign({}, gpsJ, {fw: "EXT CORE 1.00"}); renderRpCmd(); r.push(d.open, document.getElementById("rpSum").textContent); return r; });
  if (!fold2[0] || !fold2[1] || !fold2[2] || !/^Receiver or firmware not identified/.test(fold2[3]))
   fail.push(what + ": a wrong firmware, then another wrong one, then an unreadable one should each open the card: " + JSON.stringify(fold2));
  await pg.close();
  pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?gps=dualf9p", what);
  await pg.waitForTimeout(6000);
  await pg.click('nav button[data-t="gps"]'); await pg.waitForTimeout(600);
  // both F9P on HPG 1.13: nothing to update, the card closed with its one line
  await expect(pg, what, "#rpSum", /^HPG 1\.13 on the ZED-F9P \(GPS port\), HPG 1\.13 on the ZED-F9P \(GPS2 port\): the right firmware, nothing to update\.$/);
  if (await pg.evaluate(() => document.getElementById("rpDet").open)) fail.push(what + ": the card is open with two F9P on HPG 1.13");
  await shot(pg, "update-card-closed");
  await pg.click("#rpSum");
  // the two files from AOGConfigOMatic's GitHub, saved by the browser under their own names in Downloads (GitHub answered by the check)
  const raw = "https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/";
  await pg.context().route(new RegExp("^" + raw.replace(/[.\/]/g, "\\$&") + "(ubxfwupdate\\.exe|UBX113\\.bin)$"),
   r => r.fulfill({status: 200, contentType: "application/octet-stream", body: Buffer.alloc(1000)}));
  for (const [id, name] of [["rpGetExe", "ubxfwupdate.exe"], ["rpGet", "UBX113.bin"]]) {
   if (await pg.locator("#" + id).isHidden()) { fail.push(what + ": no «Download " + name + "» with an F9P"); continue; }
   if ((await pg.locator("#" + id).getAttribute("href")) !== raw + name) fail.push(what + ": «Download " + name + "» does not point to AOGConfigOMatic's file");
   try {
    const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 5000}), pg.click("#" + id)]);
    if (dl.suggestedFilename() !== name) fail.push(what + ": «Download " + name + "» saves " + dl.suggestedFilename());
   } catch (e) { fail.push(what + ": «Download " + name + "» downloads nothing"); }
  }
  await expect(pg, what, "#rpFileWhere", /^in Downloads: «Download UBX113\.bin»$/);
  await bat(pg, "F9P", "aio-update-f9p-gps.bat", ['set "EXE=%~dp0ubxfwupdate.exe"', 'set "BIN=%~dp0UBX113.bin"',
   '"%SYS%\\curl.exe" -fL --connect-timeout 20 -m 600 -o "%BIN%" "https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/UBX113.bin"',
   'echo Receiver: ZED-F9P on the GPS port of 192.168.5.126', '"%EXE%" -p 192.168.5.126:2218 -b 460800:9600:460800 ',
   '"%PS%" -NoProfile -Command "if((Get-FileHash -Algorithm SHA256 -LiteralPath $env:BIN).Hash -ne \'6a4ba45804f88e60ca61583015c2d792e51f1ba83ec5b4268666fff8b5c94f8f\'){exit 1}" || goto badbin'], ["Not checked"]);
  // UBX113.bin in another folder: not fetched, still checked by its SHA-256; a program of your own: said not checked
  await pg.click("#rpWhereDet summary");
  await pg.fill("#rpFile", "C:\\fw\\UBX113.bin"); await pg.fill("#rpExe", "C:\\tools");
  await bat(pg, "F9P, own places", "aio-update-f9p-gps.bat", ['set "BIN=C:\\fw\\UBX113.bin"', 'set "EXE=C:\\tools\\ubxfwupdate.exe"',
   '"%PS%" -NoProfile -Command "if((Get-FileHash -Algorithm SHA256 -LiteralPath $env:BIN).Hash -ne \'6a4ba45804f88e60ca61583015c2d792e51f1ba83ec5b4268666fff8b5c94f8f\'){exit 1}" || goto badbin',
   "echo Not checked: the program is a copy of your own"], ["curl.exe", "cd9dc0b3"]);
  await pg.fill("#rpFile", "C:\\fw\\mine.bin");
  await bat(pg, "F9P, own file", "aio-update-f9p-gps.bat", ["echo Not checked: the firmware file is one of your own"], ["$env:BIN"]);
  await pg.fill("#rpFile", "C:\\a&b\\UBX113.bin");
  await pg.click("#rpBat"); await expectSoon(pg, what, "#rpMsg", /^Not made: .* \(& \^ < > \|\)/);
  await pg.fill("#rpFile", ""); await pg.fill("#rpExe", "");
  if ((await pg.locator('.rpFor[data-rx="f9p"] a').getAttribute("href")) !== raw + "UBX113.bin") fail.push(what + ": the F9P note's UBX113.bin link is not the pinned one");
  await pg.selectOption("#rpPort", "1");
  await has(pg, "Dual Left", ['\\Downloads\\UBX113.bin"']);
  if (!/^ZED-F9P: HPG 1\.13/.test(await pg.locator(".rpFor:not(.hidden)").innerText())) fail.push(what + ": the note is not the F9P's on GPS2");
  // an F9P named by its hardware only ("u-blox F9", zReceiver.ino) gets the F9P's file too
  await pg.selectOption("#rpPort", "0");
  const f9 = await pg.evaluate(() => { gpsJ = Object.assign({}, gpsJ, {model: "u-blox F9"}); rpFileFor = null; renderRpCmd(); return document.getElementById("rpCmd").value; });
  if (f9.indexOf('\\Downloads\\UBX113.bin"') < 0) fail.push(what + ": an F9P named \"u-blox F9\" does not get UBX113.bin: " + f9);
  await pg.close();
  pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?gps=um982", what);
  await pg.waitForTimeout(6000);
  await pg.click('nav button[data-t="gps"]'); await pg.waitForTimeout(600);
  await expect(pg, what, "#rpSum", /^UM982: u-blox's update program does not update it/);
  if (await pg.evaluate(() => document.getElementById("rpDet").open)) fail.push(what + ": the card is open with a UM982");
  await pg.click("#rpSum");
  if (!(await pg.locator("#rpCmdBox").isHidden()) || (await pg.locator("#rpCmdUm").isHidden())) fail.push(what + ": the UM982 gets a u-blox command");
  await pg.close();
 }
 // a newer build of the same version on GitHub: offered as new
 {
  const what = "Teensy page, newer build on GitHub";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/", what, j => { j.teensy.built = LATER; });
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 newer$/);
  if (await pg.locator("#ghInstall").isDisabled()) fail.push(what + ": Install from GitHub is not offered");
  if (await pg.locator("#ghNote").isHidden()) fail.push(what + ": no note about the new firmware");
  if (!(await dotShown(pg, 'nav button[data-t="firmware"]'))) fail.push(what + ": the Firmware tab shows no dot");
  await pg.close();
 }
}

// the XIAO, seed drill and sprayer pages
async function modulePages(browser, port) {
 // the XIAO page
 {
  const what = "XIAO page";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/xiao/", what);
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#hdr", /_XIAO_ESP32C3/);
  // the seed drill's 19 sections (PGN 229): one square each, not the 16 of PGN 254 alone
  for (let i = 0; i < 40 && (await pg.locator("#aSecs span").count()) !== 19; i++) await pg.waitForTimeout(250);
  if ((await pg.locator("#aSecs span").count()) !== 19) fail.push(what + ": Program → module should show the seed drill's 19 sections");
  await expect(pg, what, "#mFw", /AiO/);
  await expect(pg, what, "#ghVer", /^[\d.]+(, built .+)? installed$/);
  if (await pg.locator('nav button[data-t="prog"].new').count()) fail.push(what + ": the Firmware tab is marked new with nothing newer");
  await expect(pg, what, "#xBr", /^off \(WiFi tab\)$/);          // the WiFi bridge: off from new
  // the XIAO answers and the Teensy does not: its card's last readings go pale, and come back with it
  const pale = async o => { try { await pg.waitForFunction(v => getComputedStyle(document.getElementById("mFix").closest(".card").children[1]).opacity === v, o, {timeout: 6000}); return true; } catch (e) { return false; } };
  await pg.evaluate(() => { const f = window.__f = window.fetch;
   window.fetch = async (u, o) => { const r = await f(u, o); return String(u) === "/api/teensy" ? new Response(JSON.stringify(Object.assign(await r.json(), {ago: 60}))) : r; }; });
  if (!await pale("0.45")) fail.push(what + ": the module's readings of a minute ago show as if they were now");
  await pg.evaluate(() => { window.fetch = window.__f; });
  if (!await pale("1")) fail.push(what + ": the module's readings stay pale with the module answering again");
  await shot(pg, "xiao-status");
  for (const t of ["log", "wifi", "prog"]) {
   await pg.click('nav button[data-t="' + t + '"]'); await pg.waitForTimeout(800);
   if (!(await pg.locator("#t-" + t).isVisible())) fail.push(what + ": tab " + t + " does not show");
   if (t === "wifi") { await pg.click("#scan"); await pg.waitForTimeout(3500); await expect(pg, what, "#scanMsg", /networks/);
    // the WiFi bridge asks for a password of one's own on the XIAO's network (the simulator's XIAO has the default one):
    // said as the box is ticked; once a new password is typed, the note says the network moves to the module's numbers
    await pg.check('#fs input[name="bridge"]'); await pg.waitForTimeout(200);
    await expect(pg, what + " (WiFi bridge ticked, default password)", "#brNote", /needs a password of your own/);
    await pg.fill('#fs input[name="apPass"]', "my-own-pass"); await pg.waitForTimeout(200);
    await expect(pg, what + " (WiFi bridge ticked, a new password typed)", "#brNote", /moves from 192\.168\.4\.x to 192\.168\.5\.x: the XIAO page is then at http:\/\/192\.168\.5\.1\//);
    await pg.fill('#fs input[name="apPass"]', ""); await pg.uncheck('#fs input[name="bridge"]'); await pg.waitForTimeout(200);
    await expect(pg, what + " (WiFi bridge unticked again)", "#brNote", /^$/); }
   await shot(pg, "xiao-" + t);
  }
  await pg.close();
 }
 // the XIAO page with the module parked: the firmware's own .hex installed on the module over the link, then the
 // previous firmware put back (the XIAO password typed in the box that confirms each one, then remembered while the page is open)
 if (hex) {
  const what = "XIAO page, module firmware over the link";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/xiao/?park=1", what);
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  await pg.click('nav button[data-t="prog"]'); await pg.waitForTimeout(800);
  await expect(pg, what, "#tFw", /_AiO_WEB/);
  await expectSoon(pg, what, "#tGh", / installed$/);
  await expect(pg, what, "#tPrev", /^none kept yet/);
  if (!(await pg.locator("#tRevert").isDisabled())) fail.push(what + ": Go back is offered with no previous firmware kept");
  if (!(await pg.locator("#tGhInstall").isDisabled())) fail.push(what + ": Install from GitHub is offered with the same build");
  await holdAsk(pg, true);   // first with a wrong password: said in the box at once, nothing sent to the module
  await pg.setInputFiles("#tHexFile", hex); await pg.waitForTimeout(1000);
  await expect(pg, what, "#askTitle", /^Install this file on the module\?$/);
  await wrongPassword(pg, what + " (Install with a wrong password)");
  if (await pg.locator("#tProg").isVisible()) fail.push(what + ": the .hex was sent with a wrong password");
  await pg.click("#askNo"); await pg.waitForTimeout(200);
  await holdAsk(pg, false);
  await asked(pg);
  await pg.setInputFiles("#tHexFile", hex);   // Install from a file… in the module card: the box says what is inside
  await pg.waitForTimeout(1500);
  await askedSays(pg, what + " (Install from a file…)", /^Install this file on the module\?\n[\s\S]*Inside\s+v[\d.]+_AiO_WEB, built [\s\S]*XIAO network password/);
  await pg.waitForFunction(() => /^Done\./.test(document.getElementById("tMsg").textContent), null, {timeout: 60000}).catch(() => {});
  await expect(pg, what, "#tMsg", /^Done\. The module runs/);
  await expect(pg, what, "#tPrev", /_AiO_WEB, built/);
  await expectSoon(pg, what, "#logX", /checked by the Teensy/, 8000);   // the XIAO's own messages (polled every few seconds on any tab)
  await shot(pg, "xiao-module-updated");
  await pg.click("#tRevert");
  await pg.waitForFunction(() => /going back/.test(document.getElementById("tMsg").textContent), null, {timeout: 5000}).catch(() => {});
  await askedSays(pg, what + " (Go back)", /^Go back to the previous firmware\?\nPrevious\s+v[\d.]+_AiO_WEB, built /);
  await pg.waitForFunction(() => /^Done\./.test(document.getElementById("tMsg").textContent), null, {timeout: 60000}).catch(() => {});
  await expect(pg, what, "#tMsg", /^Done\. The module runs/);
  await expect(pg, what, "#tPrev", /^none kept yet/);
  await pg.close();
 }
 // an S3 XIAO when only the S3's .bin on GitHub is a newer build: new for it (a C3 would stay "installed")
 {
  const what = "XIAO S3 page, newer S3 build on GitHub";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/xiao/?chip=s3", what, j => { if (j.xiao.S3) j.xiao.S3.built = LATER; });
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#hdr", /_XIAO_ESP32S3/);
  await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 newer$/);
  if (await pg.locator("#ghInstall").isDisabled()) fail.push(what + ": Install from GitHub is not offered");
  if (!(await dotShown(pg, 'nav button[data-t="prog"]'))) fail.push(what + ": the Firmware tab shows no dot");
  await pg.close();
 }
 // the XIAO page when only the module's (Teensy's) .hex on GitHub is a newer build: the Firmware tab is marked too, for the module card
 {
  const what = "XIAO page, newer module build on GitHub";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/xiao/", what, j => { if (j.teensy) j.teensy.built = LATER; });
  await expectSoon(pg, what, "#ghVer", /^[\d.]+(, built .+)? installed$/);
  await expectSoon(pg, what, "#tGh", /built 31 Dec 2099 23:59 newer$/);
  if (!(await dotShown(pg, 'nav button[data-t="prog"]'))) fail.push(what + ": the Firmware tab shows no dot");
  if (!/module/.test(await pg.locator('nav button[data-t="prog"]').getAttribute("title") || "")) fail.push(what + ": the tab's tip does not name the module");
  await pg.close();
 }
 // Enter on the XIAO page: in the Module network password it does what the card's button does (here the action asks first, and
 // the check says no); in the box that confirms an installation an empty password does nothing, and a held Enter on Install
 // from GitHub opens the box but never also answers it, even with the password already in it. Files for the first install over
 // USB-C are refused in the box with the reason; a program without the XIAO firmware's name in it waits for "Install it anyway"
 {
  const what = "XIAO page, Enter in the password boxes";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/xiao/", what, j => { if (j.xiao.C3) j.xiao.C3.built = LATER; });
  const askOpen = async (re, how, sel) => {
   await pg.waitForTimeout(300);
   if (!(await pg.locator("#ask").isVisible())) { fail.push(what + ": " + how + " did not ask anything"); return; }
   await expect(pg, what, sel || "#askText", re);
   await pg.keyboard.press("Escape"); await pg.waitForTimeout(200);
   if (await pg.locator("#ask").isVisible()) fail.push(what + ": Escape does not close the question");
  };
  await pg.waitForTimeout(2500);
  await pg.click('nav button[data-t="wifi"]'); await pg.waitForTimeout(300);
  await pg.fill("#subnet", "192.168.7"); await pg.locator("#pwN").press("Enter"); await pg.waitForTimeout(300);
  if (await pg.locator("#ask").isVisible()) fail.push(what + ": Enter in the empty Module network password asked something");
  await pg.fill("#pwN", "agopengps"); await pg.locator("#pwN").press("Enter");
  await askOpen(/^Change the module's subnet to 192\.168\.7 and restart it\?/, "Enter in the Module network password");
  await pg.click('nav button[data-t="prog"]'); await pg.waitForTimeout(300);
  await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 newer$/);
  if (await pg.locator("#ghInstall").isDisabled()) fail.push(what + ": Install from GitHub is not offered");
  await pg.click("#ghInstall"); await pg.waitForTimeout(300);
  await expect(pg, what, "#askTitle", /^Install from GitHub on the XIAO\?$/);
  await expect(pg, what, "#askVerdict", /^✓ Newer than the one installed\.$/);
  await expect(pg, what, "#askPwL", /^XIAO network password$/);
  await pg.locator("#askIn").press("Enter"); await pg.waitForTimeout(300);
  if (!(await pg.locator("#ask").isVisible())) fail.push(what + ": Enter in the empty password field answered the box");
  await askOpen(/^Install from GitHub on the XIAO\?$/, "Install from GitHub", "#askTitle");
  // the password typed in the WiFi tab is offered in the box; Install from GitHub with a held Enter: the box, not its answer
  await pg.click('nav button[data-t="wifi"]'); await pg.fill("#pwW", "agopengps");
  await pg.click('nav button[data-t="prog"]'); await pg.waitForTimeout(300);
  await pg.focus("#ghInstall");
  await pg.keyboard.down("Enter"); await pg.keyboard.down("Enter"); await pg.keyboard.down("Enter"); await pg.keyboard.up("Enter");   // held: repeats
  await pg.waitForTimeout(300);
  if (await pg.locator("#ask").isVisible() && (await pg.inputValue("#askIn")) !== "agopengps") fail.push(what + ": the password typed in the WiFi tab is not offered in the box");
  await askOpen(/^Install from GitHub on the XIAO\?$/, "a held Enter on Install from GitHub", "#askTitle");
  const bin = Buffer.alloc(4096); bin[0] = 0xE9; bin[12] = 5;   // an ESP32-C3 program's header (chip id 5), no name inside
  for (const name of ["v4.5_XIAO_ESP32C3_USB.bin", "v4.5_XIAO_ESP32C3.merged.bin"]) {
   await pg.setInputFiles("#binFile", {name, mimeType: "application/octet-stream", buffer: bin}); await pg.waitForTimeout(300);
   await expect(pg, what + " (" + name + ")", "#askVerdict", /^✗ This is a file for the first install over USB-C\. Over WiFi choose v[\d.]+_XIAO_ESP32C3\.bin/);
   if (await pg.locator("#askIn").isVisible()) fail.push(what + ": the box for a refused file asks for the password");
   await askOpen(/^This file cannot be installed$/, "a file for USB-C (" + name + ")", "#askTitle");
  }
  await pg.setInputFiles("#binFile", {name: "v4.5_XIAO_ESP32C3.bin", mimeType: "application/octet-stream", buffer: bin}); await pg.waitForTimeout(300);
  if (await pg.locator("#ask").isVisible()) {
   await expect(pg, what, "#askVerdict", /^! Another program, not this XIAO firmware/);
   if (!(await pg.locator("#askForce").isVisible()) || !(await pg.locator("#askYes").isDisabled())) fail.push(what + ": a program without the XIAO firmware's name should wait for Install it anyway");
   await pg.locator("#askIn").press("Enter"); await pg.waitForTimeout(300);
   if (!(await pg.locator("#ask").isVisible())) fail.push(what + ": Enter answered the box before Install it anyway was ticked");
   await pg.check("#askForceIn");
   if (await pg.locator("#askYes").isDisabled()) fail.push(what + ": Install it anyway does not turn Install on");
  }
  await askOpen(/^Install this file on the XIAO\?$/, "a chosen .bin", "#askTitle");
  if (await pg.locator("#prog").isVisible()) fail.push(what + ": an installation started");
  await pg.click("#ghInstall"); await pg.waitForTimeout(300);   // Install from GitHub with a wrong password: nothing downloaded or sent
  await wrongPassword(pg, what + " (Install from GitHub with a wrong password)");
  if (await pg.locator("#prog").isVisible()) fail.push(what + ": Install from GitHub started with a wrong password");
  await pg.keyboard.press("Escape");
  await pg.close();
 }
 // the seed drill module's page: the Relay24_ESP32 on the network cable sowing a pass with 19 of its 24 relays (relay 1 =
 // section 1 and so on, 19 sections set); Settings: the relays set back to the program's pin config (the password asked in a
 // prompt);
 // Module: the search for Wi-Fi networks; Firmware: the program on GitHub (none until the .bin is on main), wrong files
 // refused, the report downloaded
 {
  const what = "Seed drill page";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/seeder/", what);
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  await expect(pg, what, "h1", /^Seeder module$/);
  await expect(pg, what, "#sub", /^on the cable as 192\.168\.5\.123 · program talking/);
  if (!(await pg.locator("#dot.on").count())) fail.push(what + ": the page is not connected to the pretend module");
  if (!(await pg.locator("#t-work").isVisible())) fail.push(what + ": the Sowing tab does not show first");
  if (await pg.locator("#simBar select").count() !== 3) fail.push(what + ": the strip should offer only the network, the other modules and the tractor");
  if ((await pg.locator("#secs span").count()) !== 19) fail.push(what + ": expected the 19 sections");
  if ((await pg.locator("#secs span.on").count()) !== 19) fail.push(what + ": expected 19 sections open while sowing");
  await expect(pg, what, "#detail", /^19 of 19 open · [\d.]+ km\/h · lift (idle|lowering|raising)/);
  if (await pg.locator("#silent").isVisible()) fail.push(what + ": 'program silent' shows while the program talks");
  await shot(pg, "seeder-status");
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-settings").isVisible())) fail.push(what + ": tab Settings does not show");
  if ((await pg.locator("#relays span").count()) !== 24) fail.push(what + ": expected the Relay24_ESP32's 24 relays");
  if ((await pg.locator("#relays span.on").count()) !== 19) fail.push(what + ": expected 19 relays on while sowing");
  await expect(pg, what, "#relayNote", /^24 relays, 19 of them sections: relay 1 follows section 1/);
  await expect(pg, what, "#r18", /^19S19$/);
  await expect(pg, what, "#r19", /^20–$/);
  if ((await pg.locator("#drillSecs").inputValue()) !== "19") fail.push(what + ": the Settings tab should show 19 sections on the seed drill");
  await pg.fill("#first", "0");
  await saveSends(pg, what, "/api/relays", "saveRelays()", "first=0"); await pg.waitForTimeout(1500);
  await expectSoon(pg, what, "#msgRelays", /done/);
  await expectSoon(pg, what, "#log", /relays follow the program's pin config/);
  await expect(pg, what, "#relayNote", /^24 relays, 8 of them sections: what each relay does comes from the program/);
  await savedTwice(pg, what, "#first", "saveRelays()", "/api/relays", "/api/settings", "first");
  await shot(pg, "seeder-settings");
  await pg.click('nav button[data-t="work"]'); await goesPale(pg, what, "#t-work", 5000);
  await pg.click('nav button[data-t="module"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-module").isVisible())) fail.push(what + ": tab Module does not show");
  await expect(pg, what, "#log", /ready: module IP 192\.168\.5\.123/);
  await expect(pg, what, "#log", /network cable connected/);
  await expect(pg, what, "#eth", /connected/);
  await expect(pg, what, "#ago229", /now/);
  await expect(pg, what, "#invert", /relay on = pin high$/);
  // the Wi-Fi settings as on the XIAO page: "Search for networks" lists what the module hears, strongest first, and a tap
  // chooses one; Save wants the password typed in its card (nothing is saved here: the module would restart). The one typed in
  // the Save box of the Settings tab is already in that field: emptied, Save asks for it
  await pg.click("#scan");
  await expectSoon(pg, what, "#scanMsg", /^4 networks · tap one to choose it$/);
  if ((await pg.locator("#netList button").count()) !== 4) fail.push(what + ": expected 4 networks in the list");
  await expect(pg, what, "#netList button:first-child", /^Farm WiFi-58 dBm · strong$/);
  await pg.locator("#netList button", {hasText: "Phone hotspot"}).click();
  if (await pg.inputValue("#staSsid") !== "Phone hotspot" || !(await pg.isChecked("#staOn"))) fail.push(what + ": a tap on a network does not choose it");
  if ((await pg.locator("#netList button.sel").count()) !== 1) fail.push(what + ": the network chosen is not marked");
  if (await pg.inputValue("#pwW") !== "agopengps") fail.push(what + ": the password typed in the boxes is not in the Network settings field");
  await pg.fill("#pwW", "");
  await pg.click("button[onclick='saveWifi()']");
  await expectSoon(pg, what, "#msgWifi", /^Type the password of the own Wi-Fi network\.$/);
  await shot(pg, "seeder-network");
  await pg.click('nav button[data-t="firmware"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-firmware").isVisible())) fail.push(what + ": tab Firmware does not show");
  await expect(pg, what, "#ver", /^Seeder_ESP32 v[\d.]+, built .+$/);
  await expect(pg, what, "#board", /^Relay24_ESP32$/);
  // the .bin on main, once there is one: the one the pretend module runs (or an older one, when the code changed and the
  // .bin did not yet); none yet: said so
  await expect(pg, what, "#ghVer", /^(no seed drill firmware on GitHub|v[\d.]+, built .+ (installed|older))$/);
  if (!(await pg.locator("#ghInstall").isDisabled())) fail.push(what + ": Install from GitHub is offered with nothing newer there");
  if (await pg.locator('nav button[data-t="firmware"].new').count()) fail.push(what + ": the Firmware tab is marked new with nothing newer");
  await shot(pg, "seeder-firmware");
  // wrong files, refused in the box as soon as they are chosen, with the reason and no password asked: the .merged.bin, a program
  // for the other board, the sprayer's program
  const sdBin = (fw, ver, built, board) => Buffer.concat([Buffer.from([0xE9]), Buffer.alloc(31),
   Buffer.from('{"fw":"' + fw + '","ver":"' + ver + '","built":"' + built + '"\0' + (board ? ',"board":"' + board + '"\0' : ""))]);
  for (const [name, buf, re] of [["Seeder_ESP32.ino.merged.bin", Buffer.alloc(64, 0xFF), /^✗ This is the wrong file: use Seeder_ESP32\.ino\.bin/],
   ["Seeder_ESP32.ino.bin", sdBin("Seeder_ESP32", "0.2", LATER, "KC868-A32"), /^✗ This program is for the KC868-A32 board, but this module is on the Relay24_ESP32 board/],
   ["Sprayer_ESP32.ino.bin", sdBin("Sprayer_ESP32", "0.10", LATER, ""), /^✗ This is the program Sprayer_ESP32, not this module's/]]) {
   await holdAsk(pg, true);
   await pg.setInputFiles("#bin", {name: name, mimeType: "application/octet-stream", buffer: buf}); await pg.waitForTimeout(500);
   await expect(pg, what + " (" + name + ")", "#askTitle", /^This file cannot be installed$/);
   await expect(pg, what + " (" + name + ")", "#askVerdict", re);
   if (await pg.locator("#askIn").isVisible()) fail.push(what + " (" + name + "): the box for a refused file asks for the password");
   await pg.click("#askNo"); await pg.waitForTimeout(200);
   if (await pg.locator("#ask").isVisible()) fail.push(what + " (" + name + "): Close does not close the box");
   await holdAsk(pg, false);
  }
  // the right file with a wrong password: said in the box at once, nothing sent
  await holdAsk(pg, true);
  await pg.setInputFiles("#bin", {name: "Seeder_ESP32.ino.bin", mimeType: "application/octet-stream", buffer: sdBin("Seeder_ESP32", "0.2", LATER, "Relay24_ESP32")});
  await pg.waitForTimeout(500);
  await expect(pg, what, "#askTitle", /^Install this file\?$/);
  await wrongPassword(pg, what + " (Install with a wrong password)");
  await pg.click("#askNo"); await pg.waitForTimeout(200);
  await holdAsk(pg, false);
  if (/program update/.test(await pg.locator("#log").textContent())) fail.push(what + ": a wrong file was sent to the module");
  try {
   const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 5000}), pg.click("#dumpBtn")]);
   const name = dl.suggestedFilename(), r = JSON.parse(require("fs").readFileSync(await dl.path(), "utf8"));
   if (!/^Seeder_ESP32_report_\d{4}-\d\d-\d\d_\d{4}\.json$/.test(name)) fail.push(what + ": the report is called " + name);
   if (!r.status || !r.status.out || !r.settings || r.settings.first !== 0)
    fail.push(what + ": the report misses the status or the settings");
   if (JSON.stringify(r).includes("agopengps")) fail.push(what + ": the report has the password in it");
  } catch (e) { fail.push(what + ": no report downloaded (" + e.message + ")"); }
  await expect(pg, what, "#dumpMsg", /^Downloaded: Seeder_ESP32_report_/);
  await pg.close();
 }
 // a newer build of the seed drill program on GitHub: offered, marked on the Firmware tab, downloaded from GitHub (here: a
 // made-up .bin with the version running and a later build date, since none is on main yet) and sent to the module,
 // which then runs it
 {
  const what = "Seed drill page, newer build on GitHub";
  const html = fs.readFileSync(path.join(site, "seeder", "index.html"), "utf8");
  const running = JSON.parse(/window\.SIM_BUILD=(\{.*?\});<\/script>/.exec(html)[1]).seeder.version;
  const bin = Buffer.concat([Buffer.from([0xE9]), Buffer.alloc(31),
   Buffer.from('{"fw":"Seeder_ESP32","ver":"' + running + '","built":"' + LATER + '"\0,"board":"Relay24_ESP32"\0'), Buffer.alloc(4000, 0x5A)]);
  const raw = "https://raw.githubusercontent.com/renatorgr/Boards/main/Seeder/Seeder_ESP32/Seeder_ESP32.ino.bin";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/seeder/#firmware", what,
   j => { j.seeder = {file: "Seeder/Seeder_ESP32/Seeder_ESP32.ino.bin", name: "Seeder_ESP32", version: running, built: LATER, board: "Relay24_ESP32", size: bin.length}; });
  const cors = {"Access-Control-Allow-Origin": "*"};
  await pg.route("https://api.github.com/repos/renatorgr/Boards/contents/Seeder/Seeder_ESP32?ref=main", r => r.fulfill({status: 200,
   contentType: "application/json", headers: cors, body: JSON.stringify([{type: "file", name: "Seeder_ESP32.ino.bin", size: bin.length, download_url: raw}])}));
  await pg.route(raw, r => r.fulfill({status: 200, contentType: "application/octet-stream", headers: cors, body: bin}));
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  if (!(await pg.locator("#t-firmware").isVisible())) fail.push(what + ": #firmware in the address does not open the Firmware tab");
  await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 newer$/);
  if (!(await pg.locator('nav button[data-t="firmware"].new').count())) fail.push(what + ": the Firmware tab is not marked new");
  if (await pg.locator("#ghInstall").isDisabled()) fail.push(what + ": Install from GitHub is not offered");
  else {
   await pg.click("#ghInstall");
   try { await pg.waitForFunction(() => /^Back:/.test(document.getElementById("msgProg").textContent), null, {timeout: 25000}); }
   catch (e) { fail.push(what + ": the module did not come back with the new program (" + (await pg.locator("#msgProg").textContent()) + ")"); }
   await expect(pg, what, "#msgProg", /^Back: it runs Seeder_ESP32 v[\d.]+, built 31 Dec 2099 23:59 for the Relay24_ESP32\.$/);
   await askedSays(pg, what, /^Install from GitHub\?\nOn GitHub\s+Seeder_ESP32 v[\d.]+, built 31 Dec 2099 23:59\s+Runs now\s+Seeder_ESP32 v[\d.]+, built [\s\S]*✓ Newer than the one installed\.\s+Every section closes during the update\.\s+Password of the own Wi-Fi network/);
   await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 installed$/);
   if (await pg.locator('nav button[data-t="firmware"].new').count()) fail.push(what + ": the Firmware tab is still marked new after the update");
  }
  await shot(pg, "seeder-firmware-updated");
  await pg.close();
 }
 // the sprayer module's page: 8 sections spraying on the X8 board's 8 relays, the rate on target, the boom pressure;
 // Settings: the section widths from the program, calibration and spraying settings saved (a higher target asks to slow
 // down), the total set to 0; Module: the relays, the search for Wi-Fi networks; Firmware: the program on GitHub, wrong
 // files refused, the report downloaded
 {
  const what = "Sprayer page";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/sprayer/", what);
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  await expect(pg, what, "h1", /^Sprayer module$/);
  await expect(pg, what, "#sub", /^on Farm WiFi as 192\.168\.5\.123 · program talking/);
  if (!(await pg.locator("#dot.on").count())) fail.push(what + ": the page is not connected to the pretend module");
  if (!(await pg.locator("#t-work").isVisible())) fail.push(what + ": the Spraying tab does not show first");
  if ((await pg.locator("#secs span.on").count()) !== 8) fail.push(what + ": expected 8 sections open while spraying");
  await expect(pg, what, "#bar", /^[23]\.\dbar$/);
  await expect(pg, what, "#lha", /^2\d\dL\/ha$/);
  if (!(await pg.locator("#lha.on-target").count())) fail.push(what + ": the rate is not shown on target");
  await expect(pg, what, "#target", /^target 240 L\/ha$/);
  await expect(pg, what, "#need", /^set [23]\.\d bar for the target$/);
  if (await pg.locator("#alarms").isVisible()) fail.push(what + ": an alarm shows while spraying as it should");
  await expect(pg, what, "#detail", /L\/min · [\d.]+ km\/h · 8\.00 m open \(16 nozzles\)/);
  if (!(await pg.locator("#sprCard").isVisible())) fail.push(what + ": the rate and pressure are missing with both sensors");
  await shot(pg, "sprayer-status");
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-settings").isVisible())) fail.push(what + ": tab Settings does not show");
  if (!(await pg.locator("#ppl").isVisible()) || !(await pg.locator("#pmax").isVisible())) fail.push(what + ": calibration fields missing with both sensors");
  await expect(pg, what, "#tool", /^8 sections of 1\.00 m$/);
  await shot(pg, "sprayer-settings");
  await pg.click("button[onclick='saveCalib()']"); await pg.waitForTimeout(800);
  await expectSoon(pg, what, "#msgCalib", /done/);
  await expectSoon(pg, what, "#log", /saved: pressure sensor \+ flow meter, 450\.0 pulses\/L/);
  // the flow meter test: Start, the pulses count while it sprays, Stop. The litres typed are a volume of their own (1.5 L,
  // about what the pretend sprayer puts through meanwhile), not one worked out from the count: every number shown after
  // must be the pulses counted divided by it. Then the warning for so few litres, the value put in use and the test listed
  await pg.click("#ftStart");
  await expectSoon(pg, what, "#log", /flow meter test started at \d{4}-\d\d-\d\d \d\d:\d\d/);
  await pg.waitForTimeout(3200);
  if (!(await pg.locator("#ftStop").isVisible()) || !/^[1-9]\d*$/.test(await pg.locator("#ftPulses").textContent())) fail.push(what + ": the flow meter test does not count pulses while it runs");
  await pg.click("#ftStop");
  await expectSoon(pg, what, "#log", /flow meter test stopped: \d+ pulses in \d+ s/);
  if (!(await pg.locator("#ftLitres").isVisible())) fail.push(what + ": the flow meter test does not ask for the litres after Stop");
  const rx = t => new RegExp(t.replace(/[.+()]/g, "\\$&"));
  const ftP = +(await pg.locator("#ftPulses").textContent()), ftPpl = (ftP / 1.5).toFixed(1), ftCh = (ftP / 1.5 / 450 - 1) * 100;
  await expect(pg, what, "#log", rx("flow meter test stopped: " + ftP + " pulses in "));   // the count shown is the one the module stopped at
  await pg.fill("#ftLitres", "1.5");
  await expect(pg, what, "#ftResult", rx("^" + ftPpl + "pulses per litre$"));
  await expect(pg, what, "#ftSub", new RegExp(rx("^" + (ftCh >= 0 ? "+" : "") + ftCh.toFixed(1) + " % against the 450.0 in use · ").source + "[\\d.]+ L\\/min on average at [23]\\.\\d bar$"));
  await expect(pg, what, "#ftWarn", /^Under 5 L measured/);
  await pg.locator("#ftLitres").blur();   // the picture of the whole page moves it: a click from inside a field then lands beside the button
  await shot(pg, "sprayer-flow-test");
  await pg.getByRole("button", {name: "Use this value"}).click();
  await expectSoon(pg, what, "#msgFt", rx("^done: " + ftPpl + " pulses per litre now in use$"));
  await expectSoon(pg, what, "#ftKept", new RegExp("^\\d{4}-\\d\\d-\\d\\d \\d\\d:\\d\\d · " + rx(ftPpl + " pulses/L (used, was 450.0) · " + ftP + " pulses, 1.5 L in ").source + "0:0\\d, [\\d.]+ L\\/min, [23]\\.\\d bar$"));
  await expectSoon(pg, what, "#log", rx("flow meter test: " + ftP + " pulses / 1.50 L = " + ftPpl + " pulses/L, now in use (was 450.0)"));
  if (parseFloat(await pg.inputValue("#ppl")) !== +ftPpl) fail.push(what + ": the pulses per litre field does not show the flow meter test's value");
  if (await pg.locator("#ftStart").isHidden()) fail.push(what + ": Start does not come back after a flow meter test is saved");
  // a page left open since before the test (450 in its field, as it loaded it) saves the Sensors card: the pulses per litre
  // does not go with it, so the test's value stays in use and is still told as a test's; the field then shows it
  const tested = () => pg.evaluate(async () => (await (await fetch("/api/status")).json()).ft.tested);
  const calibSent = () => pg.evaluate(async () => { const f = window.fetch; let body = null;
   window.fetch = (u, o) => { if (String(u).indexOf("/api/calib") >= 0) body = String(o.body); return f(u, o); };
   saveCalib(); for (let i = 0; i < 40 && body === null; i++) await new Promise(r => setTimeout(r, 50));
   window.fetch = f; return body; });
  await pg.evaluate(() => { pplLoaded = 450; document.getElementById("ppl").value = "450"; });
  let calibBody = await calibSent();
  if (calibBody === null || /(^|&)ppl=/.test(calibBody)) fail.push(what + ": a page with an older pulses per litre sends it when the Sensors card is saved (" + calibBody + ")");
  await expectSoon(pg, what, "#log", rx("saved: pressure sensor + flow meter, " + ftPpl + " pulses/L"));
  await expectSoon(pg, what, "#msgCalib", /done/);
  if (parseFloat(await pg.inputValue("#ppl")) !== +ftPpl || !(await tested())) fail.push(what + ": the Sensors card saved from a page with an older value undoes the flow meter test's value");
  // changed elsewhere and not edited here, the field follows the module within a status or two
  await pg.evaluate(() => { pplLoaded = 450; document.getElementById("ppl").value = "450"; });
  try { await pg.waitForFunction(v => parseFloat(document.getElementById("ppl").value) === v, +ftPpl, {timeout: 4000}); }
  catch (e) { fail.push(what + ": the pulses per litre field does not follow a value changed elsewhere"); }
  // typed here, it goes: no longer a test's value
  await pg.fill("#ppl", "431");
  calibBody = await calibSent();
  if (!/(^|&)ppl=431(&|$)/.test(calibBody || "")) fail.push(what + ": a pulses per litre typed in the Sensors card is not sent (" + calibBody + ")");
  await expectSoon(pg, what, "#log", /saved: pressure sensor \+ flow meter, 431\.0 pulses\/L/);
  if (await tested()) fail.push(what + ": a pulses per litre typed by hand is still told as a flow meter test's");
  // rate control: no valve as it comes; the two lists offer the board's valve pins and its relays; automatic is refused
  // without a valve; the valve saved on the two pins, + pressed, automatic on and off again
  await expect(pg, what, "#rcNow", /^No valve set\.$/);
  if ((await pg.locator("#rcUp option").count()) !== 11 || (await pg.locator("#rcUp option").nth(1).textContent()) !== "pin G21 (motor driver)")
   fail.push(what + ": the valve's list does not offer no valve, the two valve pins and the 8 relays");
  await pg.check("#rcOn");
  await pg.click("button[onclick='saveRc()']");
  await expectSoon(pg, what, "#msgRc", /^automatic needs the valve's two outputs$/);
  await pg.uncheck("#rcOn");
  await pg.selectOption("#rcUp", "9"); await pg.selectOption("#rcDown", "8");
  await pg.click("button[onclick='saveRc()']");
  await expectSoon(pg, what, "#msgRc", /^the valve goes on two relays or on the two valve pins, not one of each$/);
  await pg.selectOption("#rcDown", "10");
  await pg.click("button[onclick='saveRc()']");
  await expectSoon(pg, what, "#msgRc", /^done$/);
  await expectSoon(pg, what, "#log", /saved: rate control off, valve on outputs 9 \(raise\) and 10 \(lower\), by flow, within 3 %, 7 s, response 5/);
  await expectSoon(pg, what, "#rcNow", /^Now: off, the valve is moved by hand · 0 pulses since the start/);
  await pg.click("button[onclick=\"rcMove('up')\"]");
  await expectSoon(pg, what, "#rcNow", /· 1 pulses since the start \(0\.3 s up, 0\.0 s down\)$/);
  await pg.check("#rcOn");
  await pg.click("button[onclick='saveRc()']");
  await expectSoon(pg, what, "#rcNow", /^Now: (on target|raising|lowering) \(rate [+-]?\d+ %\)/);
  await shot(pg, "sprayer-rate-control");
  await pg.click('nav button[data-t="work"]'); await goesPale(pg, what, "#t-work", 5000); await pg.click('nav button[data-t="settings"]');
  await pg.uncheck("#rcOn");
  await pg.click("button[onclick='saveRc()']");
  await expectSoon(pg, what, "#rcNow", /^Now: off, the valve is moved by hand/);
  await pg.fill("#rcGain", "4");
  await saveSends(pg, what, "/api/rc", "saveRc()", "gain=4");
  await pg.waitForTimeout(1000); await savedTwice(pg, what, "#rcGain", "saveRc()", "/api/rc", "/api/settings", "rcGain");
  await pg.fill("#rate", "400");
  await saveSends(pg, what, "/api/spray", "saveSpray()", "rate=400"); await pg.waitForTimeout(800);
  await expectSoon(pg, what, "#msgSpray", /done/);
  await expectSoon(pg, what, "#log", /saved: target 400 L\/ha, nozzles every 0\.50 m, 1\.60 L\/min at 3\.0 bar, 1\.0-6\.0 bar, flow \+-20 %/);
  await pg.fill("#pLow", "7");
  await pg.click("button[onclick='saveSpray()']"); await pg.waitForTimeout(800);
  await expectSoon(pg, what, "#msgSpray", /the minimum pressure must be below the maximum/);
  // the password typed in the first box is offered in every next one (here: Total back to 0), and OK sends it
  await holdAsk(pg, true);
  await pg.getByRole("button", {name: "Total back to 0"}).click(); await pg.waitForTimeout(300);
  if (await pg.inputValue("#askIn") !== "agopengps") { fail.push(what + ": the password typed before is not offered again in the next box"); await pg.fill("#askIn", "agopengps"); }
  await pg.click("#askYes"); await holdAsk(pg, false); await pg.waitForTimeout(1200);
  await expectSoon(pg, what, "#msgTotal", /done/);
  await expectSoon(pg, what, "#total", /^0\.\d L$/);
  await expectSoon(pg, what, "#log", /total set to 0 from the page/);
  await pg.click('nav button[data-t="work"]'); await pg.waitForTimeout(1200);
  try { await pg.waitForSelector("#lha.off-target", {timeout: 5000}); } catch (e) { /* reported below */ }
  if (!(await pg.locator("#lha.off-target").count())) fail.push(what + ": the rate is not shown off target with a 400 L/ha target");
  await expect(pg, what, "#need", /^\d\.\d bar needed, slow down to \d\.\d km\/h$/);
  await pg.click('nav button[data-t="module"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-module").isVisible())) fail.push(what + ": tab Module does not show");
  if ((await pg.locator("#relays span").count()) !== 8) fail.push(what + ": expected the X8 board's 8 relays");
  await expect(pg, what, "#relayNote", /^8 relays, 8 of them sections/);
  // the Wi-Fi settings as on the XIAO page: "Search for networks" lists what the module hears, strongest first, and a tap
  // chooses one; Save wants the password typed in its card (nothing is saved here: the module would restart). The one typed in
  // the boxes is already in that field: emptied, Save asks for it
  await pg.click("#scan");
  await expectSoon(pg, what, "#scanMsg", /^4 networks · tap one to choose it$/);
  if ((await pg.locator("#netList button").count()) !== 4) fail.push(what + ": expected 4 networks in the list");
  await expect(pg, what, "#netList button:first-child", /^Farm WiFi-58 dBm · strong$/);
  await pg.locator("#netList button", {hasText: "Phone hotspot"}).click();
  if (await pg.inputValue("#staSsid") !== "Phone hotspot" || !(await pg.isChecked("#staOn"))) fail.push(what + ": a tap on a network does not choose it");
  if ((await pg.locator("#netList button.sel").count()) !== 1) fail.push(what + ": the network chosen is not marked");
  if (await pg.inputValue("#pwW") !== "agopengps") fail.push(what + ": the password typed in the boxes is not in the Network settings field");
  await pg.fill("#pwW", "");
  await pg.click("button[onclick='saveWifi()']");
  await expectSoon(pg, what, "#msgWifi", /^Type the password of the own Wi-Fi network\.$/);
  await shot(pg, "sprayer-module");
  await pg.click('nav button[data-t="firmware"]'); await pg.waitForTimeout(700);
  if (!(await pg.locator("#t-firmware").isVisible())) fail.push(what + ": tab Firmware does not show");
  await expect(pg, what, "#ver", /^Sprayer_ESP32 v[\d.]+, built .+$/);
  await expect(pg, what, "#board", /^ESP32_Relay_X8$/);
  // the .bin on main: the one the pretend module runs (or an older one, when the code changed and the .bin did not yet)
  await expect(pg, what, "#ghVer", /^v[\d.]+, built .+ (installed|older)$/);
  if (!(await pg.locator("#ghInstall").isDisabled())) fail.push(what + ": Install from GitHub is offered with nothing newer there");
  if (await pg.locator('nav button[data-t="firmware"].new').count()) fail.push(what + ": the Firmware tab is marked new with nothing newer");
  await shot(pg, "sprayer-firmware");
  // wrong files, refused in the box as soon as they are chosen, with the reason and no password asked: the .merged.bin, a program
  // for another board, the seed drill's program
  const sprBin = (ver, built, board) => Buffer.concat([Buffer.from([0xE9]), Buffer.alloc(31),
   Buffer.from('{"fw":"Sprayer_ESP32","ver":"' + ver + '","built":"' + built + '"\0,"board":"' + board + '"\0')]);
  for (const [name, buf, re] of [["Sprayer_ESP32.ino.merged.bin", Buffer.alloc(64, 0xFF), /^✗ This is the wrong file: use Sprayer_ESP32\.ino\.bin/],
   ["Sprayer_ESP32.ino.bin", sprBin("0.10.0", LATER, "ESP32 dev module"), /^✗ This program is for the ESP32 dev module board, but this module is on the ESP32_Relay_X8 board/],
   ["Seeder_ESP32.ino.bin", Buffer.concat([Buffer.from([0xE9]), Buffer.alloc(31), Buffer.from('{"fw":"Seeder_ESP32","ver":"0.2","built":"' + LATER + '"')]), /^✗ This is the program Seeder_ESP32, not this module's/]]) {
   await holdAsk(pg, true);
   await pg.setInputFiles("#bin", {name: name, mimeType: "application/octet-stream", buffer: buf}); await pg.waitForTimeout(500);
   await expect(pg, what + " (" + name + ")", "#askTitle", /^This file cannot be installed$/);
   await expect(pg, what + " (" + name + ")", "#askVerdict", re);
   if (await pg.locator("#askIn").isVisible()) fail.push(what + " (" + name + "): the box for a refused file asks for the password");
   await pg.click("#askNo"); await pg.waitForTimeout(200);
   if (await pg.locator("#ask").isVisible()) fail.push(what + " (" + name + "): Close does not close the box");
   await holdAsk(pg, false);
  }
  if (/program update/.test(await pg.locator("#log").textContent())) fail.push(what + ": a wrong file was sent to the module");
  try {
   const [dl] = await Promise.all([pg.waitForEvent("download", {timeout: 5000}), pg.click("#dumpBtn")]);
   const name = dl.suggestedFilename(), r = JSON.parse(require("fs").readFileSync(await dl.path(), "utf8"));
   if (!/^Sprayer_ESP32_report_\d{4}-\d\d-\d\d_\d{4}\.json$/.test(name)) fail.push(what + ": the report is called " + name);
   if (!r.status || !r.status.rate || !r.settings || r.settings.rate !== 400)
    fail.push(what + ": the report misses the status or the settings");
   if (JSON.stringify(r).includes("agopengps")) fail.push(what + ": the report has the password in it");
  } catch (e) { fail.push(what + ": no report downloaded (" + e.message + ")"); }
  await expect(pg, what, "#dumpMsg", /^Downloaded: Sprayer_ESP32_report_/);
  await pg.close();
 }
 // a tab that had the sprayer page open before Renato's red nozzles (its state saved with the old defaults, 120 L/ha and
 // 0.8 L/min) takes the new ones when the page opens again; a target changed on the page stays
 {
  const what = "Sprayer page, a tab from before the red nozzles";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/sprayer/", what);
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  for (const [rate, want] of [[120, 240], [300, 300]]) {
   await pg.evaluate(([k, r]) => { const x = JSON.parse(sessionStorage.getItem(k)); x.rate = r; x.nzFl = 0.8; delete x.redNozzles;
    sessionStorage.setItem(k, JSON.stringify(x));
    const set = Storage.prototype.setItem; Storage.prototype.setItem = function (a, b) { if (a !== k) set.call(this, a, b); };
    location.reload(); }, ["aiosim.sprayer", rate]);
   await pg.waitForTimeout(2500);
   await expectSoon(pg, what, "#target", new RegExp("^target " + want + " L/ha$"));
   const x = await pg.evaluate(k => JSON.parse(sessionStorage.getItem(k)), "aiosim.sprayer");
   if (x.nzFl !== 1.6) fail.push(what + ": the nozzle flow saved is " + x.nzFl + " L/min, not the red nozzles' 1.6");
   if (x.rate !== want) fail.push(what + ": the target saved is " + x.rate + " L/ha, not the " + want + " shown");
   // opened again as it is, it keeps that target
   await pg.reload(); await pg.waitForTimeout(2500);
   await expectSoon(pg, what + ", opened again", "#target", new RegExp("^target " + want + " L/ha$"));
  }
  // opened while the module restarts (no answer saves anything then): the new target and nozzle flow are saved all the same, so
  // the Teensy page's Machine tab reads them
  await pg.evaluate(k => { const x = JSON.parse(sessionStorage.getItem(k)); x.rate = 120; x.nzFl = 0.8; delete x.redNozzles;
   x.t0 = Date.now() + 30000; sessionStorage.setItem(k, JSON.stringify(x));
   const set = Storage.prototype.setItem; Storage.prototype.setItem = function (a, b) { if (a !== k) set.call(this, a, b); };
   location.reload(); }, "aiosim.sprayer");
  await pg.waitForTimeout(1500);
  {
   const x = await pg.evaluate(k => JSON.parse(sessionStorage.getItem(k)), "aiosim.sprayer");
   if (!(x.t0 > Date.now())) fail.push(what + ": the module was not restarting when the page opened again (the check's own fault)");
   if (x.rate !== 240 || x.nzFl !== 1.6 || !x.redNozzles) fail.push(what + ", opened while the module restarts: saved as "
    + JSON.stringify({rate: x.rate, nzFl: x.nzFl, redNozzles: x.redNozzles}) + ", not with the red nozzles");
  }
  await pg.close();
 }
 // a newer build of the sprayer program on GitHub: offered, marked on the Firmware tab, downloaded from GitHub (here: the
 // .bin on main with the version running and a later build date) and sent to the module, which then runs it
 {
  const what = "Sprayer page, newer build on GitHub";
  const html = fs.readFileSync(path.join(site, "sprayer", "index.html"), "utf8");
  const running = JSON.parse(/window\.SIM_BUILD=(\{.*?\});<\/script>/.exec(html)[1]).sprayer.version;
  const onMain = fs.readFileSync(path.join(__dirname, "..", "..", "Sprayer", "Sprayer_ESP32", "Sprayer_ESP32.ino.bin"));
  const bin = Buffer.from(onMain.toString("latin1").replace(/\{"fw":"Sprayer_ESP32","ver":"[^"]*","built":"[^"]*"/,
   '{"fw":"Sprayer_ESP32","ver":"' + running + '","built":"' + LATER + '"'), "latin1");
  const raw = "https://raw.githubusercontent.com/renatorgr/Boards/main/Sprayer/Sprayer_ESP32/Sprayer_ESP32.ino.bin";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/sprayer/#firmware", what,
   j => { Object.assign(j.sprayer, {version: running, built: LATER, size: bin.length}); });
  const cors = {"Access-Control-Allow-Origin": "*"};
  await pg.route("https://api.github.com/repos/renatorgr/Boards/contents/Sprayer/Sprayer_ESP32?ref=main", r => r.fulfill({status: 200,
   contentType: "application/json", headers: cors, body: JSON.stringify([{type: "file", name: "Sprayer_ESP32.ino.bin", size: bin.length, download_url: raw}])}));
  await pg.route(raw, r => r.fulfill({status: 200, contentType: "application/octet-stream", headers: cors, body: bin}));
  await answerAsk(pg, "agopengps");
  await pg.waitForTimeout(2500);
  if (!(await pg.locator("#t-firmware").isVisible())) fail.push(what + ": #firmware in the address does not open the Firmware tab");
  await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 newer$/);
  if (!(await pg.locator('nav button[data-t="firmware"].new').count())) fail.push(what + ": the Firmware tab is not marked new");
  if (await pg.locator("#ghInstall").isDisabled()) fail.push(what + ": Install from GitHub is not offered");
  else {
   await pg.click("#ghInstall");
   try { await pg.waitForFunction(() => /^Back:/.test(document.getElementById("msgProg").textContent), null, {timeout: 25000}); }
   catch (e) { fail.push(what + ": the module did not come back with the new program (" + (await pg.locator("#msgProg").textContent()) + ")"); }
   await expect(pg, what, "#msgProg", /^Back: it runs Sprayer_ESP32 v[\d.]+, built 31 Dec 2099 23:59 for the ESP32_Relay_X8\.$/);
   await askedSays(pg, what, /^Install from GitHub\?\nOn GitHub\s+Sprayer_ESP32 v[\d.]+, built 31 Dec 2099 23:59\s+Runs now\s+Sprayer_ESP32 v[\d.]+, built [\s\S]*✓ Newer than the one installed\.\s+The sections close during the update\.\s+Password of the own Wi-Fi network/);
   await expect(pg, what, "#ghVer", /built 31 Dec 2099 23:59 installed$/);
   if (await pg.locator('nav button[data-t="firmware"].new').count()) fail.push(what + ": the Firmware tab is still marked new after the update");
  }
  await shot(pg, "sprayer-firmware-updated");
  await pg.close();
 }
 // the sprayer page inside a web card: Save and restart (Module tab) asks yes / no (Escape is a no); Restart module (Firmware tab)
 // and a chosen .bin ask in one box with the password, the one typed in Network settings already in it (Cancel does nothing, Enter
 // with no password does nothing, a wrong one is refused and forgotten, Enter after the right one restarts the module, which is
 // offered again after the restart and when the page is opened again, never in another tab; the rules of pwRules); the box with
 // the most in it still fits the smallest card. The pretend module's password is not its default (simPassword)
 {
  const what = "Sprayer page in a web card", PW = "sprayer7k";
  const [pg, fr] = await card(browser, port, "/Boards/sprayer/#module", what);
  if (fr) {
   if (!(await fr.locator("#t-module").isVisible())) fail.push(what + ": #module in the address does not open the Module tab");
   await simPassword(fr, what, "aiosim.sprayer", PW);
   await fr.fill("#pwW", PW);
   await fr.click("button:has-text('Save and restart the module')");
   await askShown(fr, what, /^Save and restart the module\? Its Wi-Fi goes off/, false);
   await shot(pg, "sprayer-card-ask");
   await fr.locator("#askYes").press("Escape"); await askClosed(fr, what, "Escape");
   await expect(fr, what, "#msgWifi", /^$/);
   await fr.locator("#pwW").press("Enter");   // Enter in the password: the same question
   await askShown(fr, what, /^Save and restart the module\? Its Wi-Fi goes off/, false);
   await fr.locator("#askYes").press("Escape"); await askClosed(fr, what, "Escape");
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   const onMain = path.join(__dirname, "..", "..", "Sprayer", "Sprayer_ESP32", "Sprayer_ESP32.ino.bin");
   await fr.setInputFiles("#bin", onMain);
   await askShown(fr, what, /^The sections close during the update\.$/, true, /^Install this file\?$/);
   await expect(fr, what, "#askPwL", /^Password of the own Wi-Fi network$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password typed in Network settings is not offered in the install box");
   await shot(pg, "sprayer-card-file");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password is not offered again in the restart box");
   await shot(pg, "sprayer-card-password");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await expect(fr, what, "#msgProg", /^$/);
   await fr.click("#restart");
   await fr.fill("#askIn", ""); await fr.locator("#askIn").press("Enter"); await fr.waitForTimeout(200);
   if (!(await fr.locator("#ask").isVisible())) { fail.push(what + ": Enter with no password typed answers the question"); await fr.click("#restart"); }
   await fr.fill("#askIn", "wrongpass"); await fr.locator("#askIn").press("Enter"); await askClosed(fr, what, "Enter");
   await expectSoon(fr, what, "#msgProg", /^wrong password$/);
   if (await fr.inputValue("#pwW") !== "") fail.push(what + ": a refused password stays in the Network settings field");
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== "") fail.push(what + ": a refused password is offered again");
   await fr.fill("#askIn", PW); await fr.locator("#askIn").press("Enter"); await askClosed(fr, what, "Enter");
   await expectSoon(fr, what, "#msgProg", /^done, restarting/);
   await fr.waitForTimeout(3000);
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password is not offered again after the restart");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await fr.evaluate(() => location.reload()); await fr.waitForTimeout(2500);   // the page opened again in the same tab
   if (await fr.inputValue("#pwW") !== PW) fail.push(what + ": the password is forgotten when the page is opened again");
   await otherTab(pg, port, "/Boards/sprayer/#module", what);
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   await pwRules(fr, what, "sprayerPw", PW);
   await fr.waitForTimeout(3000);   // the module back after the restart
   await fr.fill("#pwW", PW);   // kept again: a wrong password typed over it in the box is refused, and the one kept stays
   // a .bin with a wrong password: said in the box at once, nothing sent; the right one typed there installs it
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   await fr.setInputFiles("#bin", onMain);
   await askShown(fr, what, /^The sections close during the update\.$/, true, /^Install this file\?$/);
   await wrongPassword(fr, what + " (Install with a wrong password)");
   await shot(pg, "sprayer-card-wrong-password");
   const wb = await fr.locator(".askBox").boundingBox(), wy = await fr.locator("#askYes").boundingBox();
   if (!wb || !wy || wb.y + wb.height > 320 || wy.y + wy.height > 320) fail.push(what + ": with the wrong-password line the box or its Install button leaves the card");
   await expect(fr, what, "#msgProg", /^$/);
   if (await fr.inputValue("#pwW") !== PW) fail.push(what + ": a wrong password typed in the install box took away the one kept, which was not refused");
   await fr.fill("#askIn", PW); await fr.locator("#askIn").press("Enter"); await askClosed(fr, what, "Install with the right password");
   await expectSoon(fr, what, "#msgProg", /^(Sending|Installed)/);
  }
  await pg.close();
 }
 // the seed drill page inside a web card, as the sprayer's: the own network's password typed once. The one typed in Network
 // settings is offered in the install and restart boxes; a wrong one is refused and forgotten (also in Network settings); the
 // right one restarts the module and is offered again after the restart and when the page is opened again in the same tab, never
 // in another tab; the rules of pwRules. The pretend module's password is not its default (simPassword)
 {
  const what = "Seed drill page in a web card", PW = "seeder7k";
  const [pg, fr] = await card(browser, port, "/Boards/seeder/#module", what);
  if (fr) {
   if (!(await fr.locator("#t-module").isVisible())) fail.push(what + ": #module in the address does not open the Module tab");
   if (await fr.inputValue("#pwW") !== "") fail.push(what + ": a new tab offers a password nobody typed");
   await simPassword(fr, what, "aiosim.seeder", PW);
   await fr.fill("#pwW", PW);
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   const onMain = path.join(__dirname, "..", "..", "Seeder", "Seeder_ESP32", "Seeder_ESP32.ino.bin");
   await fr.setInputFiles("#bin", onMain);
   await askShown(fr, what, /^Every section closes during the update\.$/, true, /^Install this file\?$/);
   await expect(fr, what, "#askPwL", /^Password of the own Wi-Fi network$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password typed in Network settings is not offered in the install box");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password is not offered again in the restart box");
   await shot(pg, "seeder-card-password");
   await fr.fill("#askIn", "wrongpass"); await fr.locator("#askIn").press("Enter"); await askClosed(fr, what, "Enter");
   await expectSoon(fr, what, "#msgProg", /^wrong password$/);
   if (await fr.inputValue("#pwW") !== "") fail.push(what + ": a refused password stays in the Network settings field");
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== "") fail.push(what + ": a refused password is offered again");
   await fr.fill("#askIn", PW); await fr.locator("#askIn").press("Enter"); await askClosed(fr, what, "Enter");
   await expectSoon(fr, what, "#msgProg", /^done, restarting/);
   if (await fr.inputValue("#pwW") !== PW) fail.push(what + ": the password typed in the restart box is not in the Network settings field");
   await fr.waitForTimeout(3000);
   await fr.click("#restart");
   await askShown(fr, what, /^Every section closes for a few seconds\.$/, true, /^Restart the module\?$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password is not offered again after the restart");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await fr.evaluate(() => location.reload()); await fr.waitForTimeout(2500);   // the page opened again in the same tab
   if (await fr.inputValue("#pwW") !== PW) fail.push(what + ": the password is forgotten when the page is opened again");
   await otherTab(pg, port, "/Boards/seeder/#module", what);
   // a .bin with a wrong password typed over the one kept: said in the box at once, nothing sent; the one kept, not refused, stays
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   await fr.setInputFiles("#bin", onMain);
   await askShown(fr, what, /^Every section closes during the update\.$/, true, /^Install this file\?$/);
   if (await fr.inputValue("#askIn") !== PW) fail.push(what + ": the password is not offered in the install box after the page was opened again");
   await wrongPassword(fr, what + " (Install with a wrong password)");
   if (await fr.inputValue("#pwW") !== PW) fail.push(what + ": a wrong password typed in the install box took away the one kept, which was not refused");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await expect(fr, what, "#msgProg", /^$/);
   await pwRules(fr, what, "seederPw", PW);
  }
  await pg.close();
 }
}

// the Teensy page in a web card, and in the Implement role
async function teensyPagesMore(browser, port) {
 // the Teensy page inside a web card: Restart Teensy asks yes / no; a chosen .hex without the update page inside is shown in the
 // box with the warning, and Install waits for "Install it anyway"
 {
  const what = "Teensy page in a web card";
  const [pg, fr] = await card(browser, port, "/Boards/teensy/?park=1", what);
  if (fr) {
   await fr.click('nav button[data-t="firmware"]'); await fr.waitForTimeout(300);
   await fr.click("#reboot");
   await askShown(fr, what, /^Restart the Teensy\? Autosteer and GPS stop for a few seconds\.$/, false);
   await shot(pg, "teensy-card-ask");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await expect(fr, what, "#fwMsg", /^$/);
   await fr.focus("#reboot");   // a held Enter on Restart Teensy: one question, not also its answer
   await pg.keyboard.down("Enter"); await pg.keyboard.down("Enter"); await pg.keyboard.down("Enter"); await pg.keyboard.up("Enter");
   await askShown(fr, what, /^Restart the Teensy\?/, false);
   if (await fr.locator("#ask").isVisible()) { await fr.click("#askNo"); await askClosed(fr, what, "Cancel"); }
   await expect(fr, what, "#fwMsg", /^$/);
   const hexOf = text => {   // text as an Intel HEX file, 16 bytes a line
    const b = Buffer.from(text, "latin1"), l = [];
    for (let i = 0; i < b.length; i += 16) {
     const r = [Math.min(16, b.length - i), (i >> 8) & 255, i & 255, 0, ...b.subarray(i, i + 16)];
     l.push(":" + [...r, (256 - r.reduce((x, y) => x + y, 0) % 256) % 256].map(x => x.toString(16).padStart(2, "0").toUpperCase()).join(""));
    }
    return l.join("\n") + "\n:00000001FF\n";
   };
   await fr.setInputFiles("#hexFile", {name: "v4.5_AiO_WEB.ino.hex", mimeType: "text/plain", buffer: Buffer.from(hexOf("fw_teensy41 [boot] v4.5_AiO_WEB, built Nov 13 2026 10:00:00 "))});
   await askShown(fr, what, /^Autosteer must be off and the tractor stopped\./, false, /^Install this file\?$/);
   await expect(fr, what, "#askVerdict", /^! No update page inside: the next update will have to be by USB\.$/);
   if (!(await fr.locator("#askYes").isDisabled())) fail.push(what + ": Install is on before Install it anyway is ticked");
   await fr.check("#askForceIn");
   if (await fr.locator("#askYes").isDisabled()) fail.push(what + ": Install it anyway does not turn Install on");
   await shot(pg, "teensy-card-file");
   await fr.click("#askNo"); await askClosed(fr, what, "Cancel");
   await expect(fr, what, "#fwMsg", /^$/);
   await fr.click("#reboot");
   await fr.click("#askYes"); await askClosed(fr, what, "OK");
   await expectSoon(fr, what, "#fwMsg", /^Restarting/);
  }
  await pg.close();
 }
 // the Teensy page of a module in the Implement role (README "Implement mode"): after the restart it shows no steering card, no
 // operating mode and no steering warning; the watchdog stays; a module in the Tractor role shows them all
 {
  const what = "Teensy page, Implement role";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?park=1&gps=dualf9p", what);
  await answerAsk(pg);
  await pg.waitForTimeout(2500);
  const shown = () => pg.evaluate(() => [...document.querySelectorAll("section:not(.hidden) .card")].filter(c => c.offsetParent !== null)
   .map(c => (c.querySelector("h2").innerText || "").replace("?", "").trim().toLowerCase()));
  const has = (l, n) => l.some(x => x === n);
  let c = await shown();
  if (!has(c, "steering")) fail.push(what + ": a tractor's module shows no Steering card on Status (" + c.join(", ") + ")");
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(700);
  c = await shown();
  for (const n of ["operating mode", "autosteer safety", "steering", "module role"]) if (!has(c, n)) fail.push(what + ": a tractor's module shows no «" + n + "» card in Settings");
  // Settings and GPS have a short text in view under each option, no "?"
  for (const t of ["settings", "gps"]) {
   const bad = await pg.evaluate(t => { const s = document.getElementById("t-" + t); return [s.querySelectorAll(".q, .why").length, t === "gps" ? 0 : [...s.querySelectorAll(".opt")].filter(o => o.offsetParent && !(o.querySelector("small") || {innerText: ""}).innerText.trim()).length]; }, t);
   if (bad[0] || bad[1]) fail.push(what + ": the " + t + " tab has " + bad[0] + " folded texts and " + bad[1] + " options without a text");
  }
  // the Guide button at the top opens the docs at the section of the tab in view
  for (const [t, h] of [["log", "messages"], ["settings", "settings"]]) {
   await pg.click('nav button[data-t="' + t + '"]');
   const u = await pg.getAttribute("#guide", "href");
   if (!u.endsWith("/AgOpenWeb-Fork-Doc/modules/steer-module-page/#" + h)) fail.push(what + ": the Guide button of the " + t + " tab goes to " + u);
  }
  // the long notes of the other tabs are behind a "?" on the card's title: closed, open, closed
  // (nothing on its CAN bus, so the tab has no button yet: the link in Settings opens it, and then the button stays)
  if (await pg.isVisible("#navCan")) fail.push(what + ": the CAN tab shows with nothing on the bus");
  await pg.click('#t-settings a[data-go="can"]'); await pg.waitForTimeout(1300);
  if (!(await pg.isVisible("#navCan")) || !(await pg.isVisible("#t-can"))) fail.push(what + ": the CAN tab's link in Settings does not open it");
  // a question of the CAN tab with no answer (the module restarting) must not stop the page: it goes on asking
  await pg.evaluate(() => { const f = window.fetch; let n = 0; window.fetch = (u, o) => /\/api\/can/.test(String(u)) && !n++ ? Promise.reject(new TypeError("Failed to fetch")) : f(u, o); });
  await pg.waitForTimeout(1500);
  const up = await pg.textContent("#up");
  await pg.waitForFunction(u => document.getElementById("up").textContent !== u, up, {timeout: 5000}).catch(() => fail.push(what + ": the page stops after a question of the CAN tab without an answer"));
  {
   const q = pg.locator("#t-can .card:has(.why) .q").first(), why = pg.locator("#t-can .card:has(.why) .why").first();
   if (await why.isVisible()) fail.push(what + ": the CAN tab's long note is not folded");
   await q.click();
   if (!(await why.isVisible())) fail.push(what + ": the «?» of the CAN tab shows no text");
   await q.click();
   if (await why.isVisible()) fail.push(what + ": the «?» of the CAN tab does not fold its text again");
  }
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(300);
  await pg.selectOption("select[name=role]", "1");
  await pg.click("#fs button[type=submit]");
  await expectSoon(pg, what, "#roleMsg", /^Implement saved: it takes effect when the module restarts\.$/);
  await pg.click("#roleRestart"); await pg.waitForTimeout(300);
  await pg.click('nav button[data-t="can"]');   // left on the CAN tab, which an implement's GPS does not have
  try { await pg.waitForFunction(() => document.body && document.body.classList.contains("impl"), null, {timeout: 15000}); }
  catch (e) { fail.push(what + ": the page does not know it is an implement's GPS after the restart"); }
  if (await pg.isVisible('nav button[data-t="can"]') || await pg.isVisible("#t-can")) fail.push(what + ": the CAN tab still shows");
  if (!(await pg.isVisible("#t-status"))) fail.push(what + ": the CAN tab was open and Status does not take its place");
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(300);
  await expect(pg, what, "#hdr", /192\.168\.5\.130$/);
  await expect(pg, what, "#ttl", /^Teensy · Implement$/);
  const tab = "Simulator · Teensy · Implement · " + await pg.evaluate(async () => (await (await fetch("/api/status")).json()).net.mdns);
  if (!/ · AiO-[0-9A-F]{4}$/.test(tab) || await pg.title() !== tab) fail.push(what + ": the tab's title should be «" + tab + "», not «" + await pg.title() + "»");
  {  // the band: inset along the top, 4 px, in the page's orange (--warn, as the browser resolves it)
   const band = await pg.evaluate(() => { const p = document.createElement("i"); p.style.color = "var(--warn)"; document.body.appendChild(p);
    const warn = getComputedStyle(p).color; p.remove(); return {shadow: getComputedStyle(document.querySelector("header")).boxShadow, warn}; });
   if (!/inset/.test(band.shadow) || !band.shadow.includes(band.warn) || !/\b0px 4px 0px\b/.test(band.shadow))
    fail.push(what + ": no orange band along the top of an implement's page (" + band.shadow + ", orange " + band.warn + ")");
  }
  c = await shown();
  for (const n of ["operating mode", "autosteer safety", "steering"]) if (has(c, n)) fail.push(what + ": the «" + n + "» card still shows in Settings");
  if (!has(c, "watchdog") || !(await pg.locator("input[name=wdtOn]").isVisible())) fail.push(what + ": the watchdog is not in Settings");
  if (await pg.locator("input[name=wasCheckOn]").isVisible()) fail.push(what + ": the WAS check still shows in Settings");
  await shot(pg, "teensy-implement-settings");
  // a save there leaves what is not shown as it was: it is not sent, even when the page holds another value for it
  // (a page open since before another one changed it)
  await pg.evaluate(() => { const f = document.getElementById("fs"); f.steerMaxKmh.value = "10"; f.wasCheckOn.checked = false; f.simMode.checked = true;
   f.querySelector("input[name=outputMode][value='1']").checked = true; f.epochWaitMs.value = "50"; });   // the last one is shown: with nothing of the page's own changed, nothing goes
  await asked(pg);
  await pg.click("#fs button[type=submit]");
  await expectSoon(pg, what, "#setMsg", /^Saved\.$/);
  if ((await asked(pg)).some(a => /WAS check|simulator mode/i.test(a))) fail.push(what + ": a save asked about a setting that is not shown");
  const kept = await pg.evaluate(() => { const f = document.getElementById("fs");
   return [f.steerMaxKmh.value, f.wasCheckOn.checked, f.simMode.checked, f.querySelector("input[name=outputMode]:checked").value].join(" "); });
  if (kept !== "25 true false 2") fail.push(what + ": a save changed settings that are not shown (maximum speed, WAS check, simulator, operating mode: " + kept + ")");
  // Restore defaults resets those too, and says so. Changed by another client first (the page does not send them), so the
  // defaults change them back: the Messages still say nothing of the WAS check, the simulator mode or the steering
  // That save must take, or the defaults have nothing to reset and the Messages check below proves nothing
  const hidden = () => pg.evaluate(async () => { const s = (await (await fetch("/api/settings")).json()).settings;
   return [s.steerMaxKmh, s.wasCheckOff, s.simMode].join(" "); });
  const other = await pg.evaluate(async () => (await fetch("/api/settings", {method: "POST",
   headers: {"Content-Type": "application/x-www-form-urlencoded"}, body: "steerMaxKmh=10&wasCheckOff=1&simMode=1"})).status);
  const changed = await hidden();
  if (other !== 200 || changed !== "10 1 1")
   fail.push(what + ": another client's save of the settings not shown did not take (answer " + other + "; maximum speed, WAS check off, simulator: " + changed + ")");
  await pg.click("#defaults");
  await expectSoon(pg, what, "#setMsg", /^Saved\.$/);
  // «Saved.» is still there from the save above, so the defaults' answer may not be in yet: ask again for up to 5 s
  let reset = await hidden();
  for (let i = 0; i < 50 && reset !== "25 0 0"; i++) { await pg.waitForTimeout(100); reset = await hidden(); }
  if (reset !== "25 0 0") fail.push(what + ": Restore defaults did not put the settings not shown back (maximum speed, WAS check off, simulator: " + reset + ")");
  await askedSays(pg, what, /steering settings, not shown on an implement's GPS, go back to their defaults too/);
  await pg.click('nav button[data-t="status"]'); await pg.waitForTimeout(1500);
  c = await shown();
  if (has(c, "steering")) fail.push(what + ": the Steering card still shows on Status");
  for (const n of ["gnss", "dual-antenna heading", "imu", "connections", "rtcm corrections"]) if (!has(c, n)) fail.push(what + ": the «" + n + "» card is gone from Status");
  await expect(pg, what, "#mode", /^\$PAOGI, one per fix$/);
  // the seed drill's two F9P antennas, on its handrail's top corners, 2.44 m apart
  await expectSoon(pg, what, "#dualBase", /^244\.1 cm · carrSoln/);
  // its WORK input: on the page's note, and at the end of each position (W1 closed to ground, W0 open), the two alike
  await expectSoon(pg, what, "#implNote", /WORK input \(AmpSeal pin 9\): (closed to ground, sent as W1|open, sent as W0) at the end of each position; changed \d+ times? since start-up\./);
  await expectSoon(pg, what, "#sent", /^\$PAOGI,.*,0,W[01]\*[0-9A-F]{2}$/);
  const wk = await pg.evaluate(() => [document.getElementById("implNote").textContent, document.getElementById("sent").textContent]);
  if (/sent as W1/.test(wk[0]) !== /,W1\*/.test(wk[1]))
   fail.push(what + ": the note and the sentence do not agree on the WORK input («" + wk[1] + "»)");
  if (await pg.locator("#modeSel").isVisible()) fail.push(what + ": the sentence choice still shows in Connections");
  if (!(await pg.locator("#alert.hidden").count())) fail.push(what + ": a warning shows: «" + (await pg.locator("#alert").innerText()) + "»");
  await shot(pg, "teensy-implement-status");
  // the tractor's radio base on the drill, as in the field on 23 Dec 2026
  await expectSoon(pg, what, "#rtcmT", /^Radio, via the tractor$/);
  await expect(pg, what, "#rtcmFrom", /^the tractor's module 192\.168\.5\.126$/);
  await inCards(pg, what + ", Status", {net: {rtcmKB: 252, rtcmBps: 518, rtcmOk: 2360, rtcmTypes: "1005 1074 1084 1094 1230"}});
  // the Messages say what an implement's GPS does with the program's hello, not which of the program's sentences it sends
  await expectSoon(pg, what, "#log", /Program: AgOpenWeb \(hello from 192\.168\.5\.10\), not answered: this module is an implement's GPS/, 12000);
  if (/Automatic mode: standard sentences|sent as \$GNTHS/.test((await pg.locator("#log").textContent()).split("Implement mode: no steering").pop()))
   fail.push(what + ": the Messages speak of the program's standard sentences");
  // ... and since that restart nothing about the steering it does not have, a Keya search or sending to the program's port
  const since = (await pg.locator("#log").textContent()).split("Start: restart by software").pop();
  const odd = since.match(/\[boot\] Steering:|\[boot\] WAS check|settings saved: output|WAS check (on|OFF), watchdog|No Keya heartbeat|steering in \/ out|sending to |by the program's hello|\[web\] (Steering:|WAS check|Simulator mode)/);
  if (odd) fail.push(what + ": the Messages of an implement's GPS speak of «" + odd[0] + "»");
  if (!/UDP ports 5120 positions out \(to 9990\)/.test(since) || !/link up, module IP 192\.168\.5\.130 .*, positions to UDP 9990/.test(since))
   fail.push(what + ": the Messages do not say its ports and its positions to UDP 9990");
  await pg.close();
 }
 // with the sprayer chosen, a module in the Implement role keeps the tractor's antenna spacing: the 2.44 m handrail is the seed drill's
 {
  const what = "Teensy page, Implement role, sprayer";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/teensy/?park=1&gps=dualf9p&impl=sprayer", what);
  await answerAsk(pg);
  await pg.waitForTimeout(2500);
  await pg.click('nav button[data-t="settings"]'); await pg.waitForTimeout(700);
  await pg.selectOption("select[name=role]", "1");
  await pg.click("#fs button[type=submit]");
  await expectSoon(pg, what, "#roleMsg", /^Implement saved: it takes effect when the module restarts\.$/);
  await pg.click("#roleRestart");
  try { await pg.waitForFunction(() => document.body && document.body.classList.contains("impl"), null, {timeout: 15000}); }
  catch (e) { fail.push(what + ": the page does not know it is an implement's GPS after the restart"); }
  await pg.click('nav button[data-t="status"]'); await pg.waitForTimeout(1500);
  await expectSoon(pg, what, "#dualBase", /^121\.4 cm · carrSoln/);
  await pg.close();
 }
}

// the modules' pages with the network lost, other modules on it, and an odd network name
async function modulePagesMore(browser, port) {
 // the seed drill's module with the network cable unplugged: sections closed, the program's request still outlined
 {
  const what = "Seed drill page, network lost";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/seeder/?wifi=lost", what);
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#sub", /not on the tractor network · program silent/);
  await expect(pg, what, "#link", /silent, sections closed/);
  await expect(pg, what, "#log", /network cable: no link/);
  await expect(pg, what, "#eth", /no link/);
  if ((await pg.locator("#secs span.on").count()) !== 0) fail.push(what + ": a section is open with the program silent");
  if ((await pg.locator("#secs span.req").count()) !== 19) fail.push(what + ": expected 19 sections asked for but closed");
  await shot(pg, "seeder-lost");
  await pg.close();
 }
 // the seed drill's module before the program ever talked (the cable not plugged in): the 19 sections set on the Settings
 // tab show, not the 16 of the program's pin config
 {
  const what = "Seed drill page, cable unplugged";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/seeder/?wifi=ap", what);
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#sub", /not on the tractor network · program silent/);
  if ((await pg.locator("#secs span").count()) !== 19) fail.push(what + ": expected the 19 sections set, with the program silent");
  if ((await pg.locator("#secs span.on, #secs span.req").count()) !== 0) fail.push(what + ": a section is open or asked for with the program silent");
  await expect(pg, what, "#detail", /^0 of 19 open/);
  await pg.close();
 }
 // the other modules on the tractor network (zPgnPeers.ino): none, then a second seed drill module left as it came (IP .123,
 // relay 1 = section 1): both warnings on the seed drill page, the IP one on the sprayer page, and the Module tab lists it
 for (const [mod, name, twice] of [["seeder", "Seed drill page", true], ["sprayer", "Sprayer page", false]]) {
  let what = name + ", no other module";
  let pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/" + mod + "/#module", what);
  await pg.waitForTimeout(5000);
  if (await pg.locator("#peerIp").isVisible() || await pg.locator("#peerTwice").isVisible()) fail.push(what + ": a warning about other modules shows");
  await expect(pg, what, "#peers", /^none heard$/);
  await pg.close();
  what = name + ", a second seed drill module at .123";
  pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/" + mod + "/?other=clash", what);
  await pg.waitForTimeout(5000);
  await expect(pg, what, "#peerIp", /^Seeder-91D0 has this module's IP too \(192\.168\.5\.123\)/);
  if (twice) await expect(pg, what, "#peerTwice", /^Sections 1-19 are also on Seeder-91D0/);
  else if (await pg.locator("#peerTwice").count()) fail.push(what + ": the sprayer page has a sections warning");
  // the text alone is not the warning: it must show on the tab the page opens on
  for (const sel of twice ? ["#peerIp", "#peerTwice"] : ["#peerIp"])
   if (!await pg.locator(sel).isVisible()) fail.push(what + ": " + sel + " has its text but is not shown");
  await expect(pg, what, "#peers", twice ? /^Seeder-91D0 \(seed drill, 192\.168\.5\.123, sections 1-19\)$/ : /^Seeder-91D0 \(seed drill, 192\.168\.5\.123\)$/);
  await expect(pg, what, "#log", /same IP 192\.168\.5\.123 as Seeder-91D0/);
  if (twice) await expect(pg, what, "#log", /sections 1-19: the relays of the other module Seeder-91D0 follow them too/);
  if (twice) await shot(pg, "seeder-other-modules");
  await pg.close();
 }
 // the sprayer's module that lost the tractor's Wi-Fi
 {
  const what = "Sprayer page, network lost";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/sprayer/?wifi=lost", what);
  await pg.waitForTimeout(2500);
  await expect(pg, what, "#sub", /not on the tractor network · program silent/);
  await expect(pg, what, "#log", /lost the tractor network 'Farm WiFi'/);
  if ((await pg.locator("#secs span.on").count()) !== 0) fail.push(what + ": a section is open with the program silent");
  await pg.close();
 }
 // a tractor network whose name holds markup (a network name may have < and > in it): the Module tab shows the name as
 // text and nothing in it runs. The pretend module's state is changed as a saved network would leave it
 for (const [mod, name] of [["sprayer", "Sprayer page"], ["seeder", "Seed drill page"]]) {
  const what = name + ", a network name with markup";
  const pg = await page(browser, "http://127.0.0.1:" + port + "/Boards/" + mod + "/", what);
  await pg.waitForTimeout(1500);
  const evil = '<img src=x onerror="window.__ran=1">';
  await pg.evaluate(([k, v]) => { const x = JSON.parse(sessionStorage.getItem(k)); x.staOn = true; x.sta = v; sessionStorage.setItem(k, JSON.stringify(x)); },
   ["aiosim." + mod, evil]);
  await pg.reload(); await pg.waitForTimeout(4000);
  await pg.click('nav button[data-t="module"]'); await pg.waitForTimeout(700);
  await expect(pg, what, "#sta", /^<img src=x onerror="window\.__ran=1">( \(not joined\))?$/);
  if (await pg.locator("#sta img").count()) fail.push(what + ": the network name became an element");
  if (await pg.evaluate(() => window.__ran)) fail.push(what + ": a script in the network name ran");
  await pg.close();
 }
}

(async () => {
 await new Promise(r => server.listen(0, "127.0.0.1", r));
 const port = server.address().port;
 if (shots) fs.mkdirSync(shots, {recursive: true});
 const browser = await chromium.launch();
 // the Teensy's pages and the modules' side by side: the check mostly waits, and one after the other took 9 of its 10 minutes
 await Promise.all([teensyPages(browser, port).then(() => teensyPagesMore(browser, port)),
  modulePages(browser, port).then(() => modulePagesMore(browser, port))]);
 await browser.close();
 server.close();
 clearTimeout(watchdog);
 if (fail.length) { console.log("FAILED:\n" + fail.join("\n")); process.exit(1); }
 console.log("Simulator pages OK");
})().catch(e => { console.log(e); process.exit(1); });
