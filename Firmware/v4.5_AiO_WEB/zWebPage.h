/* zWebPage.h - the module's web page (English).
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zWebPage.h
// The module's web page (served by zWeb.ino): one self-contained HTML file, no internet needed.
// Kept in flash (PROGMEM). In English (the Portuguese version and its language button are gone, 20 Oct 2026).
// Dark, or light when the device asks for it; the header button switches and this browser remembers it.
// Tabs: Status (GNSS, dual heading from the UM982 or a second F9P, IMU, steering with the Keya, the
// steering settings from the program, connections, RTCM corrections from the program and the radio,
// sentences sent, the XIAO; warnings at the top), Messages, Settings (with the GPS2 port and the
// simulator mode; the module's subnet is changed from the XIAO's WiFi page or by the program, not here), GPS (the
// receiver's model, zReceiver.ino; the u-blox F9P / X20P settings; the UM982 settings, read with
// (the AgOpenGPS settings of the F9P are AOGConfigOMatic's, those of the X20P X20P.txt, zRxConfig.h)
// CONFIG, MASK, UNILOGLIST and MODE and written one command at a time, then SAVECONFIG, with the
// console below; only the options that matter to AgOpenWeb / AgOpenGPS, and the KSXT; the other
// NMEA sentences / messages are only named when the receiver sends them; the receiver check, zRxCheck.ino:
// data at 460800, baud rate search, what the Teensy needs, the AgOpenGPS settings loaded) and Firmware (start reason, watchdog, a newer version on GitHub - renatorgr/Boards,
// folder Firmware - installed through the same update as a file, zOTA.ino; a chosen .hex shows its version
// and build date and time before it is sent; the module itself never
// goes to the internet), and a report for an analysis (every answer of the module in one .json file).
#ifndef ZWEBPAGE_H
#define ZWEBPAGE_H

const char WEB_PAGE[] PROGMEM = R"WEBPAGE(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark light">
<title>Teensy · connecting…</title>
<style>
/* dark (as before); light when the device asks for it, or chosen with the header button (data-theme) */
:root{color-scheme:dark;--bg:#121511;--card:#1b1f1a;--ink:#e7ebe3;--mute:#9aa395;--line:#2e352b;--ok:#66bb6a;--warn:#ffb74d;--bad:#ef5350;--acc:#8cc068;--accInk:#10140f;--soft:#232a21;--mono:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
:root[data-theme=light]{color-scheme:light;--bg:#f2f4ef;--card:#ffffff;--ink:#1c2318;--mute:#5f6b5a;--line:#d4dbcf;--ok:#2e7d32;--warn:#b45309;--bad:#c62828;--acc:#4c7d2a;--accInk:#ffffff;--soft:#e9eee5}
@media (prefers-color-scheme:light){:root:not([data-theme]){color-scheme:light;--bg:#f2f4ef;--card:#ffffff;--ink:#1c2318;--mute:#5f6b5a;--line:#d4dbcf;--ok:#2e7d32;--warn:#b45309;--bad:#c62828;--acc:#4c7d2a;--accInk:#ffffff;--soft:#e9eee5}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);accent-color:var(--acc);font:15px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
header{display:flex;align-items:center;gap:10px;padding:2px 16px;min-height:48px;background:var(--card);border-bottom:1px solid var(--line)}
#top{position:sticky;top:0;z-index:3}   /* header and tabs stay in view while the page scrolls (small windows, the program's web cards) */
header h1{font-size:16px;margin:0;font-weight:650;white-space:nowrap;min-width:0;overflow:hidden;text-overflow:ellipsis}
header .sub{color:var(--mute);font-size:13px;flex:1;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.dot{width:11px;height:11px;border-radius:50%;background:var(--bad);flex:none}
.dot.on{background:var(--ok)}
.dot.warn{background:var(--warn)}
/* light theme: a brighter orange than its text orange (#b45309), which a small dot shows almost as the red */
:root[data-theme=light] .dot.warn{background:#d97706}
@media (prefers-color-scheme:light){:root:not([data-theme]) .dot.warn{background:#d97706}}
nav{display:flex;gap:6px;padding:4px 12px;overflow-x:auto;background:var(--card);border-bottom:1px solid var(--line)}
nav button{border:1px solid var(--line);background:var(--card);color:var(--ink);border-radius:8px;min-height:44px;padding:7px 14px;font:inherit;font-size:14px;cursor:pointer;white-space:nowrap}
nav button.on{background:var(--acc);border-color:var(--acc);color:var(--accInk)}
nav button.new::after{content:"";display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--ok);margin-left:6px;vertical-align:middle}
nav button.on.new::after{background:var(--accInk)}
main{padding:14px 16px 40px;max-width:1100px;margin:0 auto}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(300px,100%),1fr));gap:12px}
.grid.fill{grid-template-columns:repeat(auto-fill,minmax(min(300px,100%),1fr))}
.span{grid-column:1/-1}
.ctbl{border-collapse:collapse;width:100%}.ctbl th,.ctbl td{text-align:left;padding:2px 10px 2px 0;white-space:nowrap;vertical-align:top}.ctbl th{font-weight:600}.ctbl .chg{color:var(--warn);font-weight:600}
.grid.gps>form{display:contents}
.grid.gps>form>.row,.grid.gps>form>p,.grid.gps>form>details{grid-column:1/-1;margin:0}
#fs .card{margin:0 0 12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px;min-width:0}
.card h2{font-size:12.5px;text-transform:uppercase;letter-spacing:.05em;color:var(--mute);margin:0 0 8px;font-weight:650}
dl{display:grid;grid-template-columns:auto 1fr;gap:3px 12px;margin:0}
dt{color:var(--mute)}
dd{margin:0;text-align:right;font-variant-numeric:tabular-nums;overflow-wrap:anywhere}
dd.nw{white-space:nowrap;overflow-wrap:normal}   /* short values only: a long one that cannot wrap pushes its whole column out of the card */
.big{font-size:22px;font-weight:650;font-variant-numeric:tabular-nums}
.pill{display:inline-block;padding:1px 9px;border-radius:999px;font-size:13px;font-weight:600;background:var(--soft)}
.ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}
.pill.ok{background:color-mix(in srgb,var(--ok) 16%,transparent)}
.pill.warn{background:color-mix(in srgb,var(--warn) 18%,transparent)}
.pill.bad{background:color-mix(in srgb,var(--bad) 16%,transparent)}
.mono{font-family:var(--mono);font-size:12.5px;white-space:pre-wrap;overflow-wrap:anywhere}
.note{color:var(--mute);font-size:13.5px;margin:6px 0 0}
#ck0 .note.bad,#ck1 .note.bad,.note.bad{color:var(--bad)}.note.warn{color:var(--warn)}.note.ok{color:var(--ok)}
.box{background:var(--soft);border-radius:8px;padding:8px 10px;margin-top:8px}
/* Machine tab sections: squares in the AgOpenWeb section colours (its SECTION_COLORS) */
.msecs{display:grid;grid-template-columns:repeat(var(--n,5),1fr);gap:4px;margin-top:8px}
.msecs span{height:34px;border-radius:5px;background:var(--soft);color:var(--mute);font-weight:700;display:flex;align-items:center;justify-content:center}
.msecs.old span{opacity:.4}
.s-off{background:rgba(242,51,51,.85)!important;color:#111!important}
.s-on{background:rgba(0,242,0,.85)!important;color:#111!important}
.s-goingon{background:rgba(255,165,0,.9)!important;color:#111!important}
.s-goingoff{background:rgba(0,222,222,.85)!important;color:#111!important}
.mleg{display:flex;flex-wrap:wrap;gap:4px 12px;margin-top:8px;font-size:12.5px;color:var(--mute)}
.mleg i{display:inline-block;width:11px;height:11px;border-radius:3px;margin-right:5px;vertical-align:-1px}
#log,#umOut{height:62vh;overflow:auto;background:var(--card);border:1px solid var(--line);border-radius:12px;padding:8px 10px}
#umOut{height:30vh}
#umOut:empty{height:6.5em}
.ll{display:flex;gap:10px;padding:2px 0;border-bottom:1px dashed var(--line)}
.ll .t{color:var(--mute);flex:none;font-variant-numeric:tabular-nums;width:86px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:8px 0}
button.act,label.act{border:0;background:var(--acc);color:var(--accInk);border-radius:8px;padding:9px 16px;font:inherit;font-weight:600;cursor:pointer}
button.sec,a.sec{border:1px solid var(--line);background:var(--card);color:var(--ink);border-radius:8px;padding:8px 14px;font:inherit;cursor:pointer}
a.sec{display:inline-block;text-decoration:none}
button.danger{border:1px solid var(--bad);background:transparent;color:var(--bad);border-radius:8px;padding:8px 14px;font:inherit;cursor:pointer}
button:disabled{opacity:.45;cursor:default}
.stale #t-status,.stale #t-machine{opacity:.45}
button.locked{opacity:.45;cursor:not-allowed}
input:disabled,select:disabled,textarea:disabled,label.opt:has(input:disabled){opacity:.5;cursor:default}
input[type=text]{font:inherit;font-family:var(--mono);padding:9px 10px;border:1px solid var(--line);border-radius:8px;background:var(--card);color:var(--ink);flex:1;min-width:180px}
.opt{display:flex;gap:10px;align-items:flex-start;padding:5px 0}
.opt input{margin-top:4px}
.opt>span:not(.pair){flex:1;min-width:0}
/* the long notes (.why) of the other tabs are folded behind a "?" on the card's title (whyInit); Settings and GPS keep theirs short and in view */
.q{position:relative;margin-left:4px;width:22px;height:22px;padding:0;border:1.5px solid var(--acc);border-radius:50%;background:none;color:var(--acc);font:700 13px/1 inherit;font-family:inherit;cursor:pointer;vertical-align:1px}
.q::after{content:"";position:absolute;inset:-11px}
.q[aria-expanded=true]{background:var(--acc);color:var(--accInk)}
.opt small{display:block;color:var(--mute)}
.opt small.warn{color:var(--warn)}
textarea{width:100%;box-sizing:border-box;font:inherit;padding:8px;border:1px solid var(--line);border-radius:8px;background:var(--card);color:var(--ink);resize:vertical;min-height:7em}
select{font:inherit;padding:6px 8px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--ink)}
input[type=number]{font:inherit;padding:6px 8px;border:1px solid var(--line);border-radius:8px;background:var(--card);color:var(--ink);width:6.2em;margin-top:0!important}
.pair{display:flex;gap:6px;align-items:center;white-space:nowrap}
.opt>select{max-width:58%}
details.card summary{cursor:pointer;color:var(--mute);font-size:13.5px}
.rpName{overflow-wrap:anywhere;text-align:right;max-width:58%}
progress{width:100%;height:14px}
.hidden{display:none!important}
/* implement mode (README "Implement mode"): the cards and options of steering and of the program's sentences are not shown */
.impl .noImpl{display:none!important}
.impl header{box-shadow:inset 0 4px 0 var(--warn)}   /* an implement's GPS: an orange band, so it is not taken for the tractor's module */
.onlyImpl{display:none}.impl .onlyImpl{display:inline}
.alert{background:color-mix(in srgb,var(--bad) 18%,transparent);border:1px solid var(--bad);border-radius:12px;padding:9px 12px;margin:0 0 12px;white-space:pre-line;font-weight:600}
.info{background:color-mix(in srgb,var(--acc) 16%,transparent);border:1px solid var(--acc);border-radius:12px;padding:9px 12px;margin:0 0 12px;font-weight:600}
a{color:var(--acc)}
.tbtn{margin-left:auto;flex:none;border:1px solid var(--line);background:var(--soft);color:var(--ink);border-radius:8px;min-width:44px;min-height:44px;padding:0;font:inherit;font-size:18px;font-weight:650;cursor:pointer}
.tbtn+.tbtn{margin-left:0}
a.tbtn{display:flex;align-items:center;padding:0 12px;font-size:14px;text-decoration:none}
@media (max-width:520px){header .sub{display:none}}
/* the page's own question box (ask / askText in the script): the browser's confirm() and prompt() show nothing inside an
   AgOpenWeb web card (its frame has no allow-modals), so the page never uses them; buttons 44 px high, as the cards ask */
.ask{position:fixed;inset:0;z-index:9;background:rgba(0,0,0,.55);display:flex;align-items:center;justify-content:center;padding:12px}
.ask[hidden],.ask [hidden]{display:none!important}
.askBox{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px;width:100%;max-width:440px;max-height:100%;overflow:auto;box-shadow:0 8px 30px rgba(0,0,0,.35)}
.askBox p{margin:0 0 12px;white-space:pre-line}
.askBox input{display:block;width:100%;font:inherit;padding:9px 10px;border:1px solid var(--line);border-radius:8px;background:var(--card);color:var(--ink);margin:0 0 12px}
/* the buttons stay in sight at the bottom of a box taller than the screen (a web card of 480 x 320): the rest scrolls under
   them, and the password field, when it has the focus, is scrolled above them */
.askBox{scroll-padding-bottom:76px}
.askBtns{display:flex;gap:10px;justify-content:flex-end;position:sticky;bottom:-16px;background:var(--card);padding:8px 0 16px;margin:-8px 0 -16px}
.askBtns button{min-height:44px;min-width:96px}
/* the question box's other parts (askShow): a title, rows of what is in a file, the verdict, a tick */
.askBox h3{margin:0 0 10px;font-size:17px}
.askBox dl{margin:0 0 10px}
.askBox p.verdict{font-weight:650}
.askBox label.opt{display:flex;gap:10px;align-items:center;margin:0 0 12px;padding:0;font-weight:600}
.askBox label.opt input{display:inline-block;width:22px;height:22px;margin:0}
#askPwL{display:block;color:var(--mute);font-size:13.5px;margin:0 0 3px}
/* the Firmware tab: a card for the firmware, one for the Teensy itself; Check now / See on GitHub in a line; Go back and
   Restart at the card's foot */
.fwgrid{grid-template-columns:repeat(auto-fit,minmax(min(400px,100%),1fr))}
label.sec{border:1px solid var(--line);background:var(--card);color:var(--ink);border-radius:8px;padding:8px 14px;font:inherit;cursor:pointer}
label.sec.off{opacity:.45;cursor:default}
label.locked{opacity:.45;cursor:not-allowed}
button.lnk{border:0;background:none;padding:0;font:inherit;color:var(--acc);text-decoration:underline;cursor:pointer}
p.chk{text-align:right;margin:4px 0 0}
.foot{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:12px 0 0;padding-top:10px;border-top:1px solid var(--line)}
</style>
</head>
<body>
<div id="top">
<header><span class="dot" id="dot" title="No answer from the module"></span><h1 id="ttl">Teensy · connecting…</h1><span class="sub" id="hdr"></span><a class="tbtn" id="guide" href="https://renatorgr.github.io/AgOpenWeb-Fork-Doc/modules/steer-module-page/" target="_blank" rel="noopener" title="What this tab does, with pictures (needs internet)">Guide</a><button class="tbtn" id="theme" type="button" title="Light / dark">☀</button></header>
<nav id="nav"><button data-t="status" class="on">Status</button><button data-t="log">Messages</button><button data-t="settings">Settings</button><button data-t="gps">GPS</button><button data-t="imu" id="navImu" class="hidden">IMU</button><button data-t="machine" id="navMach" class="hidden">Machine</button><button data-t="can" id="navCan" class="noImpl hidden">CAN</button><button data-t="firmware">Firmware</button></nav>
</div>
<main>

<section id="t-status">
<div id="alert" class="alert hidden"></div>
<div id="ghNote" class="info hidden"></div>
<div id="implNote" class="info hidden"></div>
<div id="stale" class="info hidden">This page is older than the firmware running now. Reload it: Ctrl+F5 on a computer; on a phone or in a web card, close the page and open it again.</div>
<div class="grid">
 <div class="card"><h2>GNSS</h2>
  <div class="big" id="fixName">–</div>
  <dl style="margin-top:6px">
   <dt>Satellites</dt><dd id="sats">–</dd><dt>HDOP</dt><dd id="hdop">–</dd>
   <dt>Correction age</dt><dd id="age">–</dd><dt>Speed</dt><dd id="kmh">–</dd>
   <dt>Latitude</dt><dd id="lat" class="nw">–</dd><dt>Longitude</dt><dd id="lon" class="nw">–</dd><dt>Altitude</dt><dd id="alt" class="nw">–</dd><dt>Checksum errors</dt><dd id="crc">–</dd><dt>Receiver</dt><dd id="rxModel">–</dd><dt id="rxTempT" class="hidden">Temperature</dt><dd id="rxTemp" class="hidden">–</dd>
   <dt id="g1SetT" class="hidden">Setup</dt><dd id="g1Set" class="hidden">–</dd>
  </dl>
  <p class="note hidden" id="g1Go">Receiver check and settings: <a href="#" data-go="gps">GPS tab</a></p></div>
 <div class="card noImpl"><h2>Steering</h2>
  <div class="big" id="was">–</div>
  <dl style="margin-top:6px"><dt>Requested angle</dt><dd id="setp">–</dd><dt>Distance to the line</dt><dd id="lineDist">–</dd><dt>PWM</dt><dd id="pwm">–</dd><dt>Loop</dt><dd id="loopHz">–</dd><dt>Autosteer</dt><dd id="active">–</dd>
   <dt>Switch</dt><dd id="sw">–</dd><dt>Speed (program)</dt><dd id="aogKmh">–</dd>
   <dt>WAS sensor</dt><dd id="wasV">–</dd><dt id="sensT">Pressure sensor</dt><dd id="sens">–</dd>
   <dt>Last turned off</dt><dd id="off">–</dd><dt>Message to the program</dt><dd id="hwMsg">–</dd>
   <dt>Keya motor (CAN)</dt><dd id="keya">–</dd><dt id="gpsWasT" class="hidden">Angle from the GPS</dt><dd id="gpsWas" class="hidden">–</dd><dt id="kzT" class="hidden">Wheel zero (no WAS)</dt><dd id="kz" class="hidden">–</dd></dl>
  <div class="row hidden" id="kzRow"><button class="sec" type="button" id="kzBtn">The wheels are straight now</button><span class="note" id="kzNote">A Keya without a WAS: sets its wheel zero at once (autosteer off). Or drive straight, forward, above 2.5 km/h for 5 m.</span></div>
  <details><summary class="note">Settings received from the program</summary>
  <dl><dt>Received</dt><dd id="scGot">–</dd><dt>Gain (Kp)</dt><dd id="scKp">–</dd><dt>Maximum PWM</dt><dd id="scHi">–</dd><dt>Minimum PWM</dt><dd id="scMin">–</dd>
   <dt>Low PWM</dt><dd id="scLow">–</dd><dt>Counts per degree</dt><dd id="scCounts">–</dd><dt>WAS offset</dt><dd id="scOff">–</dd><dt>Ackermann</dt><dd id="scAck">–</dd>
   <dt>WAS</dt><dd id="scWas">–</dd><dt>Motor</dt><dd id="scMotor">–</dd><dt>Relay active</dt><dd id="scRelay">–</dd><dt>Switch type</dt><dd id="scSw">–</dd>
   <dt>Sensor</dt><dd id="scSens">–</dd><dt>Kickout limit</dt><dd id="scKick">–</dd><dt>IMU axis (roll)</dt><dd id="scAxis">–</dd><dt>Wheelbase</dt><dd id="scWb">–</dd>
   <dt>Max wheel angle</dt><dd id="scMaxDeg">–</dd><dt>Min steer speed</dt><dd id="scMinKmh">–</dd><dt>Left / right</dt><dd id="scSide">–</dd></dl>
  <p class="note">Max wheel angle and min steer speed are the program's own limits (AgOpenWeb sends them), shown only: the firmware cuts beyond ±50° and uses the speeds of its Settings.</p>
  </details></div>
 <div class="card noImpl hidden" id="wimuCard"><h2>Wheel IMU<span id="wimuTest"> (test)</span></h2>
  <div class="big" id="wimuAng">–</div>
  <p id="wimuSteps" class="note" style="white-space:pre-line"></p>
  <dl><dt>State</dt><dd id="wimuState">–</dd><dt>WAS now</dt><dd id="wimuWas">–</dd><dt>Difference</dt><dd id="wimuDiff">–</dd></dl>
  <details><summary class="note">What it has learned, its signal</summary>
  <dl><dt>Angle from the GPS</dt><dd id="wimuRef">–</dd><dt>Zero</dt><dd id="wimuZero">–</dd><dt>Scale left / right</dt><dd id="wimuScale">–</dd>
   <dt>Drift per turn (left / right)</dt><dd id="wimuDrift">–</dd><dt id="wimuNodeT">Node (CAN)</dt><dd id="wimuNode">–</dd><dt>Its IMU</dt><dd id="wimuImu">–</dd></dl>
  <p class="note">Learned from the GPS while driving, again after every restart: the zero on straight stretches, each side's scale in gentle curves (4° to 15°), the drift after U-turns.</p></details>
  <p class="note" id="wimuUse"></p>
  <div class="row"><button class="sec" type="button" id="wimuCsv">Save the last 5 minutes (CSV)</button><span class="note" id="wimuCsvNote"></span></div></div>
 <div class="card hidden" id="dualCard"><h2>Dual-antenna heading</h2>
  <div class="big" id="dualHdg">–</div>
  <dl style="margin-top:6px"><dt>Status</dt><dd id="dualState">–</dd><dt>Source</dt><dd id="dualSrc">–</dd><dt>Quality (QF)</dt><dd id="qf">–</dd><dt>Antenna roll</dt><dd id="antRoll">–</dd><dt>Antenna distance</dt><dd id="dualBase">–</dd>
   <dt id="rckT" class="hidden">Roll check</dt><dd id="rck" class="hidden">–</dd>
   <dt id="f2T" class="hidden">Second F9P</dt><dd id="f2" class="hidden">–</dd><dt id="f2TempT" class="hidden">Its temperature</dt><dd id="f2Temp" class="hidden">–</dd><dt id="f2SetT" class="hidden">Setup</dt><dd id="f2Set" class="hidden">–</dd></dl>
  <div class="box mono" id="hprRaw">–</div>
  <div class="row hidden" id="rckRow"><button class="sec" type="button" id="rckRelearn">Learn the roll check again</button><span class="note" id="rckNote">Roll check: the IMU's roll against the antennas' roll, to see if the AiO box (the IMU) or an antenna has moved. Only a warning. Learn again after moving either on purpose.</span></div>
  <p class="note hidden" id="f2Go">Baud rate, check and AgOpenGPS settings: <a href="#" data-go="gps">GPS tab</a></p></div>
 <div class="card"><h2>IMU</h2>
  <div class="big" id="tmHdg">–</div>
  <dl style="margin-top:6px"><dt>Status</dt><dd id="tmState">–</dd><dt>Type</dt><dd id="imuType">–</dd><dt>Roll</dt><dd id="roll">–</dd><dt>Pitch</dt><dd id="pitch">–</dd>
   <dt>Raw yaw</dt><dd id="yaw">–</dd><dt>Alignment</dt><dd id="align">–</dd><dt>Yaw direction</dt><dd id="sign">–</dd>
   <dt id="tmTempT" class="hidden">Temperature</dt><dd id="tmTemp" class="hidden">–</dd>
   <dt id="tmQosT" class="hidden">Quality (QoS)</dt><dd id="tmQos" class="hidden">–</dd>
   <dt id="tmCalT" class="hidden">Gyro calibration</dt><dd id="tmCal" class="hidden">–</dd>
   <dt id="tmSetupT" class="hidden">Setup</dt><dd id="tmSetup" class="hidden">–</dd></dl>
  <p class="note hidden" id="tmGo">Calibration and settings: <a href="#" data-go="imu">IMU tab</a></p></div>
 <div class="card"><h2>Connections</h2>
  <dl><dt>Ethernet cable</dt><dd id="link" class="nw">–</dd><dt>Program</dt><dd id="aog" class="nw">–</dd><dt>Program IP</dt><dd id="aogIp">–</dd><dt>Name on the network</dt><dd id="mdns" class="nw">–</dd>
   <dt>Up for</dt><dd id="up">–</dd>
   <dt>Sentences</dt><dd id="mode" class="nw">–</dd><dt class="noImpl">Choice</dt><dd id="modeSel" class="noImpl">–</dd><dt>Heading sent</dt><dd id="cSrc">–</dd><dt class="noImpl">In AgOpenGPS</dt><dd id="aogSrc" class="noImpl">–</dd><dt>Epochs sent</dt><dd id="epochs">–</dd></dl>
  <p class="note"><span class="noImpl">Sent to the program:</span><span class="onlyImpl">Sent to UDP 9990:</span></p><div class="box mono" id="sent">–</div>
  <p class="note">The receiver sends (last 5 s):</p><div class="box mono" id="rx">–</div></div>
 <div class="card"><h2>RTCM corrections</h2>
  <dl><dt id="rtcmT">NTRIP (program)</dt><dd id="rtcm" class="nw">–</dd><dt>From</dt><dd id="rtcmFrom">–</dd><dt>Received</dt><dd id="rtcmKB" class="nw">–</dd><dt>RTCM messages</dt><dd id="rtcmMsg">–</dd><dt>Types</dt><dd id="rtcmTypes">–</dd>
   <dt>Radio (XBee)</dt><dd id="radio" class="nw">–</dd><dt class="rdRow hidden">Received</dt><dd id="radioKB" class="rdRow nw hidden">–</dd><dt class="rdRow hidden">RTCM messages</dt><dd id="radioMsg" class="rdRow hidden">–</dd><dt class="rdRow hidden">Types</dt><dd id="radioTypes" class="rdRow hidden">–</dd>
   <dt class="rdRow noImpl hidden">Shared on the network</dt><dd id="share" class="rdRow noImpl hidden">–</dd></dl>
  <p class="note why">Messages with errors: bytes lost or changed on the way (weak radio signal, wrong port speed).<span class="noImpl"> The radio's messages are also sent on the network (UDP 2233), for an implement's GPS on the same cable (a seed drill's module): not while NTRIP arrives too.</span></p></div>
 <div class="card hidden" id="xiaoCard"><h2>XIAO ESP32 (Serial2)</h2>
  <div class="big" id="xState">–</div>
  <dl style="margin-top:6px"><dt>Last hello</dt><dd id="xHello" class="nw">–</dd>
   <dt>Packets to the XIAO</dt><dd id="xTo">–</dd><dt>PGNs from the XIAO</dt><dd id="xFrom">–</dd><dt>Last PGN from the XIAO</dt><dd id="xLast">–</dd>
   <dt>Checksum errors</dt><dd id="xCrc">–</dd><dt>Lost</dt><dd id="xDrop">–</dd><dt>Received / sent</dt><dd id="xKB" class="nw">–</dd>
   <dt>WiFi bridge</dt><dd id="xBr">–</dd>
   <dt>XIAO version</dt><dd id="xProg">–</dd><dt>XIAO WiFi</dt><dd id="xAp">–</dd><dt>WiFi network</dt><dd id="xSta">–</dd><dt>IP on the WiFi network</dt><dd id="xIp">–</dd><dt>XIAO temperature</dt><dd id="xTemp">–</dd></dl>
  <p class="note hidden" id="xNote"></p>
  </div>
</div>
</section>

<section id="t-machine" class="hidden">
<div class="grid">
 <div class="card"><h2>Machine module</h2>
  <div class="big" id="mState">–</div>
  <dl style="margin-top:6px"><dt>IP</dt><dd id="mIp">–</dd><dt>Last packet</dt><dd id="mAgo" class="nw">–</dd>
   <dt>Packets</dt><dd id="mPkts">–</dd><dt>Checksum errors</dt><dd id="mBad">–</dd><dt>Last PGN</dt><dd id="mPgn">–</dd>
   <dt>Hello replies</dt><dd id="mHello">–</dd><dt>Sections from</dt><dd id="mSecFrom" class="nw">–</dd></dl>
  <p class="note hidden" id="mNoCrc" style="margin-top:8px">The hello replies come without a checksum, as the official Machine_UDP_v5 sends them: taken as they are, not counted as checksum errors.</p>
  <p class="note why" style="margin-top:8px">Sections: what the program asks for (PGN 254; above 16, PGN 229) and what the machine modules report open, in their PGN 237 (else PGN 160 or the hello reply); several modules together</p>
  <div class="msecs" id="mSec"></div>
  <div class="mleg"><span><i class="s-on"></i>open</span><span><i class="s-off"></i>closed</span><span><i class="s-goingon"></i>asked on, still closed</span><span><i class="s-goingoff"></i>asked off, still open</span></div>
  <p class="note why">What the machine module (the official AgOpenGPS Machine_UDP_v5, the AiO v26's machine part, the sprayer or seed drill module) sends to UDP 9999, as the Teensy hears it. Only to look at: nothing here changes the module or the steering.</p></div>
 <div class="card hidden" id="mSprayCard"><h2>Sprayer</h2>
  <div class="big" id="mBar">–</div>
  <dl style="margin-top:6px"><dt>Flow</dt><dd id="mFlow">–</dd><dt>Total since the module started</dt><dd id="mTotal">–</dd>
   <dt>Main switch</dt><dd id="mMain">–</dd><dt>Rate</dt><dd id="mRate">–</dd><dt>Alarms</dt><dd id="mAlarms">–</dd><dt>Last PGN 160 · 161</dt><dd id="mSprayAgo">–</dd></dl>
  <p class="note">Pressure, flow, total and main switch from its PGN 160; rate and alarms from its PGN 161 (ISOBUS process data, as AgOpenWeb reads them).</p></div>
</div>
</section>

<section id="t-can" class="hidden">
<div class="grid">
 <div class="card"><h2>Tractor's own steering</h2>
  <div class="big" id="canFind">–</div>
  <p class="note" id="trTip"></p>
  <dl id="trRows" class="hidden" style="margin-top:6px"><dt>Steering controller</dt><dd id="trCtl">–</dd><dt>Wheel angle</dt><dd id="trDeg">–</dd><dt>Tractor's steer button</dt><dd id="trBtn">–</dd><dt>Commands sent</dt><dd id="trSent">–</dd></dl>
  <p class="note why">A tractor sold ready for autosteer (Claas, Valtra, Massey Ferguson, McCormick, Case IH, New Holland, Fendt, JCB, Lindner, Cat MT) has its own steering controller on its CAN bus: it needs no WAS, no valve and no Keya. This tab names it when it hears one; choose its brand in Settings and the module steers it, as the AgOpenGPS CANBUS firmware does. In the program: Steer Switch on Button, Proportional Gain 15, Max Limit 254, Min To Move 5 to begin with. Its own button then engages autosteer, except a Fendt's, which is on another CAN bus: engage it on the program's screen.</p></div>
 <div class="card"><h2>CAN bus</h2>
  <div class="big" id="canState">–</div>
  <dl style="margin-top:6px"><dt>Speed</dt><dd>250 kbit/s (CAN3: AmpSeal 16 CAN H, 17 CAN L)</dd><dt>Frames</dt><dd id="canHz">–</dd><dt>Identifiers</dt><dd id="canIds">–</dd>
   <dt>Keya motor</dt><dd id="canKeya">–</dd><dt>Wheel IMU node</dt><dd id="canWimu">–</dd></dl>
  <p class="note why">This tab only listens. The module sends to a Keya, or to the tractor whose brand is chosen in Settings, and to nothing else. It is a node at 250 kbit/s: never connect it to a bus of another speed (a Fendt One's K-Bus runs at 500 kbit/s). The board needs its CAN chip (U17, with D5).</p></div>
 <div class="card span"><h2>CAN monitor</h2>
  <div class="row"><button class="sec" type="button" id="canPause">Pause</button><button class="sec" type="button" id="canClear">Clear</button><button class="sec" type="button" id="canCsv">Save the table (CSV)</button><input type="text" id="canFilter" placeholder="Filter: identifier or name"></div>
  <p class="note" id="canNote"></p>
  <div class="box mono" style="overflow-x:auto"><table class="ctbl" id="canTbl"><thead><tr><th>Identifier</th><th>What</th><th>Hz</th><th>Frames</th><th>Last bytes</th><th>Last</th></tr></thead><tbody></tbody></table></div>
  <p class="note why">Every identifier heard since start-up or Clear (up to 64), with its last bytes; the bytes that changed in the last second are marked. A 29-bit identifier is read as J1939: its PGN, the address it went to and the one that sent it.</p></div>
 <div class="card span"><h2>Tractor not on the list?</h2>
  <p class="note" style="margin-top:0">Only for a steer-ready tractor that is not in the list of brands, or whose steer button does nothing here.</p>
  <details id="crDet"><summary class="note">Record its CAN bus</summary>
  <p class="note">One button records every frame for under 2 minutes, says what to do at each step and saves one file: that file is what it takes to add the tractor.</p>
  <div class="row"><input type="text" id="crWho" maxlength="120" placeholder="Tractor: make, model, year, what steers it now"></div>
  <div class="big hidden" id="crStep" style="margin:10px 0"></div>
  <div class="row"><button class="act" type="button" id="crGo">Record</button><button class="sec hidden" type="button" id="crNext">Next step</button><button class="sec hidden" type="button" id="crStop">Stop and save</button></div>
  <p class="note" id="crNote"></p></details>
  <p class="note why">Set the tractor's brand to none first: then the module only listens. The file opens in SavvyCAN; from its version 243 on, the steps show there as markers and the tractor's description in the notes. A guidance system already on the tractor can stay connected and steer: its commands and the steering controller's answers are then in the file too, the best recording there is. Frames that were lost on the way are counted in the file. Keep people away from the wheels.</p></div>
</div>
</section>

<section id="t-log" class="hidden">
<div class="row"><button class="sec" id="logPause">Pause</button><button class="sec" id="logClear">Clear screen</button><span class="note">[status] messages from the firmware, only when something changes. The module keeps the last 60.</span></div>
<div id="log" class="mono"></div>
</section>

<section id="t-settings" class="hidden">
<p class="note warn hidden" data-locknote="b" style="margin:0 0 10px"></p>
<form id="fs">
<div class="card noImpl"><h2>Operating mode</h2>
 <label class="opt"><input type="radio" name="outputMode" value="2"><span>Automatic<small>Finds by itself which program is connected.</small></span></label>
 <label class="opt"><input type="radio" name="outputMode" value="0"><span>AgOpenWeb<small>Sends $GNGGA, $GNVTG, $GNTHS (antenna heading) and $INHPR (IMU).</small></span></label>
 <label class="opt"><input type="radio" name="outputMode" value="1"><span>AgOpenGPS<small>Sends $PAOGI (two antennas) or $PANDA (one antenna).</small></span></label>
 <label class="opt"><input type="checkbox" name="simMode" value="1"><span>Simulator<small class="warn">Only for tests with the program's simulator: the GPS is not sent to the program. Switch it off before going to the field.</small></span></label>
</div>
<div class="card hidden" id="dualSet"><h2>Dual-antenna heading (UM982 / dual F9P)</h2>
 <label class="opt"><input type="checkbox" name="hprAcceptFloat" value="1"><span>Accept a float heading (QF 5)<small>Off: only a fixed one (QF 4). UM982 only.</small></span></label>
 <div class="opt"><span>Longest wait for the heading<small>How long each position waits for its heading, in ms. Default 60.</small></span><select name="epochWaitMs"><option>20</option><option>30</option><option>40</option><option>50</option><option>60</option><option>70</option><option>80</option><option>100</option></select></div>
</div>
<div class="card"><h2>IMU (TM171, BNO085, LSM6DSK320X)</h2>
 <label class="opt"><input type="checkbox" name="tm171SwapRollPitch" value="1"><span>Swap roll and pitch<small>For an IMU turned 90° on the board. The "Use Y axis" of AgOpenGPS does the same.</small></span></label>
 <div class="opt"><span>Yaw direction<small>Automatic: learned in the first turns.</small></span><select name="tm171YawSign"><option value="0">automatic</option><option value="1">+1</option><option value="-1">−1</option></select></div>
</div>
<div class="card"><h2>GPS2 port (Serial2)</h2>
 <div class="opt"><span>On the GPS2 port: <b id="gps2Now">–</b><small>Automatic finds a XIAO or a second F9P. Off ignores the port.</small></span><select name="xiaoOff"><option value="0">automatic</option><option value="1">off</option></select></div>
 <details id="g2Help" class="hidden"><summary class="note">A XIAO is fitted and nothing is found?</summary>
  <p class="note">A new XIAO has to be programmed first, over USB-C: <a id="g2Files" href="#" target="_blank" rel="noopener">the files on GitHub</a>, and how, in the README there. Already programmed: check its power and the wires XIAO D6 → Teensy RX2, D7 ← TX2.</p></details>
</div>
<div class="card noImpl"><h2>Radio port (Serial3)</h2>
 <div class="opt"><span>Wired there<small>The correction radio in its socket (XBee), or a TM171 on the steered wheel with its TX on the Teensy's pin 15 (RX3) and the radio out of its socket. Never both.</small></span><select name="port3"><option value="0">correction radio</option><option value="1">wheel's TM171</option></select></div>
</div>
<div class="card"><h2><span class="noImpl">Autosteer safety</span><span class="onlyImpl">Watchdog</span></h2>
 <label class="opt noImpl"><input type="checkbox" name="wasCheckOn" value="1"><span>Check the WAS sensor<small>Autosteer switches off when the WAS signal is lost (broken wire, short, loose plug). Off only on a bench without a WAS.</small></span></label>
 <label class="opt"><input type="checkbox" name="wdtOn" value="1"><span>Watchdog<small>Restarts the Teensy if the firmware stops for 2 s<span class="noImpl">, with the steering output off</span>. Switching it off takes effect after a restart.</small></span></label>
</div>
<div class="card noImpl"><h2>Steering</h2>
 <div class="opt"><span>Wheel angle from<small>WAS: the sensor on the board's plug, or a Keya without one. Wheel IMU: an IMU on the steered wheel; after every start it needs a turn and 5 m straight.</small></span><select name="wasFrom"><option value="0">WAS</option><option value="1">Wheel IMU</option></select></div>
 <div class="opt"><span>Tractor's own steering<small>Only for a tractor sold ready for autosteer: the module steers it through its CAN bus, with no WAS, valve or Keya. The <a href="#" data-go="can">CAN tab</a> says which one it hears.</small></span><select name="tractorBrand"><option value="0">none</option><option value="1">Claas</option><option value="2">Valtra / Massey Ferguson / McCormick</option><option value="3">Case IH / New Holland</option><option value="4">Fendt</option><option value="5">JCB</option><option value="6">Lindner</option><option value="7">Cat MT (late)</option><option value="8">Cat MT (early)</option></select></div>
 <div class="opt"><span>Minimum speed<small>Below it the wheels are not turned. Default 0.2 km/h.</small></span><select name="steerMinKmhX10"><option value="1">0.1 km/h</option><option value="2">0.2 km/h</option><option value="3">0.3 km/h</option><option value="5">0.5 km/h</option><option value="10">1.0 km/h</option><option value="15">1.5 km/h</option><option value="20">2.0 km/h</option><option value="30">3.0 km/h</option></select></div>
 <div class="opt"><span>Maximum speed<small>Above it autosteer switches off. Default 25 km/h.</small></span><select name="steerMaxKmh"><option value="10">10 km/h</option><option value="15">15 km/h</option><option value="20">20 km/h</option><option value="25">25 km/h</option><option value="30">30 km/h</option><option value="35">35 km/h</option><option value="40">40 km/h</option></select></div>
 <div class="opt"><span>Soft start<small>When autosteer engages, the steering output rises over this time instead of jumping. Default off.</small></span><select name="softStartX10ms"><option value="0">off</option><option value="20">0.2 s</option><option value="30">0.3 s</option><option value="50">0.5 s</option><option value="75">0.75 s</option><option value="100">1 s</option></select></div>
 <div class="opt hidden" id="ksRow"><span>Keya: soft near the set point<small>For a Keya that shakes on the line: its Min To Move comes in little by little over this error. Default off. Set it to off before AgOpenWeb's steer wizard measures the wheels.</small></span><select name="keyaSoft"><option value="0">off</option><option value="1">0.5° (soft)</option><option value="2">1°</option><option value="3">2°</option><option value="4">3° (very soft)</option></select></div>
 <div class="opt"><span>Kickout delay<small>How long the pressure or the current must stay above its limit before autosteer switches off. Default 0.5 s.</small></span><select name="currentKickX10ms"><option value="0">0 (at once)</option><option value="25">0.25 s</option><option value="50">0.5 s</option><option value="100">1 s</option></select></div>
 <div class="opt"><span>Steering loop<small>How often the steering is corrected. Try 100 Hz only once the tractor steers well at 40 Hz (default).</small></span><select name="steerLoop100"><option value="0">40 Hz</option><option value="1">100 Hz</option></select></div>
</div>
<div class="card"><h2>Module role</h2>
 <div class="opt"><span>This module is on<small>Tractor: it steers and is the tractor's GPS. Implement: it only measures where the implement goes and never steers. Never choose Implement on the tractor's own module. Takes effect after a restart.</small></span><select name="role"><option value="0">Tractor</option><option value="1">Implement</option></select></div>
 <div class="row hidden" id="roleRow"><span class="note warn" id="roleMsg"></span><button class="sec" type="button" id="roleRestart">Restart now</button></div>
</div>
<div class="card"><h2>Board LEDs</h2>
 <div class="opt"><span>What the three LEDs mean<small id="ledHelp"></small></span><select name="ledMode"><option value="0">AiO 26</option><option value="1">Old (AiO v4)</option></select></div>
</div>
<div class="row"><button class="act" type="submit" data-lock="b">Save</button><button class="sec" type="button" id="defaults" data-lock="b">Restore defaults</button><span id="setMsg" class="note"></span></div>
<p class="note">Saved in the Teensy (EEPROM) and applied at once, without a restart.<span class="noImpl"> The steering settings still come from AgOpenWeb / AgOpenGPS.</span></p>
</form>
<div class="card" style="margin-top:12px"><h2>Notes about this installation</h2>
 <p class="note">Wiring, calibration values, what was changed and when. Kept in the Teensy through firmware updates, and put in the diagnostic report.</p>
 <textarea id="noteTxt" maxlength="1000" rows="6" spellcheck="false" disabled placeholder="e.g. WAS: 3-wire sensor, Single input, zero 2550. Pressure sensor 0-100 bar on A10, reads 25 at rest. TM171 on Serial5, TX5 wire fitted 23 Oct."></textarea>
 <div class="row"><button class="act" type="button" id="noteSave" data-lock="b" disabled>Save the notes</button><span id="noteMsg" class="note"></span></div>
</div>
</section>

<section id="t-gps" class="hidden">
<p class="note warn hidden" data-locknote="e" style="margin:0 0 10px"></p>
<div class="grid fill gps">
<div class="card"><h2>GPS receiver</h2>
 <div class="big" id="gModel">–</div>
 <dl style="margin-top:6px"><dt>Make</dt><dd id="gKind">–</dd><dt>Firmware</dt><dd id="gFw">–</dd><dt id="gProtT">Protocol</dt><dd id="gProt">–</dd><dt>Temperature</dt><dd id="gTemp">–</dd><dt id="gNmeaT" class="hidden">NMEA version</dt><dd id="gNmea" class="hidden">–</dd><dt>Identified</dt><dd id="gId">–</dd></dl>
 <p id="ck0FwNote" class="note bad hidden">Wrong firmware: AgOpenGPS uses HPG 1.13 (the AOGConfigOMatic settings are for it). Download it and install it on the F9P with AOGConfigOMatic («Flash firmware») or u-center: <a href="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/UBX113.bin" target="_blank" rel="noopener" referrerpolicy="no-referrer">UBX113.bin (HPG 1.13)</a> · <a href="https://github.com/lansalot/AOGConfigOMatic/releases" target="_blank" rel="noopener">AOGConfigOMatic</a>. Without opening the box: «Receiver firmware update over the network», below.</p>
 <div class="row"><button class="sec" type="button" id="gIdent" data-lock="b">Ask again</button><button class="sec hidden" type="button" id="gUbxOn" data-lock="b">Switch the UBX output on (u-blox)</button></div>
 <p class="note">What the receiver answers when the Teensy asks what it is.</p></div>
<div class="card" id="ck0"><h2>Receiver check</h2>
 <dl><dt>Data at 460800 baud</dt><dd id="ck0Data">–</dd><dt>Reaching the Teensy</dt><dd id="ck0Hz">–</dd><dt>What the Teensy needs</dt><dd id="ck0Need">–</dd><dt>AgOpenGPS settings</dt><dd id="ck0Ago">–</dd></dl>
 <p id="ck0Warn" class="note bad hidden"></p>
 <div id="ck0Vals" class="hidden"><p class="note">Values read</p><div id="ck0Bad" class="mono warn" style="margin-top:4px"></div>
  <details id="ck0Det"><summary class="note" id="ck0OkSum">–</summary><div id="ck0List" class="mono" style="margin-top:6px"></div></details></div>
 <details id="ck0Cmd" class="hidden"><summary class="note">AgOpenGPS commands (✓ already in the receiver)</summary><div id="ck0CmdList" class="mono" style="margin-top:6px"></div></details>
 <div class="row"><select id="ck0Um" class="hidden"><option value="d">UM982 with two antennas</option><option value="s">UM982 with one antenna</option></select></div>
 <p id="ck0UmNote" class="note hidden">One antenna: Status leaves the dual-antenna heading out. Kept in the Teensy's settings.</p>
 <div class="row"><button class="act hidden" type="button" id="ck0Baud" data-lock="e">Set to 460800 and save</button><button class="sec" type="button" id="ck0Check" data-lock="b">Compare with AOGConfigOMatic</button><button class="act hidden" type="button" id="ck0Load" data-lock="e">Load the AgOpenGPS settings</button></div>
 <!-- "Read all settings" (GET /api/rxdump, zRxCheck.ino: every setting of a u-blox receiver as a u-center file, the way X20P.txt was
      made) was taken off the page on 24 Oct 2026; the Teensy side stays. Its page code is in the git history before 7 Nov 2026. -->
 <p id="ck0Msg" class="note"></p>
 <p class="note" id="ck0Note">Baud rate checked at start-up (460800). Change only with autosteer off.</p></div>
<div class="card hidden" id="ck1"><h2>Second F9P check</h2>
 <dl><dt>Data at 460800 baud</dt><dd id="ck1Data">–</dd><dt>Reaching the Teensy</dt><dd id="ck1Hz">–</dd><dt>Receiver</dt><dd id="ck1Model">–</dd><dt>Firmware</dt><dd id="ck1Fw">–</dd><dt>Temperature</dt><dd id="ck1Temp">–</dd><dt>What the Teensy needs</dt><dd id="ck1Need">–</dd><dt>AgOpenGPS settings</dt><dd id="ck1Ago">–</dd></dl>
 <p id="ck1FwNote" class="note bad hidden">Wrong firmware: AgOpenGPS uses HPG 1.13 (the AOGConfigOMatic settings are for it). Download it and install it on the F9P with AOGConfigOMatic («Flash firmware») or u-center: <a href="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/UBX113.bin" target="_blank" rel="noopener" referrerpolicy="no-referrer">UBX113.bin (HPG 1.13)</a> · <a href="https://github.com/lansalot/AOGConfigOMatic/releases" target="_blank" rel="noopener">AOGConfigOMatic</a>. Without opening the box: «Receiver firmware update over the network», below.</p>
 <p id="ck1Warn" class="note bad hidden"></p>
 <div id="ck1Vals" class="hidden"><p class="note">Values read</p><div id="ck1Bad" class="mono warn" style="margin-top:4px"></div>
  <details id="ck1Det"><summary class="note" id="ck1OkSum">–</summary><div id="ck1List" class="mono" style="margin-top:6px"></div></details></div>
 <div class="row"><button class="act hidden" type="button" id="ck1Baud" data-lock="e">Set to 460800 and save</button><button class="sec" type="button" id="ck1Check" data-lock="b">Compare with AOGConfigOMatic</button><button class="act hidden" type="button" id="ck1Load" data-lock="e">Load the AgOpenGPS settings</button></div>
 <p id="ck1Msg" class="note"></p>
 <p class="note">The second F9P (GPS2 port) sends the RELPOSNED to the Teensy at 460800 baud. Its AgOpenGPS settings are those of DualRelPos.txt.</p></div>
<div class="card" id="rp"><h2>Receiver firmware update over the network</h2>
 <details id="rpDet"><summary class="note" id="rpSum">Checking the receiver's firmware…</summary>
 <p class="note">New firmware for a u-blox receiver from a PC on the tractor network, without opening the box. Tractor parked, autosteer off. While the bridge is on: no steering, no GPS to the program.</p>
 <dl><dt>State</dt><dd id="rpState">–</dd><dt>PC</dt><dd id="rpPc">–</dd><dt>Speed now</dt><dd id="rpBaud">–</dd><dt>Bytes</dt><dd id="rpBytes">–</dd><dt>Ends by itself</dt><dd id="rpLeft">–</dd></dl>
 <div class="opt"><span>Port<small>GPS: the receiver, or the first F9P of two. GPS2: the second F9P.</small></span><select id="rpPort"><option value="0">GPS</option><option value="1">GPS2</option></select></div>
 <div class="opt"><span>Speed for port 2218<small>460800 after the Teensy's settings, 38400 from the factory.</small></span><select id="rpSpeed"><option>9600</option><option>19200</option><option>38400</option><option>57600</option><option>115200</option><option>230400</option><option selected>460800</option><option>921600</option></select></div>
 <div class="row"><button class="act" type="button" id="rpStart" data-lock="m">Start the bridge</button><button class="sec hidden" type="button" id="rpStop">Stop (the Teensy restarts)</button></div>
 <p id="rpMsg" class="note"></p>
 <div id="rpCmdBox">
  <p class="note"><b>The update command</b> for u-blox's update program (ubxfwupdate.exe: one file, nothing to install), to paste in the Windows Command Prompt (cmd, not PowerShell) while the bridge is on, with no u-center connected.</p>
  <p class="note rpFor" data-rx="x20p">ZED-X20P: the newest HPG firmware from <a href="https://www.u-blox.com/en/product/zed-x20p-module" target="_blank" rel="noopener" referrerpolicy="no-referrer">u-blox's ZED-X20P page</a> (HPG 2.12 on 13 Dec 2026), saved in Downloads.</p>
  <p class="note rpFor" data-rx="f9p">ZED-F9P: HPG 1.13, the firmware AgOpenGPS's settings are made for, the same file for a single F9P and both of a pair: <a href="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/UBX113.bin" target="_blank" rel="noopener" referrerpolicy="no-referrer">UBX113.bin</a>. Port GPS: the single F9P or Dual Right; GPS2: Dual Left. One at a time, Stop in between.</p>
  <p class="note rpFor" data-rx="">Receiver not identified: give the file of its firmware.</p>
  <div class="opt"><span style="flex:1">Program<small id="rpExeWhere">–</small></span><b class="mono rpName" id="rpExeName">–</b></div>
  <div class="opt"><span style="flex:1">Firmware file<small id="rpFileWhere">–</small></span><b class="mono rpName" id="rpFileName">–</b></div>
  <div class="row"><a class="sec" id="rpGetExe" href="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/ubxfwupdate.exe" download referrerpolicy="no-referrer">Download ubxfwupdate.exe</a><a class="sec hidden" id="rpGet" href="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/UBX113.bin" download referrerpolicy="no-referrer">Download UBX113.bin</a></div>
  <details id="rpWhereDet"><summary class="note">Another folder or another file</summary>
   <div class="opt"><span>Program<small>Where ubxfwupdate.exe is: its folder or the whole path. Empty: Downloads.</small></span><input id="rpExe" type="text" spellcheck="false" autocomplete="off" placeholder="Downloads"></div>
   <div class="opt"><span>Firmware file<small>Its name in Downloads, or the whole path.</small></span><input id="rpFile" type="text" spellcheck="false" autocomplete="off" placeholder="firmware .bin"></div></details>
  <div class="row"><button class="act" type="button" id="rpBat">Download the update file (.bat)</button><button class="sec" type="button" id="rpCopy">Copy the command</button></div>
  <details id="rpCmdDet"><summary class="note">The whole command</summary><textarea id="rpCmd" class="mono" rows="5" readonly spellcheck="false"></textarea></details>
  <ol class="note">
   <li>The two files in Downloads: «Download ubxfwupdate.exe» (the browser may ask to keep it) and the firmware (F9P: «Download UBX113.bin»; X20P: from u-blox's page). Nothing to install or open: the command finds them there. A browser that saves in another folder: give it under «Another folder or another file» (the .bat works from the folder it is in).</li>
   <li>Start the bridge with the receiver's speed (460800 after the Teensy's settings, 38400 from the factory).</li>
   <li>«Download the update file (.bat)» and double-click it in Downloads: it fetches ubxfwupdate.exe and UBX113.bin if they are not there yet (an X20P's file: from u-blox's page), checks the bridge, runs the update and keeps its window open with the result (the first time Windows may say it protected the PC: «More info», «Run anyway»). Or «Copy the command» and paste it in the Command Prompt (right click). About 40 s for the X20P, then «Firmware Update SUCCESS».</li>
   <li>Stop. The receiver comes back with its factory settings: the Teensy finds it and loads the AgOpenGPS settings by itself. No receiver data on this tab a minute after Stop (an X20P stayed silent on 19 Dec 2026): cut the board's power for 10 s.</li>
   <li>If it fails: download the report (Firmware tab) before Stop. «Version poll failed» at once: the receiver sits in its loader after a failed try; cut the board's power for 10 s, then start again.</li>
  </ol></div>
 <p id="rpCmdUm" class="note hidden">The UM982 is a Unicore receiver: u-blox's update program does not update it.</p>
 <details><summary class="note">Other programs</summary><ol class="note">
  <li>u-center 2: Devices, add a device, «TCP connection», address <b class="rpIp">–</b>, port <b>2218</b>, to look at the receiver. Its own firmware update does not work here: it does not use the safe boot (-s 1) the update needs.</li>
  <li>Programs that need a COM port (u-center, AOGConfigOMatic): a program on the PC makes one over the network with RFC 2217 to <b class="rpIp">–</b>, port <b>2217</b>; the speed changes then reach the receiver. Not tried for an update yet.</li>
 </ol></details></details></div>
<form id="fu" class="hidden">
<div class="card"><h2>Position</h2>
 <div class="opt"><span>Rate<small>AgOpenGPS and AgOpenWeb use 10 Hz.</small></span><select name="rate"><option value="1000">1 Hz</option><option value="500">2 Hz</option><option value="200">5 Hz</option><option value="125">8 Hz</option><option value="100">10 Hz</option><option value="50">20 Hz</option></select></div>
 <div class="opt"><span>Dynamic model<small>The movement the receiver expects.</small></span><select name="dyn"><option value="0">portable</option><option value="2">stationary</option><option value="3">pedestrian</option><option value="4">automotive</option><option value="5">sea</option><option value="6">airborne &lt;1 g</option><option value="7">airborne &lt;2 g</option><option value="8">airborne &lt;4 g</option><option value="9">wrist</option><option value="10">bike</option><option value="11">lawn mower</option><option value="12">e-scooter</option></select></div>
 <label class="opt"><input type="checkbox" name="hp" value="1"><span>High-precision NMEA<small>More decimals in the latitude, longitude and altitude.</small></span></label>
</div>
<div class="card"><h2>UART1 (wired to the Teensy)</h2>
 <label class="opt"><input type="checkbox" name="gga" value="1"><span>GGA<small>Position. The Teensy needs it.</small></span></label>
 <label class="opt"><input type="checkbox" name="vtg" value="1"><span>VTG<small>Speed and course. The Teensy needs it.</small></span></label>
 <label class="opt"><input type="checkbox" name="inRtcm" value="1"><span>Take RTCM3 corrections<small>From NTRIP and the radio, through the Teensy. Off: no RTK.</small></span></label>
 <p class="note">The Teensy only uses the GGA and the VTG.</p>
 <p id="uOther" class="note warn hidden"></p>
</div>
<div class="card"><h2>Constellations</h2>
 <label class="opt"><input type="checkbox" name="gps" value="1"><span>GPS</span></label>
 <label class="opt"><input type="checkbox" name="glo" value="1"><span>GLONASS</span></label>
 <label class="opt"><input type="checkbox" name="gal" value="1"><span>Galileo</span></label>
 <label class="opt"><input type="checkbox" name="bds" value="1"><span>BeiDou</span></label>
 <label class="opt"><input type="checkbox" name="qzss" value="1"><span>QZSS</span></label>
 <label class="opt"><input type="checkbox" name="sbas" value="1"><span>SBAS</span></label>
 <p class="note">Changing the constellations restarts the receiver's GNSS: RTK is lost for a few seconds.</p>
</div>
<div class="row"><button class="sec" type="button" id="uRead" data-lock="b">Read from the receiver</button><button class="act" type="submit" id="uWrite" data-lock="e">Write to the receiver</button><span id="uMsg" class="note"></span></div>
<p class="note">Reads what the receiver is using. Writes only what changed, to the receiver's RAM, BBR and flash (kept after a power off). Only with autosteer off.</p>
</form>
<form id="fm" class="hidden" novalidate>
<div class="card"><h2>Position (UM982)</h2>
 <div class="opt"><span>Rate of the GGA, VTG and HPR<small>AgOpenGPS and AgOpenWeb use 10 Hz. The three always go together.</small></span><select name="rate"><option value="">–</option><option value="1000">1 Hz</option><option value="500">2 Hz</option><option value="200">5 Hz</option><option value="100">10 Hz</option><option value="50">20 Hz</option></select></div>
 <p id="mRateWarn" class="note warn hidden">The VTG or the HPR does not come at the GGA's rate: writing sets them right.</p>
 <div class="opt"><span>Working mode<small>Unicore gives survey for precision agriculture.</small></span><select name="mode"><option value="">–</option><option value="0">UAV (default)</option><option value="1">automotive</option><option value="2">survey</option><option value="3">survey, lawn mower</option></select></div>
 <div class="opt"><span>Longest age of the RTK corrections<small>With no corrections for longer, the receiver leaves RTK. UM982 default: 600 s.</small></span><select name="rtkTo"><option value="">–</option><option value="10">10 s</option><option value="30">30 s</option><option value="60">60 s</option><option value="120">120 s</option><option value="300">300 s</option><option value="600">600 s</option></select></div>
 <div class="opt"><span>SBAS<small>Corrections by satellite (EGNOS in Europe), useful only without RTK.</small></span><select name="sbas"><option value="">–</option><option value="0">off</option><option value="1">automatic</option><option value="2">EGNOS</option></select></div>
</div>
<div class="card" id="mHd"><h2>Dual-antenna heading</h2>
 <div class="opt"><span>Heading mode<small>Default: fixed length.</small></span><select name="hdMode"><option value="">–</option><option value="0">fixed length</option><option value="1">variable length</option><option value="2">static antennas</option><option value="3">low dynamics</option><option value="4">tractor</option></select></div>
 <div class="opt"><span>Distance between the antennas<small>In cm, and its tolerance. Empty: automatic. Wrong: no heading.</small></span><span class="pair"><input type="number" name="hdLen" min="10" max="20000" step="1" placeholder="auto" style="width:5.2em"><span>±</span><input type="number" name="hdTol" min="1" max="1000" step="1" placeholder="3" style="width:3.9em"><span>cm</span></span></div>
 <div class="opt"><span>Heading correction<small>In degrees. Use this or AgOpenWeb's DualHeadingOffset, not both.</small></span><input type="number" name="hdOff" min="-180" max="180" step="0.01"></div>
 <div class="opt"><span>Pitch correction<small>In degrees.</small></span><input type="number" name="ptOff" min="-90" max="90" step="0.01"></div>
</div>
<div class="card"><h2>Constellations (UM982)</h2>
 <label class="opt"><input type="checkbox" name="gps" value="1"><span>GPS</span></label>
 <label class="opt"><input type="checkbox" name="glo" value="1"><span>GLONASS</span></label>
 <label class="opt"><input type="checkbox" name="gal" value="1"><span>Galileo</span></label>
 <label class="opt"><input type="checkbox" name="bds" value="1"><span>BeiDou</span></label>
 <label class="opt"><input type="checkbox" name="qzss" value="1"><span>QZSS</span></label>
 <p class="note">MASK / UNMASK. Changing the constellations can lose RTK for a few seconds.</p>
</div>
<div class="card"><h2>Messages to the Teensy (<span id="mPortName">–</span>)</h2>
 <label class="opt"><input type="checkbox" name="ksxt" value="1"><span>KSXT<small>KSXT 0.1 (10 Hz) on the Teensy's port. The GGA, VTG and HPR the Teensy needs are in the receiver check.</small></span></label>
 <p id="mKsxtWarn" class="note warn hidden"></p>
 <p id="mMsgOther" class="note warn hidden"></p>
</div>
<div class="row"><button class="sec" type="button" id="mRead" data-lock="b">Read from the receiver</button><button class="act" type="submit" id="mWrite" data-lock="e">Write to the receiver</button><span id="mMsg" class="note"></span></div>
<p class="note">Reads with CONFIG, MASK, UNILOGLIST and MODE. Writes only what changed, one command at a time, then SAVECONFIG (kept after a power off). «–»: the receiver did not give the value. Only with autosteer off.</p>
</form>
</div>
<div id="gUm" class="hidden">
<div class="card" style="margin-top:12px">
 <h2>Command for the UM982</h2>
 <div class="row"><input type="text" id="umCmd" placeholder="e.g. UNILOGLIST" autocomplete="off" autocapitalize="characters" spellcheck="false"><button class="act" id="umSend" data-lock="b">Send</button></div>
 <div class="row"><span class="note">Fill in:</span><button class="sec" data-c="CONFIG">CONFIG</button><button class="sec" data-c="UNILOGLIST">UNILOGLIST</button><button class="sec" data-c="SAVECONFIG">SAVECONFIG</button></div>
 <p class="note"><b>CONFIG</b> shows the configuration, <b>UNILOGLIST</b> the active messages. A change is kept only after <b>SAVECONFIG</b>. Careful with FRESET and with the port speed: the Teensy can stop hearing the receiver.</p>
</div>
<p class="note" style="margin-top:12px">UM982 replies (for 5 s after each command):</p>
<div id="umOut" class="mono"></div>
</div>
</section>

<section id="t-imu" class="hidden">
<p class="note warn hidden" data-locknote="m" style="margin:0 0 10px"></p>
<div class="grid">
 <div class="card"><h2>IMU</h2>
  <dl><dt>Type</dt><dd id="imuType2">–</dd><dt>Status</dt><dd id="tmState2">–</dd></dl>
  <p class="note hidden" id="imuNone">–</p>
  <p class="note hidden" id="imuWire">Everything on this tab sends commands to the TM171, so it needs one wire from Teensy pin 20 (TX5) to the TM171 RX pin. The board only wires the other direction.</p></div>
 <div class="card hidden" id="tmCalCard"><h2>TM171 calibration</h2>
  <dl><dt>Quality (QoS)</dt><dd id="tmQos2">–</dd><dt>Gyro calibration</dt><dd id="tmCal2">–</dd></dl>
  <p class="note why">Quality (QoS) is the TM171's own figure, 0 to 5, higher is better. If it stays at 3 or lower with the tractor parked for a few minutes, run Calibrate gyro and see if it rises.</p>
  <div class="row hidden" id="tmCalRow"><button class="sec" type="button" id="tmCalBtn" data-lock="m">Calibrate gyro</button><span class="note">Takes 20 s. Park the tractor and switch autosteer off; the engine can stay running. The result is kept until the TM171 is powered off.</span></div>
  <div class="row hidden" id="tmInstRow"><button class="sec" type="button" id="tmInstBtn" data-lock="m">New install calibration</button><span class="note">Stored in the TM171's flash. Run it once after installing the TM171, or after a large temperature change: about 20 s, tractor parked, autosteer off, power on throughout. Then switch the whole module off and on (the TM171 has no switch of its own).</span></div>
 </div>
 <div class="card hidden" id="tmSetCard"><h2>TM171 setup</h2>
  <dl><dt>Setup</dt><dd id="tmSetup2">–</dd></dl>
  <div class="row hidden" id="tmFixRow"><button class="act" type="button" id="tmFixBtn" data-lock="e">Fix TM171 setup</button><span class="note" id="tmFixNote">–</span></div>
  <details id="tmSetDet"><summary class="note" id="tmSetSum">TM171 settings</summary>
   <div style="margin-top:8px">
   <label class="opt"><input type="checkbox" id="tsMag"><span>Enable magnetometer<small>Leave off: the heading is aligned to the GPS instead.</small></span></label>
   <label class="opt"><input type="checkbox" id="tsGyroErr"><span>GyroErrFilter<small>Accelerometer gain: <input type="number" id="tsAcc" min="0.01" max="20" step="0.01"> (the dial next to GyroErrFilter in ImuAssistant; 3.50 recommended)</small></span></label>
   <label class="opt"><input type="checkbox" id="tsSelfAdapt"><span>Self-Adapt Filter<small>Magnetometer gain: <input type="number" id="tsMagG" min="0.01" max="20" step="0.01"> (the dial next to Self-Adapt; 1.00 recommended)</small></span></label>
   <label class="opt"><input type="checkbox" id="tsStatus"><span>Status output<small>Temperature and signal quality (QoS). Roll-pitch-yaw and UART output are always left on.</small></span></label>
   <div class="row"><span>Boot mode</span><select id="tsBoot"><option value="0">Auto</option><option value="1">Static</option><option value="2">Dynamic</option></select><span class="note">Applies after the module is switched off and on; requires "Save to flash".</span></div>
   <div class="row"><span>Output data rate</span><select id="tsRate"><option value="100">100 Hz</option><option value="50">50 Hz</option><option value="25">25 Hz</option></select><span class="note">25 Hz is the recommended set-up (from the AgOpenGPS forum), 100 Hz what the AiO v6 firmware uses: this firmware takes the newest sample at each GPS fix, so a higher rate only makes that sample fresher. Currently measured: <span id="tsRateNow">–</span>. The TM171's inhibit time (the shortest gap between two packets) is left as read: <span id="tsInhibit">–</span>.</span></div>
   <label class="opt"><input type="checkbox" id="tsSave" checked><span>Save to flash<small>If unchecked, the settings are lost when the TM171 is powered off.</small></span></label>
   <div class="row"><button class="sec" type="button" id="tsRead" data-lock="b">Read from TM171</button><button class="sec" type="button" id="tsAog">Recommended settings</button><button class="act" type="button" id="tsWrite" data-lock="e">Write to TM171</button></div>
   <p class="note" id="tsMsg">–</p>
   <p class="note">Settings are read from the TM171 at start-up (requires the TX5 wire). UART baud rate: <span id="tsBaud">–</span>. The baud rate is only changed by "Fix TM171 setup".</p>
   </div></details>
 </div>
 <div class="card hidden" id="sdCard"><h2>Start direction test</h2>
  <dl><dt>Test</dt><dd id="sdSt">–</dd><dt>IMU data</dt><dd id="sdData">–</dd><dt>Starts measured</dt><dd id="sdN">–</dd><dt>Against the antennas</dt><dd id="sdCmp">–</dd><dt>Last start</dt><dd id="sdLast">–</dd></dl>
  <div class="row"><button class="sec" type="button" id="sdBtn" data-lock="b">Switch on</button><span class="note" id="sdMsg"></span></div>
  <p class="note why">With one antenna the program takes the first metres after it starts as forward: a tractor that backs out of the shed first is turned round on the map. This test feels with the IMU's accelerometer which way the tractor speeds up at each start from standstill (3 s still, then drive off), and with two antennas compares it with their answer. It only measures: nothing goes to the program. A TM171 needs its raw data output, switched on here for the session only (never saved; the TX5 wire is needed). Off by definition.</p>
 </div>
</div>
</section>

<section id="t-firmware" class="hidden">
<p class="note warn hidden" data-locknote="m" style="margin:0 0 10px"></p>
<div class="grid fwgrid">
<div class="card"><h2>Teensy firmware</h2>
 <dl><dt>Installed</dt><dd id="fw">–</dd><dt>On GitHub</dt><dd id="ghVer">–</dd><dt>Previous</dt><dd id="prevFw">–</dd></dl>
 <p class="note chk"><span id="ghAt"></span><button type="button" class="lnk" id="ghCheck">Check now</button> · <a id="ghLink" href="https://github.com/renatorgr/Boards/tree/main/Firmware" target="_blank" rel="noopener">See on GitHub</a></p>
 <div class="row"><button class="act" id="ghInstall" data-lock="m" disabled>Install from GitHub</button><label class="sec" id="fileBtn" data-lock="m">Install from a file…<input type="file" id="hexFile" accept=".hex" class="hidden"></label></div>
 <progress id="prog" max="100" value="0" class="hidden"></progress>
 <p id="fwMsg" class="note"></p>
 <p class="note">Only with autosteer off and the tractor stopped. In the last seconds <b>do not switch the power off</b>.</p>
 <p class="note why">On a bench: simulator mode or no WAS. The file is checked before it replaces the firmware; if anything fails, the current one keeps running. The settings are kept. Install from GitHub needs internet on this device (tablet, phone, PC): the Teensy gets the file from it. Going back needs no file or internet (also from the XIAO page).</p>
 <div class="foot"><button class="sec" id="revert" data-lock="m" disabled>Go back to the previous firmware</button></div></div>
<div class="card"><h2>This Teensy</h2>
 <dl><dt>Board</dt><dd id="target">–</dd><dt>Size</dt><dd id="fwSize">–</dd><dt>Processor</dt><dd id="cpu">–</dd><dt>Last start</dt><dd id="bootWhy">–</dd><dt>Watchdog</dt><dd id="wdt">–</dd></dl>
 <div class="foot"><button class="danger" id="reboot">Restart Teensy</button></div></div>
<div class="card"><h2>Report for an analysis</h2>
 <p class="note why">Puts the status, the messages, the settings, the GPS receiver and the Teensy's inner workings in one file, to send when something goes wrong. The file is downloaded by this browser.</p>
 <div class="row"><button class="sec" type="button" id="dumpBtn">Download the report</button><span id="dumpMsg" class="note"></span></div>
</div>
</div>
</section>
<p class="note" style="margin:14px 0 0">What everything on this page does, with pictures: <a href="https://renatorgr.github.io/AgOpenWeb-Fork-Doc/modules/steer-module-page/" target="_blank" rel="noopener">the guide</a> (needs internet).</p>
</main>
<div id="ask" class="ask" hidden><div class="askBox" id="askBox" role="dialog" aria-modal="true" aria-labelledby="askText"><h3 id="askTitle" hidden></h3><dl id="askRows" hidden></dl><p id="askVerdict" class="verdict" hidden></p><p id="askText"></p><label id="askForce" class="opt" hidden><input type="checkbox" id="askForceIn"><span id="askForceT"></span></label><label id="askPwL" for="askIn" hidden></label><input id="askIn" type="password" autocomplete="current-password" hidden><div class="askBtns"><button type="button" class="sec" id="askNo">Cancel</button><button type="button" class="act" id="askYes">OK</button></div></div></div>
<script>
"use strict";
const $=id=>document.getElementById(id);
const TITLE_PRE=document.title.slice(0,Math.max(0,document.title.indexOf("Teensy")));   /* what the served title has before "Teensy" (the simulator's "Simulator · "), kept in the tab */
// ---- the page's own question box, instead of the browser's confirm() and prompt(): inside an AgOpenWeb web card the frame has
// no allow-modals, so those return false / null without showing anything (AgOpenWeb Docs/ADD_ON_CARDS.md). ask(text) answers
// true for OK and false for Cancel; askText(text) the text typed, or null for Cancel. A new question closes the one still open.
// askShow(o) is both, with more: o.text the question; o.input the password field (o.pw fills it, o.pwLabel goes above it);
// o.title, o.rows [[name, value]] and o.verdict [text, class] (what is in a file, compared with what runs now); o.force a tick
// that OK waits for; o.okText (null: no OK button) and o.noText the buttons' words. Answers true for OK, false otherwise.
let askDone=null;
function askShow(o){
 if(askDone)askEnd(false);
 const t=$("askTitle"),r=$("askRows"),v=$("askVerdict"),x=$("askText"),l=$("askPwL"),i=$("askIn"),y=$("askYes");
 t.textContent=o.title||"";t.hidden=!o.title;
 r.replaceChildren();for(const [k,w] of o.rows||[]){const a=document.createElement("dt"),b=document.createElement("dd");a.textContent=k;b.textContent=w;r.append(a,b);}r.hidden=!r.firstChild;
 v.hidden=!o.verdict;v.textContent=o.verdict?o.verdict[0]:"";v.className="verdict "+(o.verdict&&o.verdict[1]||"");
 x.textContent=o.text||"";x.hidden=!o.text;
 $("askForce").hidden=!o.force;$("askForceT").textContent=o.force||"";$("askForceIn").checked=false;
 l.textContent=o.pwLabel||"";l.hidden=!(o.input&&o.pwLabel);
 i.hidden=!o.input;i.value=o.pw||"";
 y.textContent=o.okText||"OK";y.hidden=o.okText===null;y.disabled=!!o.force;$("askNo").textContent=o.noText||"Cancel";
 $("askBox").setAttribute("aria-labelledby",o.title?"askTitle":"askText");$("ask").hidden=false;
 (o.input&&!i.value?i:y.hidden||y.disabled?$("askNo"):y).focus();
 return new Promise(res=>{askDone=res;});}
function askEnd(v){const r=askDone;askDone=null;$("ask").hidden=true;if(r)r(v);}
const ask=text=>askShow({text});
const askText=text=>askShow({text,input:true}).then(ok=>ok?$("askIn").value:null);
$("askForceIn").addEventListener("change",()=>{$("askYes").disabled=!$("askForceIn").checked;});
// OK with the password field empty goes back to the field
$("askYes").addEventListener("click",()=>{const i=$("askIn");if(!i.hidden&&!i.value){i.focus();return;}askEnd(true);});$("askNo").addEventListener("click",()=>askEnd(false));
$("ask").addEventListener("click",e=>{if(e.target===$("ask"))askEnd(false);});
// Enter is OK (on the OK button, or in the field once something is typed and OK is offered); a held Enter answers
// nothing, so the key press that opened the question cannot also answer it
$("ask").addEventListener("keydown",e=>{if(e.key==="Escape")askEnd(false);
 else if(e.key==="Enter"){if(e.repeat){e.preventDefault();return;}
  if(e.target===$("askIn")){e.preventDefault();if($("askIn").value&&!e.isComposing&&!$("askYes").disabled&&!$("askYes").hidden)askEnd(true);}}});
const PAGE_BUILT=")WEBPAGE" __DATE__ " " __TIME__ R"WEBPAGE(";
let lastS=null,lastSet=null,tab="status",online=false,logAfter=0,logPaused=false,umAfter=0,umUntil=0,lastUp=0,upBefore=0,waitingBoot=false,busy=false;
const fmt=(v,d,u)=>(v===null||v===undefined||Number.isNaN(v))?"–":Number(v).toFixed(d)+(u||"");
// The kickout sensor (pressure, current, a Keya's own current) and its trip point go 0-255 between the program
// and the module; AgOpenWeb / AgOpenGPS show them in % (the trip point x 2.55 = the byte), so the page does too.
const pct255=v=>fmt(v===null||v===undefined?v:v*100/255,0," %");
// A Keya is its own current sensor: 0-255 is 0-8 A (amps x 32, KEYA_AMPS_X in Autosteer.ino), so the page adds the amps
const amps255=v=>fmt(v===null||v===undefined?v:v/32,1," A");
// PGN 254 byte 10, the lightbar byte: 127 on the line, 2 cm per step (under 127 = left of it), 255 no line
const lineText=v=>{if(v===null||v===undefined)return "–";if(v===255)return "no line";const cm=(v-127)*2,a=Math.abs(cm);
 return cm===0?"on the line":(a>=254?"254+ cm":a+" cm")+(cm>0?" right":" left");};
const NO_TEMP="not reported";   // a temperature the device does not give: the same words on every row (10 Nov 2026)
function set(id,txt,cls){const e=$(id);if(!e)return;e.textContent=txt;e.classList.remove("ok","warn","bad");if(cls)e.classList.add(cls);}
// a value with a link after it (the XIAO's page, the module's page at its real IP): url "" = text only
function setLink(id,txt,url,cls){set(id,txt,cls);if(!url)return;const e=$(id),a=document.createElement("a");a.href=url;a.textContent=url;e.appendChild(document.createTextNode(txt?" · ":""));e.appendChild(a);}
/* the roll check (zRollCheck.ino): phase 0 which way the IMU's roll counts, 1 the normal difference, 2 checking, 3 not possible */
function rckShow(k){
 for(const id of ["rckT","rck","rckRow"])$(id).classList.toggle("hidden",!k);
 if(!k)return;
 const wait=k.ago<0||k.ago>10?" · waiting: RTK fixed, IMU sending, below 20 km/h, not turning":"";
 if(k.phase===0)set("rck","learning 1 of 2, which way the IMU's roll counts: "+k.n+" s (at least "+k.need+" s, with some side slope)"+wait,"");
 else if(k.phase===1)set("rck","learning 2 of 2, the normal difference: "+k.n+" of "+k.need+" s"+wait,"");
 else if(k.phase===3)set("rck","not possible: the IMU's roll and the antennas' do not follow each other (antennas one behind the other?). Off until Learn again or a restart.","warn");
 else if(k.warn)set("rck","IMU "+fmt(Math.abs(k.dev),1,"°")+" away from the antennas: the AiO box or an antenna has moved"+wait,"bad");
 else set("rck","OK"+(k.dev!==undefined?", "+fmt(k.dev,1,"°")+" from the normal":"")+" (antennas − IMU "+fmt(k.ref,2,"°")+(k.saved?", saved":"")+")"+wait,"ok");}
function pill(id,txt,cls){const e=$(id);e.textContent="";const s=document.createElement("span");s.className="pill "+(cls||"");s.textContent=txt;e.appendChild(s);}
/* the whole answer in 8 s (a save: 20 s), or none: a link gone silent left the last readings on the page as if they were now */
async function getJ(u,o){const a=new AbortController(),t=setTimeout(()=>a.abort(),o&&o.method?20000:8000);
 try{const r=await fetch(u,Object.assign({cache:"no-store",signal:a.signal},o||{}));let j={};try{j=await r.json();}catch(e){if(a.signal.aborted)throw e;}if(!r.ok&&!j.error)j.error="HTTP "+r.status;return j;}finally{clearTimeout(t);}}
// The dot: red = no answer from the module; orange = it answers, but no program (AgOpenWeb / AgOpenGPS) talks to it
// (net.aog, a packet on UDP 8888 in the last 5 s); green = both. The same three colours on the XIAO, sprayer and seed drill pages
function setOnline(v,prog){online=v;document.body.classList.toggle("stale",!v);const d=$("dot");d.className="dot"+(v?(prog?" on":" warn"):"");
 d.title=v?(prog?"The module answers and the program talks to it":"The module answers, but no program talks to it"):"No answer from the module";}
function dur(s){const h=Math.floor(s/3600),m=Math.floor(s%3600/60);return h?h+" h "+m+" min":m?m+" min "+(s%60)+" s":s+" s";}
const OFF={keya:"Keya: wheel turned by hand",keyafault:"Keya motor fault",angle:"wheel angle above 50°",fast:"speed above the maximum",keyalost:"Keya not responding",wasjump:"WAS jump (plug or wire?)",stuck:"wheels did not follow (WAS plug?)",wastest:"WAS did not follow the test push (plug?)",keyazero:"Keya wheel zero not known (no WAS)",wheelimu:"wheel IMU",tractor:"the tractor's own steering",switch:"steer switch",button:"steer button",pressure:"pressure kickout",current:"current kickout",encoder:"wheel encoder",was:"WAS fault",silent:"the program stopped sending",program:"by the program (its screen says why: its button, boundary, speed, RTK)",speed:"speed below 0.1 km/h",other:"other"};
const BW={power:"power on (or button / USB)",upload:"programming",restart:"restart requested (page, update or program)",watchdog:"watchdog (the firmware stopped)",crash:"firmware fault","crash-wdt":"firmware fault, restarted by the watchdog",temp:"high temperature",other:"other",unknown:"other"};
const WHYF={1:"no RELPOSNED from the second F9P (GPS2 port: UART1 at 460800, UBX-NAV-RELPOSNED on)",2:"the RELPOSNED does not come with the GGA",3:"the second F9P has no RTK fixed solution between the antennas",4:"empty heading"};
const WHY={1:"no HPR from the receiver (single antenna, or HPR off in the UM982)",2:"the HPR does not arrive with the GGA",3:"the UM982 has no heading solution from its two antennas",4:"empty heading in the HPR"};

const ago=s=>(dur(s)+" ago");
/* the wheel IMU's four steps to a known angle, and the states that mean a fault in each (zWheelImu.ino WimuState) */
const WIMU=[["node on the CAN bus",["lost","nodeImu"]],["tractor's own IMU",["noTractorImu","tractorSign"]],["drive a turn",["flat","notWheel","swapped"]],["drive straight 5 m",["backwards"]]];

// ---- light / dark: the device's setting until the header button is used, then this browser's choice
function themeNow(){return document.documentElement.dataset.theme||(matchMedia("(prefers-color-scheme: light)").matches?"light":"dark");}
function themeShow(){$("theme").textContent=themeNow()==="light"?"☾":"☀";}
try{const t=localStorage.getItem("theme");if(t==="light"||t==="dark")document.documentElement.dataset.theme=t;}catch(e){}
$("theme").addEventListener("click",()=>{const t=themeNow()==="light"?"dark":"light";document.documentElement.dataset.theme=t;try{localStorage.setItem("theme",t);}catch(e){}themeShow();});
themeShow();

// what the Teensy needs from a receiver (the receiver check's summary in /api/status, zRxCheck.ino): "gga, vtg" as
// key ids for a u-blox, plain text for the UM982
function ckMissText(c){return c.um?c.miss:c.miss.split(",").map(x=>ckName(x.trim())).join(", ");}
// the Setup row of the GNSS and dual-antenna cards: [text, class]
function ckSetup(c){
 const by=c.auto?"the Teensy is ":"";
 if(c.op==="baud")return [by+"setting it to 460800 baud…",""];
 if(c.op==="load")return [by+"loading the AgOpenGPS settings…"+(c.at&&c.at!==460800?" (at "+c.at+" baud; they set 460800)":""),""];
 if(c.op==="scan")return ["finding its baud rate…",""];
 if(c.op==="check")return ["checking…",""];
 if(c.noAnswer)return ["no answer to the check"+(c.um?"":" (UBX output off on its UART1?)"),"bad"];
 if(c.load==="load-fail")return ["the AgOpenGPS settings were not taken"+(c.autoDid==="load"?" (the Teensy tried)":""),"bad"];
 if(!c.checked)return [c.health==="ok"?"checking…":"not checked yet",""];
 if(c.miss)return ["missing: "+ckMissText(c),"bad"];
 return ["all good"+(c.autoDid==="load"&&(c.load==="loaded"||c.load==="load-part")?" · AgOpenGPS settings loaded by the Teensy "+ago(c.loadAgo):""),"ok"];}
// the warnings at the top of Status for a receiver being set up, or not set up: who = "The GPS receiver" / "The second F9P"
function ckAlerts(c,who,al){
 if(!c)return;
 const miss=c.miss?ckMissText(c):"";
 if(c.op==="baud"&&c.auto)al.push(who+" answered at another baud rate: the Teensy is setting it to 460800 baud and saving that in the receiver.");
 else if(c.op==="load"&&c.auto)al.push(who+" lacks settings the Teensy needs ("+miss+"): the Teensy is loading the AgOpenGPS settings ("+c.file+") into it"+(c.at&&c.at!==460800?", at "+c.at+" baud; they set it to 460800":"")+". The GPS can drop out for a few seconds.");
 else if(c.at&&c.at!==460800&&!c.op)al.push(who+" answers at "+c.at+" baud: the port stays at that speed while the Teensy identifies it and loads the AgOpenGPS settings (they set 460800).");
 else if(c.load==="load-fail"&&c.autoDid==="load")al.push("The Teensy tried to load the AgOpenGPS settings ("+c.file+") into "+who.replace(/^The /,"the ")+" and it did not take them. See the GPS tab.");
 else if(c.checked&&c.miss)al.push(c.autoDid==="load"?"The Teensy loaded the AgOpenGPS settings into "+who.replace(/^The /,"the ")+" ("+c.loadOk+" of "+c.loadTotal+" taken), but it still lacks: "+miss+". See the GPS tab.":who+" is not set up for AgOpenGPS (missing: "+miss+"). The Teensy loads the AgOpenGPS settings ("+c.file+") into it as soon as autosteer is off; or see the GPS tab.");}

function render(s){
 lastS=s;lastUp=s.up;
 $("hdr").textContent=(s.fw.lastIndexOf(" ")>0?s.fw.slice(0,s.fw.lastIndexOf(" ")):s.fw)+" · "+s.ip;
 /* implement mode (README "Implement mode"): a GPS on an implement, never a steer module */
 {const im=s.impl||{},n=$("implNote");let t="";
  document.body.classList.toggle("impl",!!im.on);   /* .noImpl: no steering cards, no CAN tab, no program sentences */
  if(im.on&&tab==="can")show("status");
  /* the role in the title and the browser tab, with the module's name: two boards open side by side, or a phone (no .sub line);
     "connecting…" in both until the module first answers (the role is only known from it), then its last role while it is silent */
  const role=im.on?"Implement":"Tractor";$("ttl").textContent="Teensy · "+role;
  document.title=TITLE_PRE+"Teensy · "+role+(s.net&&s.net.mdns?" · "+s.net.mdns:"");
  if(im.on){
   t="Implement mode: this module is a GPS on an implement. Its positions go to UDP "+im.port+(im.to?" at "+im.to:"")+", at "+im.rate+" Hz ("+im.sent+" so far), where renatorgr/AgOpenWeb reads them (Network IO > Implement GPS), never as the tractor's GPS (9999); it answers no hello and never steers.";
   if(im.work!==undefined)t+=" WORK input (AmpSeal pin 9): "+(im.work?"closed to ground, sent as W1":"open, sent as W0")+" at the end of each position; changed "+im.workCh+(im.workCh===1?" time":" times")+" since start-up.";
   if(!im.next)t+=" Tractor saved: it takes effect when the module restarts.";}
  else if(im.next)t="Implement mode saved: it takes effect when the module restarts. Until then this is the tractor's steer module.";
  n.textContent=t;n.classList.toggle("hidden",!t);}
 const g=s.gnss,fixCls=g.gga&&g.fix>0?"ok":"bad";   // green with a position (the name says how good), red without one
 set("fixName",g.gga?(g.fixName):"no data from the receiver",fixCls);
 set("sats",g.sats||"–");set("hdop",g.hdop||"–");set("age",g.age?g.age+" s":"–");
 set("kmh",fmt(g.kmh,1," km/h")+(g.speedSrc!=="-"?" ("+(g.speedSrc)+")":""));
 set("lat",g.lat!==null?g.lat.toFixed(7)+"°":"–");set("lon",g.lon!==null?g.lon.toFixed(7)+"°":"–");
 set("alt",(g.lat!==null&&g.alt)?Number(g.alt).toFixed(2)+" m":"–");
 set("crc",String(g.crcErr),g.crcErr?"warn":"");
 set("rxModel",g.model?g.model+(g.rxFw?" · "+g.rxFw:""):"–");
 {const gt=g.temp!==undefined;for(const id of ["rxTempT","rxTemp"])$(id).classList.toggle("hidden",!gt);if(gt)set("rxTemp",g.temp+" °C"+(g.tempSt==="old"?" (old reading)":""));}   /* its temperature when it reports it (UBX-MON-SYS; a UM982: HWSTATUSA) */
 const d=s.dual,f2=d.f9p2||null;
 // AiO_WEB: the dual heading comes from the UM982 (HPR) or from a second F9P on the GPS2 port (RELPOSNED)
 const f9=d.src==="f9p"||(!d.src&&!!f2&&f2.on);
 // one antenna (F9P / X20P alone, UM980 / UM981, UM982 set to one): no card. A receiver not identified yet (the first seconds
 // after a start or a restart, before its VERSIONA / UBX-MON-VER answer) has none either, unless a second F9P or an HPR says two
 for(const id of ["dualCard","dualSet"])$(id).classList.toggle("hidden",!!g.single||!(g.rxKind||f9||d.hpr));   /* on Status, and its settings */
 if(!g.gga)d.ok=false;   /* no data from the receiver: the last heading is not one of now */
 set("dualHdg",d.ok?Number(d.heading).toFixed(2)+"°":"–",d.ok?"ok":"");
 if(d.ok)pill("dualState",d.qf===4?"OK (fixed)":"OK (float)","ok");
 else if(!d.hpr)pill("dualState",(f9?"no RELPOSNED":"no HPR"),"warn");
 else pill("dualState","no heading","bad");
 set("dualSrc",f9?"second F9P (RELPOSNED)":d.src?"UM982 (HPR)":"–");
 set("qf",d.hpr?String(d.lastQf):"–");set("antRoll",d.hpr?fmt(d.antRoll,2,"°"):"–");
 rckShow(d.rck);
 set("dualBase",f9&&f2&&f2.frames?fmt(f2.baseline,1," cm")+" · carrSoln "+(f2.carr===2?"fixed":f2.carr===1?"float":"no solution"):"–",f9&&f2&&f2.frames&&f2.carr!==2?"warn":"");
 const W=f9?WHYF:WHY,nmeaOnly=!!(f9&&f2&&f2.nmea&&!f2.frames);   /* the F9P sends NMEA: not set up as the second F9P */
 const fd=f9&&f2&&d.why===3?(f2.refMiss?"The second F9P gets no corrections from the first one (refPosMiss / refObsMiss): the RTCM from the first F9P's UART2 to the second one's. See both receiver checks on the GPS tab (RTCM out on the first, in on the second).\n":(f2.carr===2&&!f2.headingValid)?"RTK fixed, but the F9P flags its heading as not valid (relPosHeadingValid 0): antennas too close, or the same antenna twice?\n":""):"";
 $("hprRaw").textContent=d.ok?(d.raw||"–"):(W[d.why]?(W[d.why])+"\n":"")+fd+(d.raw||(f9?"no RELPOSNED received"+(f2&&f2.bytes?" ("+f2.bytes+" bytes, "+f2.bad+" with errors)":"")+(nmeaOnly?"\nIt sends NMEA sentences instead: not set up as the second F9P yet.":""):"no HPR received"));
 // the second F9P itself: its data, model and firmware, and whether it has what the Teensy needs (zRxCheck.ino's summary)
 const c2=f9&&f2&&f2.on?d.ck2:null;
 for(const id of ["f2T","f2","f2SetT","f2Set","f2Go"])$(id).classList.toggle("hidden",!c2);
 {const ft=c2&&f2.temp!==undefined;for(const id of ["f2TempT","f2Temp"])$(id).classList.toggle("hidden",!ft);if(ft)set("f2Temp",f2.temp+" °C"+(f2.tempSt==="old"?" (old reading)":""));}   /* UBX-MON-SYS, when its firmware reports it */
 if(c2){
  let t="–",cls="";
  if(c2.health==="ok"){t=c2.model?c2.model+(c2.fw?" · "+c2.fw:""):"answering (model not read yet)";cls=c2.fwSt==="older"||c2.fwSt==="newer"?"warn":"ok";}
  else if(c2.health==="junk"){t=c2.found&&c2.found!==460800?"wrong baud rate (it answers at "+c2.found+" baud)":"wrong baud rate (nothing valid at 460800)";cls="bad";}
  else if(c2.health==="none"){t=c2.notFound?"nothing arriving (no baud rate gave data)":"nothing arriving";cls="warn";}
  set("f2",t,cls);
  const u=ckSetup(c2);set("f2Set",u[0],u[1]);}
 // the GPS receiver's own Setup row (its check's summary), once it is identified as a u-blox or a UM982
 const c1=g.ck&&g.rxKind?g.ck:null;   /* rxKind: "u-blox" or "Unicore" (zReceiver.ino rxKindName), "" not identified */
 for(const id of ["g1SetT","g1Set","g1Go"])$(id).classList.toggle("hidden",!c1);
 if(c1){const u=ckSetup(c1);set("g1Set",u[0],u[1]);}
 const t=s.tm;
 set("tmHdg",t.ok?fmt(t.out,2,"°"):"–",t.ok?"":"bad");
 pill("tmState",t.frozen?"FROZEN":t.ok?"OK":t.seen?"no data":"not detected",t.frozen?"bad":t.ok?"ok":"bad");
 set("imuType",t.type?t.type+" · "+t.port:"not detected",t.type?"":"bad");
 set("roll",t.ok?fmt(t.roll,2,"°"):"–");set("pitch",t.ok?fmt(t.pitch,2,"°"):"–");set("yaw",t.ok?fmt(t.yaw,2,"°"):"–");
 set("align",t.aligned?"with the antennas"+" ("+fmt(t.offset,1,"°")+")":"not aligned");
 {const tt=t.temp!==undefined;for(const id of ["tmTempT","tmTemp"])$(id).classList.toggle("hidden",!tt);if(tt)set("tmTemp",Number(t.temp).toFixed(1)+" °C");}   /* the TM171 sends it; the BNO085 has none */
 {const q=t.qos,qq=q!==undefined,qt=!qq?"–":q>5?q+" (not a known value)":q+" of 5",qc=!qq||q>5?"":q>=4?"ok":q<=2?"warn":"";   /* the TM171's quality, from the same Status Output as its temperature (0..5; 6 and 7 are not used) */
  for(const id of ["tmQosT","tmQos"])$(id).classList.toggle("hidden",!qq);set("tmQos",qt,qc);
  const off=t.set&&t.set.age>=0&&t.set.status===false,miss=!qq&&t.type==="TM171"&&t.ok;   /* no Status Output: switched off in the settings read, or just not arriving */
  set("tmQos2",qq?qt:miss?(off?"not sent: Status output is off in the TM171 settings":"not received from the TM171"):"–",qq?qc:miss?"warn":"");}
 {const tm=t.type==="TM171",busy=["starting","running","finishing"].includes(t.calib),inst=t.calibKind==="install";
  for(const id of ["tmCalT","tmCal","tmSetupT","tmSetup","tmGo","tmCalRow","tmInstRow","tmCalCard","tmSetCard","imuWire"])$(id).classList.toggle("hidden",!tm);
  const sd=t.sdir&&t.sdir.can?t.sdir:null;   /* the start direction test (zStartDir.ino): a TM171 or an LSM6DSK320X */
  $("sdCard").classList.toggle("hidden",!sd);if(sd)renderSdir(sd,!!(s.steer&&s.steer.active));
  $("imuNone").classList.toggle("hidden",tm||!!sd);set("imuNone",t.type?t.type+": nothing to set up here.":"No IMU found.");
  set("imuType2",t.type?t.type+" · "+t.port:"none");pill("tmState2",t.ok?"OK":t.seen?"no data":"not detected",t.ok?"ok":"bad");
  if(tm||sd)$("navImu").classList.remove("hidden");   /* only a TM171 has something to set up on that tab (and the start direction test an LSM6DSK320X); Status shows any IMU, and a missing one */
  if(tm&&t.set)renderTmSet(t.set);
  const noWire=tm&&t.set&&t.set.noWire,why=tm&&t.set?t.set.setupWhy:"",fixed=tm&&t.set&&!why&&t.set.fixAgo>=0&&t.set.fixAgo<120;
  $("tmFixRow").classList.toggle("hidden",!(why||noWire||fixed));
  let su="–",suc="";
  if(noWire){su="RX pin not wired to Teensy TX5: nothing can be changed from here";suc="bad";
   set("tmFixNote","No reply from the TM171: its RX pin is not wired to Teensy TX5 (pin 20). The TM171 still sends roll, pitch and yaw, but calibration, settings and setup cannot be changed from this page. Solder one wire from Teensy pin 20 to the TM171 RX pin, then restart the module.","bad");$("tmFixBtn").disabled=true;}
  else if(why){su="not set up as recommended: "+why;suc="warn";
   if(t.set.pending)set("tmFixNote","Writing…","");
   else set("tmFixNote",t.set.valid?"Click Fix TM171 setup: it writes 115200 baud and the AgOpenGPS settings to the TM171's flash and reads them back. Then switch the whole module off and on and run New install calibration.":"Waiting for the TM171's settings (needs the TX5 wire). Until they are read, nothing can be written.","warn");
   $("tmFixBtn").disabled=!t.set.valid||!!t.set.pending;}
  else if(fixed){su="written and saved: switch the module off and on, then run New install calibration";suc="ok";set("tmFixNote","TM171 setup written and saved. Switch the whole module off and on, then run New install calibration (tractor parked, engine running).","ok");$("tmFixBtn").disabled=true;}
  else if(tm&&t.set&&t.set.valid){su="AgOpenGPS";suc="ok";}
  else if(tm&&t.set&&t.set.pending){su="reading…";}
  else if(tm){su="not read yet";}
  set("tmSetup",su,suc);set("tmSetup2",su,suc);
  const CAL=inst?{running:"new install calibration in progress. Keep still, do not cut power…",ok:"new install calibration saved to flash. Switch the whole module off and on now.",failed:"new install calibration failed (did the tractor move?). Switch the module off and on, then try again.",noanswer:"no reply from the TM171 (is the TX5 wire connected?)"}
   :{starting:"starting…",running:"in progress, "+(t.calibLeft>=0?t.calibLeft+" s left":""),finishing:"finishing…",ok:"OK",failed:"failed (the tractor moved, or too much vibration)",noanswer:"no reply from the TM171 (is the TX5 wire connected?)",aborted:"stopped"};
  const calTxt=t.calib?(CAL[t.calib]||t.calib)+(!busy&&t.calibAgo>=0?" ("+(t.calibAgo<90?t.calibAgo+" s":Math.round(t.calibAgo/60)+" min")+" ago)":""):"not run since power-on",calCls=t.calib==="ok"?"ok":busy?"":t.calib?"warn":"";
  set("tmCal",calTxt,calCls);set("tmCal2",calTxt,calCls);
  $("tmCalBtn").textContent=busy&&!inst?"Stop":"Calibrate gyro";$("tmCalBtn").disabled=busy&&inst;$("tmInstBtn").disabled=busy;}
 set("sign",(t.sign>0?"+1":"−1")+" ("+(t.locked?"fixed":"learning")+")");
 const st=s.steer;
 set("was",fmt(st.was,1,"°"));set("setp",fmt(st.set,1,"°"));set("pwm",String(st.pwm));
 set("lineDist",lineText(st.line));
 set("loopHz",st.loopMs?Math.round(1000/st.loopMs)+" Hz"+(st.loopHz?" · measured "+st.loopHz+" Hz":""):"–",st.loopMs&&st.loopHz&&st.loopHz<Math.round(1000/st.loopMs)-2?"warn":"");
 pill("active",(st.active?"steering":"off"),st.active?"ok":"");
 set("sw",(st.switchOn?"on":"off"));set("aogKmh",fmt(st.aogKmh,1," km/h"));
 // WAS check, kickout sensor, why it went off, the steering settings, warnings at the top
 const sc=s.steerCfg,b=s.boot;
 const tc=st.tractor,tu=!!(tc&&tc.used);   /* a tractor steered through its own CAN bus (zTractorCan.ino); used: false with a Keya, or on an implement */
 if(tu)set("wasV","not used: the tractor's own steering gives the angle"+(st.adc?" · reads "+fmt(st.wasV,2," V"):""));
 else if(st.imuWas)set("wasV","not used: the wheel IMU gives the angle"+(st.adc?" · reads "+fmt(st.wasV,2," V"):""));
 else if(st.wasless)set("wasV","no WAS: angle from the Keya position");
 else if(!st.adc)set("wasV","no ADS1115","bad");
 else{const neg=st.wasOut&&sc&&!sc.singleWas&&st.wasV<-0.5;   // differential input, WAS_H under WAS_L: nothing on pin 3
  set("wasV",fmt(st.wasV,2," V")+" · "+st.wasRaw+(neg?" · negative on the differential input: nothing on pin 3? Choose Single in the program":st.wasOut?" · "+"out of range":"")+(!st.wasCheck?" · "+"check off":"")+(st.wasZero?" · "+"angle sent: 0°":"")+(st.wasJump?" · "+"jumped "+fmt(st.wasJumpDeg,0,"°"):st.wasTest?" · "+"test push at the next engage":"")+(st.wasStep>=0.1?" · "+"fastest change "+fmt(st.wasStep,1,"°")+" in 0.15 s":""),st.wasOut||st.wasJump?"bad":st.wasTest||!st.wasCheck?"warn":"");}
 const kyA=st.sensor==="current"&&st.motor==="Keya";   // the Keya's current is the kickout sensor: amps next to the %
 set("sensT",(st.sensor==="current"?(st.motor==="Keya"?"Keya current":"Current sensor"):"Pressure sensor"));
 set("sens",pct255(st.sensorV)+(kyA?" · "+amps255(st.sensorV)+" (limit "+amps255(st.kick)+")":""),st.sensor&&st.sensorV>=st.kick?"bad":"");   // the value read; the cut is in the steering settings card
 let ot="–";
 if(st.off){ot=(OFF[st.off]||st.off);if(st.off==="current"&&st.motor==="Keya")ot="Keya current kickout ("+amps255(st.offVal)+" / "+amps255(st.kick)+")";else if(st.off==="pressure"||st.off==="current")ot+=" ("+pct255(st.offVal)+" / "+pct255(st.kick)+")";else if(st.off==="keya")ot+=" ("+st.offVal+" rpm)";else if(st.off==="keyafault")ot+=" (0x"+(st.offVal>>>0).toString(16).toUpperCase().padStart(4,"0")+")";else if(st.off==="angle")ot+=" ("+st.offVal+"°)";else if(st.off==="fast")ot+=" ("+st.offVal+" km/h)";else if(st.off==="encoder")ot+=" ("+st.offVal+" pulses"+")";else if(st.off==="wasjump")ot+=" ("+st.offVal+"°)";else if(st.off==="wheelimu"||st.off==="tractor")ot=st.offTxt||ot;else if(st.off==="stuck")ot=(st.offTxt||ot)+" (PWM "+st.offVal+")";else if(st.off==="wastest")ot+=" (PWM "+st.offVal+")";if(st.offAgo>=0)ot+=" ("+ago(st.offAgo)+")";}
 set("off",ot,st.off==="keyafault"?"bad":["pressure","current","encoder","was","silent","keya","angle","fast","keyalost","wasjump","stuck","wastest","keyazero","wheelimu","tractor"].includes(st.off)?"warn":"");
 set("hwMsg",b&&b.hwMsg?b.hwMsg:"–");
 const k=st.keya;
 for(const id of ["gpsWasT","gpsWas"])$(id).classList.toggle("hidden",!k||!k.found);
 if(!k||!k.found)set("keya","not detected");
 else{const live=k.ago>=0&&k.ago<1000;
  set("keya",(k.lost?"NOT RESPONDING"+" · ":live?"":"no heartbeat"+" · ")+(k.lostCount?"lost "+k.lostCount+"× · ":"")+"position "+k.pos+" · "+"current "+(k.amps===undefined?k.current+" A":fmt(k.amps,1," A"))+" · "+"slip "+fmt(k.slip,0," rpm")+(k.faults?" · "+k.faults:""),k.faults||!live?"bad":"");
  set("gpsWas",k.gpsWasOk?fmt(k.gpsWas,1,"°"):"only above 1 km/h, with a heading");}
 const z=k&&k.found?k.zero:null,zs=!!(st.wasless&&z&&!(s.impl&&s.impl.on));   /* a Keya without a WAS: its wheel zero (zKeyaZero.ino) */
 for(const i of ["kzT","kz","kzRow"])$(i).classList.toggle("hidden",!zs);
 if(k&&k.found)$("ksRow").classList.remove("hidden");   /* Settings: a row for a Keya, once one was heard (or while it is chosen, fillSettings) */
 if(zs){
  const W={slow:"drive forward above 2.5 km/h",reverse:"reversing: drive forward",heading:"no heading that turns yet (dual heading or IMU)",turning:"turning: drive straight",moving:"the steering wheel moved: hold it still",invert:"Invert WAS is on in the program: only the button sets it",driving:"driving straight: "+fmt(z.fill,1," m")+" of "+fmt(z.need,0," m")};
  if(z.known)set("kz",(z.how===2?"set on this page ":"found driving straight ")+ago(z.ago)+" · followed "+fmt(z.moved,1,"°")+" since"+" · GPS − Keya "+fmt(z.err,1,"°")+(z.forgot?" · forgotten "+z.forgot+"× (Keya heartbeat lost)":""),z.block?"warn":"ok");
  else set("kz","NOT KNOWN: autosteer blocked · "+(W[z.wait]||z.wait),"bad");}
 const cb=st.can;   /* the CAN bus in short (zCanMonitor.ino), for the CAN tab */
 if(cb){set("canState",cb.hz>0?"traffic":"silent",cb.hz>0?"ok":"warn");set("canHz",cb.hz+" Hz · "+cb.frames+" since start-up or Clear");set("canIds",String(cb.ids));
  set("canKeya",!k||!k.found?"not heard":k.lost?"NOT RESPONDING":"heard · "+(st.wasless?"the wheel angle too (no WAS)":st.imuWas?"steers with the wheel IMU":"steers with the WAS"),k&&k.lost?"bad":"");
  set("canWimu",st.wimu&&st.wimu.port?"not used: the wheel's TM171 is on the radio port":!st.wimu||!st.wimu.heard?"not heard":st.wimu.lost?"LOST":st.imuWas?"heard · gives the wheel angle":"heard (test only)",st.imuWas&&(!st.wimu||!st.wimu.heard||st.wimu.lost)?"bad":"");}
 /* the CAN tab from the first frame heard, or with something chosen that comes over it; then it stays: a bus gone silent is a fault to look at */
 if(cb&&cb.ids||k&&k.found||st.tractor||st.imuWas&&!(st.wimu&&st.wimu.port))$("navCan").classList.remove("hidden");
 const w=st.wimu;   /* the wheel IMU, a node on the CAN bus or a TM171 on the radio port (w.port; zWheelImu.ino): a test, or the wheel angle sensor (st.imuWas) */
 $("wimuCard").classList.toggle("hidden",!w||!w.heard&&!w.port||!!w.impl);
 if(w&&!w.heard&&w.port){set("wimuAng","–");$("wimuTest").classList.toggle("hidden",!!st.imuWas);$("wimuSteps").classList.add("hidden");$("wimuUse").textContent="";
  for(const i of ["wimuWas","wimuDiff","wimuRef","wimuZero","wimuScale","wimuDrift","wimuNode","wimuImu"])set(i,"–");
  set("wimuState","nothing received from the wheel's TM171 (Settings, Radio port): its wire or power?","bad");}
 if(w&&w.heard&&!w.impl){
  const has=!!w.known;   /* the zero learned at least once since the sums were last forgotten */
  set("wimuAng",has?fmt(w.angle,1,"°"):"–",has&&!w.ok?"warn":"");
  const iw=!!st.imuWas,cmp=!iw||!!w.wasOk;   /* steering by it: a WAS still fitted is read to compare, without one the input reads anything */
  $("wimuTest").classList.toggle("hidden",iw);
  $("wimuUse").textContent=iw?"Autosteer steers by this angle, not by the WAS (Settings, Steering).":"Test only: this angle is not used to steer (Settings, Steering, Wheel angle from).";
  set("wimuWas",!iw?fmt(st.was,1,"°"):w.wasOk?fmt(w.was,1,"°")+" (not used)":"none, or out of range");
  set("wimuDiff",w.ok&&cmp?fmt(w.diff,1,"°"):"–",w.ok&&cmp&&Math.abs(w.diff)>2?"warn":"");
  const done=[!w.lost&&w.state!=="nodeImu",!["tractorImu","noTractorImu","tractorSign"].includes(w.state),!!w.fit,!!w.ok],now=done.indexOf(false),fault=now>=0&&WIMU.some(x=>x[1].includes(w.state));
  $("wimuSteps").textContent=WIMU.map((x,i)=>(now<0||i<now?"✓ ":i>now?"○ ":fault?"✗ ":"▸ ")+(!i&&w.port?"TM171 on the radio port":x[0])).join("\n");$("wimuNodeT").textContent=w.port?"Radio port":"Node (CAN)";$("wimuSteps").classList.toggle("hidden",now<0);
  set("wimuState",w.state==="nodeImu"&&!w.port&&(w.src===0||w.src===2)?"the node's "+(w.src?"BNO085":"TM171")+" sends nothing (its wire or power?)":w.state==="nodeImu"&&w.src===1?"the node's IMU chip sends nothing":(w.text||"ready"+(iw?"":" (test only)"))+(w.odd?" · did not match the GPS "+w.odd+"×":""),w.state==="ready"?"ok":fault?"bad":"warn");
  set("wimuRef",w.refOk?fmt(w.ref,1,"°"):"only forward above 2 km/h, under 15°");
  set("wimuZero",has?fmt(w.zero,2,"°")+" · learned "+dur(w.zeroS):"–");
  const ks=(k,s)=>s?fmt(k,3)+" ("+dur(s)+")":"–";
  set("wimuScale",!w.kLs&&!w.kRs?"not learned yet":ks(w.kL,w.kLs)+" / "+ks(w.kR,w.kRs));
  set("wimuDrift",!w.dN?"not measured yet":fmt(w.dL,2,"°")+" / "+fmt(w.dR,2,"°")+" per 360° turned · from "+w.dN+(w.dN===1?" turn":" turns"));
  const hz=w.ver!==undefined&&w.infoAgo<3000;   /* its health frame (at 1 Hz): only a fresh one is shown as now */
  set("wimuNode",(w.lost?"LOST · ":"")+w.fps+" Hz"+(w.missed?" · "+w.missed+" missed":"")+(w.lostN?" · lost "+w.lostN+"×":"")+(w.jumps?" · "+w.jumps+" jumps":"")+(hz?" · node v"+w.ver+(w.txFail?" · not sent: "+w.txFail+" Hz":""):w.ver!==undefined?" · its last health frame "+ago(Math.round(w.infoAgo/1000)):""),w.lost?"bad":w.fps<(w.port?15:40)||(w.ver!==undefined&&!hz)?"warn":"");
  /* its IMU (byte 7 of the node's frames): only a TM171 has a QoS figure */
  const chip=w.src===1,imu=[chip?"the board's chip (LSM6DSK320X)":w.src===0?"a TM171":w.src===2?"a BNO085":"not known yet"];
  if(hz)imu.push(w.imuHz+" Hz");
  if(w.src===0)imu.push("QoS "+(w.qos>5?"–":w.qos+" of 5"));
  if(w.bad)imu.push(w.bad+" bad frames");
  if(hz&&w.imuBad)imu.push(w.imuBad+(chip?" bad readings":" bad frames"));
  set("wimuImu",imu.join(" · "),hz&&w.imuHz<50?"warn":"");}
 if(sc){
  set("scGot",sc.got252>=0?ago(sc.got252):"not yet (saved in the Teensy)");
  set("scKp",String(sc.kp));set("scHi",String(sc.hiPwm));set("scMin",String(sc.minPwm));set("scLow",String(sc.lowPwm));
  set("scCounts",fmt(sc.counts,0));set("scOff",String(sc.offset));set("scAck",fmt(sc.ackerman,0));
  set("scWb",fmt(sc.wheelbase,2," m")+" · "+(sc.got247>=0?"from AgOpenWeb, "+ago(sc.got247):"firmware default (not received: only AgOpenWeb sends it)"));
  set("scWas",(sc.invertWas?"inverted":"normal")+" · "+(sc.singleWas?"single input":"differential"));
  set("scMotor",st.motor+(sc.danfoss&&st.motor!=="Danfoss"?" · Danfoss":"")+(sc.motorDir?" · "+"direction reversed":""));
  set("scRelay",(sc.relayHigh?"high":"low"));
  set("scSw",(sc.sw?"steer switch":sc.btn?"steer button":"none (the program's button)"));
  set("scSens",[sc.pressure?"pressure":"",sc.current?"current":"",sc.encoder?"encoder":""].filter(x=>x).join(" · ")||"none");
  set("scKick",sc.pressure||sc.current?pct255(sc.kickMax)+(sc.current&&!sc.pressure&&st.motor==="Keya"?" · "+amps255(sc.kickMax)+" of the Keya's current":""):sc.encoder?sc.kickMax+" pulses":"–");
  set("scAxis",sc.yAxis?"Y":"X");
  // the program's own limits, shown only: the firmware cuts beyond ±50° and below / above the speeds in Settings
  set("scMaxDeg",sc.aowMaxDeg?sc.aowMaxDeg+"°":"not sent");
  set("scMinKmh",sc.aowMinKmhX10?fmt(sc.aowMinKmhX10/10,1," km/h"):"off");
  /* the left / right balance AgOpenWeb's steer wizard sets (PGN 251): + = the right side, - = the left */
  const sb=sc.bal||0,sm=sc.minX||0,sd=v=>v<0?"left":"right";
  set("scSide",!sb&&!sm?"both sides the same":[sb?sd(sb)+" side at "+(100-Math.abs(sb))+" % above Min To Move":"",sm?sd(sm)+" side's Min To Move +"+Math.abs(sm):""].filter(x=>x).join(" · "));
 }
 const al=[],impl=!!(s.impl&&s.impl.on);   /* an implement's GPS: no warnings about steering or the program's simulator */
 if(impl){}
 else if(!st.adc)al.push("ADS1115 not found: no WAS reading, autosteer is off.");
 else if(st.wasBlock)al.push(sc&&!sc.singleWas&&st.wasV<-0.5?"Autosteer blocked: WAS "+fmt(st.wasV,2," V")+" on the differential input. A negative reading means nothing is wired to WAS_L (AmpSeal pin 3): a 3-wire sensor needs the program's A/D converter set to Single (AutoSteer, Hardware), or its ground wired to pin 3 too. The steering wheel works as usual.":("Autosteer blocked: WAS fault ("+fmt(st.wasV,2," V")+"). The steering wheel works as usual. Check the sensor, its wire and its plug."+(st.wimu&&st.wimu.heard&&!st.wimu.lost?" Or steer by the wheel IMU, heard on the CAN bus: Settings, Steering, Wheel angle from.":"")));
 if(!impl&&st.adc&&!st.wasBlock&&st.wasJump)al.push("Autosteer blocked: the WAS angle jumped "+fmt(st.wasJumpDeg,0,"°")+", faster than wheels turn. A plug coming out or a broken wire reads a voltage that looks normal. Check the WAS plug and wire. The block ends 3 s after the last jump (with a steer switch, once it is off); then the next engage starts with a short test push, and autosteer steers on only if the wheel angle follows it. The steering wheel works as usual.");
 if(!impl&&st.adc&&!st.wasBlock&&!st.wasJump&&st.wasTest)al.push("The WAS angle jumped "+fmt(st.wasJumpDeg,0,"°")+" and has not been checked since: the next engage starts with a short, gentle test push, and autosteer steers on only if the wheel angle follows it (else it goes off again, and the next engage tests again). Check the WAS plug first.");
 if(!impl&&st.keyaBlock)al.push(st.keyaLost?"Autosteer blocked: the Keya motor does not answer on the CAN bus. Check the CAN cable, its plug and the motor's power.":"Keya answers again: turn the steer switch off and on to engage autosteer.");
 if(!impl&&st.kzBlock&&!st.keyaBlock)al.push(st.kzKnown?"Keya wheel zero found: turn the steer switch off and on to engage autosteer.":"Autosteer blocked: the Keya's wheel zero is not known yet (a Keya without a WAS: the program's WAS on Differential). Drive straight, forward, above 2.5 km/h for 5 m, or stop with the wheels straight and press \"The wheels are straight now\" (Status, Steering card).");
 if(!impl&&tu&&tc.block)al.push(tc.why?"Autosteer blocked: "+tc.why+" ("+tc.name+"). The steering wheel works as usual. The CAN tab shows what is heard.":"The tractor's steering is ready: turn the steer switch off and on, or press the tractor's steer button, to engage autosteer.");
 if(!impl&&st.rxBlock)al.push(st.rxBlock===1?"Autosteer waits: the GPS receiver is being set up (GPS tab), so its position can stop.":st.rxBlock===3?"Autosteer waits: AgIO's GPS tool has the receiver, so no position comes. Close the tool; if it was cut off, restart the module.":"The GPS receiver is ready: turn the steer switch off and on to engage autosteer.");
 if(!impl&&st.imuBlock)al.push(st.imuWhy?"Autosteer blocked, the wheel angle is not known: "+st.imuWhy+". The steering wheel works as usual.":"The wheel IMU's angle is known: turn the steer switch off and on to engage autosteer.");
 if(!impl&&s.dual&&s.dual.rck&&s.dual.rck.warn)al.push("Roll check: the IMU's roll is "+fmt(Math.abs(s.dual.rck.dev),1,"°")+" away from the antennas' roll. The AiO box (the IMU) or an antenna has moved: the roll sent to the program is off by about that much, so on side slopes the tractor runs to one side. Put it back; after a planned move, zero the roll in the program again and press Learn the roll check again (Dual-antenna heading).");
 if(!impl&&st.kickRest)al.push("Autosteer cannot come on: the "+(st.sensor==="pressure"?"pressure":"current")+" sensor reads "+pct255(st.sensorV)+" with autosteer off, above its limit ("+pct255(st.kick)+"). No sensor fitted? Untick it in the program's steer settings. With one fitted, its limit is too low.");
 if(!impl&&s.dual&&s.dual.f9p2&&s.dual.f9p2.wrongPort)al.push("The GPS receiver is on the GPS2 port and nothing arrives on the GPS port: AgOpenWeb gets no position. Move its plug to the GPS port (GPS2 is for a second F9P or a XIAO).");
 if(s.tm&&s.tm.frozen)al.push("IMU frozen: its roll and heading have not changed for 3 s while driving. Check the IMU (power, cable; restart the module). The roll sent to the program is stale."+(s.tm.frozenN>1?" ("+s.tm.frozenN+"× since start-up)":""));
 if(s.net&&s.net.twoSources)al.push("Corrections from the radio AND from the network (NTRIP) at once: the receiver gets two bases. Switch NTRIP off in AgOpenWeb while the radio base works.");
 if(s.rxPass)al.push("Receiver bridge on (GPS tab): steering off, no GPS to the program. Stop it there when the update is done; it ends by itself after 15 min with nothing from the PC.");
 if(s.cpuHot)al.push("The Teensy is at "+Math.round(s.cpuTemp)+" °C: hot. Check the module's box (sun, no air). The chip restarts itself at about 95 °C.");
 if(!st.wasCheck&&!impl)al.push("WAS check off (bench): a broken WAS wire does not switch autosteer off.");
 if(s.out.sim&&!impl)al.push("Simulator mode on (for tests only): the GPS is not sent to the program. Switch it off in Settings before going to the field.");
 if(b&&/watchdog|crash/.test(b.why))al.push("The Teensy restarted after a firmware fault (see Firmware and Messages).");
 if(g.ckH==="junk")al.push("The GPS receiver is at the wrong baud rate (nothing valid at 460800 baud). See GPS, Receiver check.");
 if(g.ck2H==="junk")al.push("The second F9P is at the wrong baud rate (nothing valid at 460800 baud). See GPS, Second F9P check.");
 if(g.ck&&g.rxKind)ckAlerts(g.ck,"The GPS receiver",al);
 const f2a=s.dual&&s.dual.f9p2,c2a=s.dual&&s.dual.ck2;
 if(f2a&&f2a.on&&c2a){
  if(c2a.health==="none"&&s.up>20)al.push("Nothing arrives from the second F9P on the GPS2 port. Check its power and its wiring to Serial2 (Teensy pins 7 / 8). See GPS, Second F9P check.");
  ckAlerts(c2a,"The second F9P",al);}
 if(f2a&&!f2a.on&&f2a.seen)al.push(f2a.port==="off"?"A GNSS receiver is sending data on the GPS2 port, but the port is off. For a dual F9P, set GPS2 port to «automatic» in Settings."
  :f2a.port==="XIAO"?"Valid GNSS data on the GPS2 port while a XIAO says hello there: one thing at a time on the port."
  :"A GNSS receiver is sending data on the GPS2 port: it becomes the second F9P once autosteer is off.");
 if(s.tm&&s.tm.type==="TM171"&&s.tm.set&&s.tm.set.setupWhy)al.push("TM171 not set up as recommended ("+s.tm.set.setupWhy+"). See the IMU tab, Fix TM171 setup.");
 if(s.tm&&s.tm.type==="TM171"&&s.tm.set&&s.tm.set.noWire)al.push("TM171 RX pin not wired to Teensy TX5 (pin 20): roll, pitch and yaw still work, but gyro calibration, new install calibration, settings and Fix TM171 setup are unavailable. Solder one wire from Teensy pin 20 to the TM171 RX pin (see the IMU tab).");
 const n=s.net;
 pill("link",n.link?"connected":"unplugged",n.link?"ok":"bad");
 const hn=n.host==="AgOpenWeb"||n.host==="AgOpenGPS"?n.host:"";
 pill("aog",!n.aog?"no communication":n.hostBoth?"two programs":hn?hn+" · "+"talking":"talking",!n.aog||n.hostBoth?"warn":"ok");set("aogIp",n.aog?n.aogIp+(n.aogWifi?" · "+"on the XIAO's WiFi":""):"–");set("mdns",n.mdns||"–");
 const viaMod=!!n.rtcmByModule;set("rtcmT",viaMod?"Radio, via the tractor":"NTRIP (program)");
 set("rtcmFrom",!n.rtcmFrom?"–":viaMod?"the tractor's module "+n.rtcmFrom:"the program "+n.rtcmFrom+(n.rtcmViaXiao?" (on the XIAO's WiFi)":""));
 pill("rtcm",(n.rtcm?"arriving":"stopped"),n.rtcm?"ok":"warn");set("rtcmKB",n.rtcmKB.toFixed(0)+" kB"+(n.rtcm?" · "+n.rtcmBps+" B/s":""));
 set("rtcmMsg",n.rtcmOk+" · "+n.rtcmBad+" "+"with errors",n.rtcmBad?"warn":"");set("rtcmTypes",n.rtcmTypes||"–");
 if(n.radioOff)pill("radio","off: wheel's TM171","");else pill("radio",(n.radio?"arriving":n.radioKB>0?"stopped":"nothing received"),n.radio?"ok":n.radioKB>0?"warn":"");
  /* its other rows once it has received something: most tractors have no radio */
 {const rd=!n.radioOff&&(n.radioKB>0||n.radioOk>0||n.radioBad>0);for(const e of document.querySelectorAll(".rdRow"))e.classList.toggle("hidden",!rd);}
 set("radioKB",n.radioKB.toFixed(0)+" kB"+(n.radio?" · "+n.radioBps+" B/s":""));
 set("radioMsg",n.radioOk+" · "+n.radioBad+" "+"with errors",n.radioBad?"warn":"");set("radioTypes",n.radioTypes||"–");
 set("share",(n.share==="on"?"yes · "+n.shareOk+" messages · "+n.shareBps+" B/s":n.share==="held"?"no: NTRIP arrives too (two bases)":n.shareOk>0?"stopped · "+n.shareOk+" messages":"–")
  +(n.shareFailed>0?" · "+n.shareFailed+" not sent (network)":""),n.share==="held"||n.shareFailing?"warn":n.share==="on"?"ok":"");
 set("up",dur(s.up));
 $("rx").textContent=g.rx?g.rx.split(", ").join("\n"):"–";
 const cl=s.out.mode==="classic";
 set("mode",cl?(impl?(s.out.kind===3?"$PANDA":"$PAOGI")+", one per fix":s.out.kind===3?"AgOpenGPS ($PANDA)":"AgOpenGPS ($PAOGI)"):"AgOpenWeb");
 set("modeSel",(s.out.auto?(n.host?"automatic":"automatic, waiting for the hello"):!cl&&n.host==="AgOpenGPS"?"manual: AgOpenGPS does not read these sentences":"manual"),!s.out.auto&&!cl&&n.host==="AgOpenGPS"?"warn":"");
 set("cSrc",s.out.mode!=="classic"?"–":(s.out.kind===3?"IMU (AgOpenGPS does the fusion)":(["–","antennas","IMU (no antennas)","GPS course (no antennas, no IMU)","held (stopped / IMU not aligned yet)"][s.out.classicSrc]||"–")),s.out.classicSrc>=2?"warn":"");
 set("aogSrc",s.out.aogSrc?"heading source"+": "+s.out.aogSrc:"–");
 set("epochs",String(s.out.epochs)+(s.out.sim&&!impl?" · "+s.out.held+" "+"held back (simulator mode)":""),s.out.simHeld?"warn":"");
 $("sent").textContent=s.out.lines.length?s.out.lines.join("\n"):"–";
 const x=s.xiao;
 if(x){
  /* the card from the XIAO's first hello (one every 2 s), and it stays when the hellos stop; the GPS2 port card in Settings says what the port has */
  $("xiaoCard").classList.toggle("hidden",x.port!==0||!x.hellos);
  set("xState",x.det?"connected":"no hello",x.det?"ok":"bad");
  set("gps2Now",x.port===1?"ignored (off)":x.port===2?"a second F9P":x.det?"a XIAO ESP32":x.hellos?"a XIAO ESP32, silent now":"nothing found yet");
  $("g2Help").classList.toggle("hidden",x.port!==0||!!x.hellos||s.up<20);
  set("xHello",x.helloAgo<0?"never":ago(x.helloAgo));
  set("xTo",String(x.to));set("xFrom",String(x.from));set("xLast",x.lastPgn<0?"–":String(x.lastPgn));
  set("xCrc",String(x.crcErr),x.crcErr?"warn":"");set("xDrop",String(x.drop+x.cut),(x.drop+x.cut)?"warn":"");
  set("xKB",x.rxKB.toFixed(1)+" / "+x.txKB.toFixed(1)+" kB");
  let xi=null;try{xi=x.info?JSON.parse(x.info):null;}catch(e){}
  if(xi){set("xProg",(xi.v||"?")+(xi.c?" · "+xi.c:"")+(x.infoAgo>15?" ("+ago(x.infoAgo)+")":""));
   setLink("xAp",(xi.ap||"–")+(xi.cl!==undefined?" · "+xi.cl+" "+(xi.cl==1?"client":"clients"):""),xi.apIp?"http://"+xi.apIp+"/":"");   /* its page, on its own network */
   set("xSta",!xi.sta?"not set":xi.st==="ok"?xi.sta+" · "+xi.rssi+" dBm":xi.sta+" · "+"not connected",xi.sta&&xi.st!=="ok"?"warn":"");
   setLink("xIp",xi.sta&&xi.st==="ok"?"":"–",xi.sta&&xi.st==="ok"&&xi.ip?"http://"+xi.ip+"/":"");   /* its page on that network */
   set("xTemp",xi.t!==undefined?Number(xi.t).toFixed(1)+" °C":NO_TEMP);}   /* the ESP32's own sensor, in its PGN 143 (a XIAO program before 4 Nov 2026 sends none) */
  else{set("xProg","–");set("xAp","–");set("xSta","–");set("xIp","–");set("xTemp","–");}
  /* the WiFi bridge (22 Nov 2026): a program on the XIAO's own WiFi, for a tablet with no network cable; switched on on the XIAO's page */
  set("xBr",x.bridge===2?"the program is on the XIAO's WiFi"+" · "+x.brIn+" in / "+x.brOut+" out"+(x.brDrop?" · "+x.brDrop+" lost":"")
   :!xi||xi.br===undefined?"–"                              /* a XIAO program before 22 Nov 2026 does not say */
   :!xi.br?"off (the XIAO's page switches it on, WiFi tab)"
   :x.bridge===1?"on · standing by: a program is on the network cable"+(x.brIgn?" · "+x.brIgn+" from the WiFi not taken":"")
   :"on · no program on the XIAO's WiFi",x.bridge===2?(x.brDrop?"warn":"ok"):"");
  // the XIAO program must be the one of this firmware version (same number): a new XIAO has to be programmed first
  const tv=s.fw.slice(s.fw.lastIndexOf(" ")+1),bins="https://github.com/renatorgr/Boards/tree/main/Firmware/v"+tv+"_AiO_WEB/v"+tv+"_XIAO_ESP32_bin";
  $("g2Files").href=bins;
  let xn="",xnc="";
  if(x.port===0&&x.on&&xi&&xi.v&&xi.v!==tv){xn="The XIAO runs program "+xi.v+"; this firmware expects "+tv+". Update it on the XIAO's own page (its WiFi network, Firmware, Install from GitHub), or over USB-C with v"+tv+"_XIAO_ESP32C3_USB.bin / S3_USB.bin: ";xnc="warn";
   al.push("The XIAO runs program "+xi.v+", this firmware expects "+tv+": update it (see the XIAO card).");}
  const xe=$("xNote");xe.textContent=xn;xe.className="note "+xnc+(xn?"":" hidden");
  if(xn){const a=document.createElement("a");a.href=bins;a.target="_blank";a.rel="noopener";a.textContent="the files on GitHub";xe.appendChild(a);xe.appendChild(document.createTextNode("."));}
 }
 $("alert").textContent=al.join("\n");$("alert").classList.toggle("hidden",!al.length);   /* (after the XIAO card: its version warning) */
 renderMach(s.mach);
 renderGh();
 renderLock(s);
 const sp=s.fw.lastIndexOf(" ");set("fw",(sp>0?s.fw.slice(0,sp):s.fw)+", built "+(builtText(s.built)||s.built));set("target",s.target);
 set("cpu",s.cpuMhz?s.cpuMhz+" MHz · "+Number(s.cpuTemp).toFixed(1)+" °C (max "+Number(s.cpuTempMax).toFixed(1)+" °C)":"–",s.cpuHot?"warn":"");   /* the clock chosen in the IDE, the chip's temperature */
 set("fwSize",s.size?Math.round(s.size/1024)+" kB (max. "+Math.round(s.sizeMax/1024)+" kB)":"–");   /* the firmware's, as on the XIAO page */
 const pv=s.prev;set("prevFw",pv?pv.fw.split(" ")[0]+", built "+(builtText(pv.built)||pv.built):"none kept yet (kept from the next update on)");if(!busy)$("revert").disabled=!pv;
 if(b){set("bootWhy",(BW[b.why]||b.why)+(b.step?" · "+b.step:"")+(b.addr?" · "+b.addr:"")+(/other|unknown/.test(b.why)?" ("+b.srsr+")":""),/watchdog|crash/.test(b.why)?"bad":"");
  set("wdt",b.wdt?(b.wdtOff?"on until the next restart":"on (2 s)"):"off",b.wdt?"":"warn");}
}

// Buttons the module refuses while autosteer is engaged (data-lock "e"), or also while the tractor is moving ("m"; zWeb.ino
// answers 409): greyed out then, and a click does nothing. All of them, and those it refuses only then ("b"), while the
// receiver bridge is on (zWeb.ino takes only the bridge's own POSTs and a restart then; the bridge does not start during
// a TM171 calibration). Otherwise a running gyro calibration keeps its Stop button.
function renderLock(s){
 const st=s.steer||{},t=s.tm||{},eng=!!st.active,mov=!!st.moving,br=!!s.rxPass;
 const calStop=["starting","running","finishing"].includes(t.calib)&&t.calibKind!=="install";
 for(const b of document.querySelectorAll("[data-lock]")){const k=b.dataset.lock;
  b.classList.toggle("locked",br||(k!=="b"&&(eng||(mov&&k==="m"))&&!(b.id==="tmCalBtn"&&calStop)));}
 for(const p of document.querySelectorAll("[data-locknote]")){const k=p.dataset.locknote;
  const w=br?"Some buttons are greyed out while the receiver bridge is on (GPS tab): stop it there first.":k==="b"?"":eng?"Some buttons are greyed out while autosteer is on.":mov&&k==="m"?"Some buttons are greyed out while the tractor is moving.":"";
  p.textContent=w;p.classList.toggle("hidden",!w);}
}
document.addEventListener("click",e=>{const b=e.target.closest&&e.target.closest("button.locked,label.locked");if(b){e.preventDefault();e.stopImmediatePropagation();}},true);

// The machine module (zMachine.ino): s.mach only once the Teensy has heard it, then the tab stays.
// Any standard module: the official Machine_UDP_v5 (sections in its hello reply, no PGN 160), the sprayer module
// (PGN 160 and 161) or the seed drill module (PGN 237 with sections 1-64).
function renderMach(m){
 if(!m)return;
 $("navMach").classList.remove("hidden");
 set("mState",m.here?"sending":"silent",m.here?"ok":"bad");
 set("mIp",m.ip+(m.wifi?" · on the XIAO's WiFi":""));set("mAgo",ago(m.ago),m.here?"":"warn");
 set("mPkts",String(m.pkts));set("mBad",String(m.bad),m.bad?"warn":"");set("mPgn",m.lastPgn<0?"–":String(m.lastPgn));
 set("mHello",m.helloAgo<0?"none yet":ago(m.helloAgo)+" · "+m.helloN);$("mNoCrc").classList.toggle("hidden",!m.helloNoCrc);
 const have=m.secAgo>=0&&m.secAgo<5;
 set("mSecFrom",m.secAgo<0?"nothing yet":(m.secPgn===160||m.secPgn===237?"PGN "+m.secPgn:"hello reply")+", "+ago(m.secAgo),have?"":"warn");
 const box=$("mSec");machSecs(box,m.cmd,m.sec,have,m.secN);box.classList.toggle("old",m.secAgo>=0&&!have);
 // Sprayer card only while the module sends PGN 160: never heard, or not for 30 s while the module still talks
 // (a sprayer module set to no sensors, or another module): hidden. All silent: the last readings stay, in orange.
 const noSpray=m.sprayAgo<0||(m.here&&m.sprayAgo>=30);
 $("mSprayCard").classList.toggle("hidden",noSpray);
 if(noSpray)return;
 const old=m.sprayAgo>=5;
 set("mBar",fmt(m.bar,2," bar"),old?"warn":"");set("mFlow",fmt(m.lmin,2," L/min"),old?"warn":"");set("mTotal",fmt(m.total,1," L"),old?"warn":"");
 set("mMain",m.main?"on":"off",old?"warn":m.main?"ok":"");
 // PGN 161 (ISOBUS process data) comes with the 160: the rate while moving with the widths known, the target when set, the alarm bits
 const pd=m.pdAgo!==undefined&&m.pdAgo>=0;
 if(!pd){set("mRate","–");set("mAlarms","no PGN 161 from this module");set("mSprayAgo",ago(m.sprayAgo)+" · "+m.sprayN,old?"warn":"");}
 else{const op=m.pdAgo>=5;set("mRate",(m.rate>=0?fmt(m.rate,1," L/ha"):"–")+(m.target>=0?" · target "+fmt(m.target,0," L/ha"):""),op?"warn":"");
  const al=["low pressure","high pressure","flow too low","flow too high","flow with the sections closed"].filter((x,i)=>m.alarms&(1<<i));
  set("mAlarms",(al.length?al.join(", "):"none")+(op?" ("+ago(m.pdAgo)+")":""),al.length?"bad":op?"warn":"ok");
  set("mSprayAgo",ago(m.sprayAgo)+" · "+ago(m.pdAgo)+" · "+m.sprayN,old?"warn":"");}
}
// One numbered square per section (5, or up to 64 when the program or the module uses more, 8 per row; as
// many as the highest section used since the Teensy started, secN, so they do not shrink when all are off),
// coloured as AgOpenWeb colours its section buttons: green open, red closed, orange asked on but still
// closed, cyan asked off but still open. No word from the module yet: grey.
// cmd and sec: sections 1-64 as hex digits, section 1 = the lowest bit.
function hexBit(h,k){const i=h.length-1-(k>>2);return i>=0?(parseInt(h[i],16)>>(k&3))&1:0;}
function machSecs(box,cmd,sec,have,top){
 cmd=String(cmd||"0");sec=String(sec||"0");
 let n=Math.max(5,top||0);for(let k=n;k<64;k++)if(hexBit(cmd,k)|hexBit(sec,k))n=k+1;
 if(box.childElementCount!==n){box.textContent="";box.style.setProperty("--n",Math.min(n,8));
  for(let k=1;k<=n;k++){const e=document.createElement("span");e.textContent=k;box.appendChild(e);}}
 for(let k=0;k<n;k++){const a=hexBit(cmd,k),o=hexBit(sec,k),e=box.children[k];
  e.className=!have?"":a&&o?"s-on":!a&&!o?"s-off":a?"s-goingon":"s-goingoff";
  e.title="Section "+(k+1)+": "+(a?"asked on":"asked off")+(have?", "+(o?"open":"closed"):"");}
}

// The Teensy restarted (its time on went back, or another build runs): the whole page again from the
// module, on the same tab - a new firmware brings its own page, and every card, list and form starts afresh.
function reloadAfterRestart(msg,b){
 try{sessionStorage.setItem("tab",tab);if(msg)sessionStorage.setItem("fwMsg",msg);}catch(e){}
 if(PAGE_BUILT&&b&&b!==PAGE_BUILT)location.replace(location.pathname+"?b="+encodeURIComponent(b));   // another build: its page, never a kept copy
 else location.reload();
}
// PAGE_BUILT is when this page's own firmware was compiled (the compiler puts it in; empty in the simulator). When the
// firmware reports another build, this page is an old one: one a browser kept, or one that missed the restart. It is
// asked again at an address the browser has never seen (?b=<build>), so no kept copy can answer; if the page that
// comes is still the old one, a notice says how to reload it by hand.
// After an update or a restart asked from this page: has the module restarted? Its time on went back, or it is
// behind where it would be had it kept running (a restart asked seconds after start-up leaves it no room to go back).
let bootAt=0;
function restarted(up){return up<upBefore||up+2<upBefore+(Date.now()-bootAt)/1000;}
function pageStale(b){
 if(!PAGE_BUILT||!b||b===PAGE_BUILT)return false;
 const q="?b="+encodeURIComponent(b);
 if(location.search===q){$("stale").classList.remove("hidden");return false;}
 try{sessionStorage.setItem("tab",tab);}catch(e){}
 location.replace(location.pathname+q);return true;
}
async function pollStatus(){
 try{const s=await getJ("/api/status");if(s.error)throw 0;
  if(lastS&&(s.up+3<lastS.up||s.built!==lastS.built)){await crEnd();reloadAfterRestart(waitingBoot?"Updated. Running: "+s.fw+", built "+s.built+".":"",s.built);return;}
  if(pageStale(s.built))return;
  if(waitingBoot&&restarted(s.up)){waitingBoot=false;busy=false;$("prog").classList.add("hidden");fwButtons();
   fwMsg(("Updated. Running: "+s.fw+", built "+s.built+"."),"ok");}
  setOnline(true,!!(s.net&&s.net.aog));render(s);renderRpCmd();   /* the update command has the module's address */
 }catch(e){setOnline(false);renderRpCmd();}
}
function addLines(box,lines,withTime){
 const near=box.scrollTop+box.clientHeight>=box.scrollHeight-30;
 for(const l of lines){const d=document.createElement("div");d.className="ll";
  if(withTime){const t=document.createElement("span");t.className="t";t.textContent=dur(Math.floor(l.t/1000));d.appendChild(t);}
  const x=document.createElement("span");x.textContent=withTime?l.x:l;
  if(withTime&&/NO DATA|REFUSED|no dual|NOT detected|bad checksum|late|unplugged|silent|stopped|no GGA|dropped|OFF|WATCHDOG|CRASH|blocked|out of range|no whole|FROZEN/.test(l.x))x.className="warn";
  d.appendChild(x);box.appendChild(d);}
 while(box.childElementCount>400)box.removeChild(box.firstChild);
 if(near)box.scrollTop=box.scrollHeight;
}
async function pollLog(){
 if(logPaused)return;
 try{const j=await getJ("/api/log?after="+logAfter);if(j.error)return;
  if(j.next<=logAfter){logAfter=0;return;}           // the module restarted: read from the start
  addLines($("log"),j.lines,true);if(j.lines.length)logAfter=j.lines[j.lines.length-1].s;}catch(e){}
}
// ---- the GPS receiver (zReceiver.ino): what it is; the u-blox settings
const UBX_SEL=["rate","dyn"],UBX_CB=["hp","gga","vtg","gps","glo","gal","bds","qzss","sbas","inRtcm"],UBX_SIG=["gps","glo","gal","bds","qzss","sbas"],
 UBX_OTHER=["rmc","gsa","gsv","gll","gst","zda"];   /* sentences the Teensy does not use: not on the page, only named when the receiver sends them */
let gpsJ=null,ubxShown=-1,ubxAsked=false,uLocal=null,uLocalAt=0;
function uSay(t,c){uLocal=[t,c];uLocalAt=Date.now();set("uMsg",t,c);}   /* a message of this page, shown for 5 s */
// The GPS tab is asked by the loop, when the tab is shown and after a button: two questions can be on their way at once,
// and an answer older than the one drawn is dropped (it may be from before a restart, the receiver not identified since)
let gpsAsked=0,gpsDrawn=0;
async function pollGps(){const n=++gpsAsked;try{const j=await getJ("/api/gps");if(n<gpsDrawn)return;gpsDrawn=n;if(j.error)return;gpsJ=j;renderGps(j);renderRpCmd();}catch(e){if(n>gpsDrawn)gpsDrawn=n;}}   /* an older answer after a newer one, failed or not: dropped */
function ubxMsg(u){
 if(u.op==="read")return ["Reading from the receiver…",""];
 if(u.op==="write")return ["Writing to the receiver…",""];
 if(u.op==="ubx-on")return ["Switching the UBX output on…",""];
 switch(u.res){
  case "read":return ["Read from the receiver "+(u.readAgo>=0?ago(u.readAgo):"")+".","ok"];
  case "read-none":return ["The receiver did not answer (UBX output off on UART1?).","bad"];
  case "write":return ["Written to the receiver (RAM, BBR and flash) and read back.","ok"];
  case "write-ram":return ["Written to the receiver's RAM and BBR; the flash refused (lost without the backup battery).","warn"];
  case "write-nak":return ["The receiver refused the changes: nothing was changed.","bad"];
  case "write-none":return ["The receiver did not answer: the write was not confirmed.","bad"];
  default:return ["",""];}
}
function otherOn(id,v,names){      /* the receiver sends sentences the Teensy does not use (not on the page); every poll */
 const list=names.filter(n=>v&&v[n]>0).map(n=>n.toUpperCase());
 set(id,list.length?"Also on in the receiver (the Teensy does not use them):"+" "+list.join(", ")+".":"","warn");$(id).classList.toggle("hidden",!list.length);}
function fillUbx(u){
 const f=$("fu"),v=u.v||{};
 for(const n of UBX_SEL){const s=f[n];
  if(v[n]!==undefined){const val=String(v[n]);if(![...s.options].some(o=>o.value===val)){const o=document.createElement("option");o.value=val;o.textContent=n==="rate"?(1000/v[n]).toFixed(1)+" Hz":val;s.appendChild(o);}s.value=val;}
  s.disabled=v[n]===undefined;}
 for(const n of UBX_CB){const c=f[n];c.checked=!!v[n];c.disabled=v[n]===undefined||((n==="gga"||n==="vtg")&&v[n]>0);}
}
// a receiver's temperature row: a reading always shows (u-blox: UBX-MON-SYS, UM982: HWSTATUSA, polled every 10 s); without one
// (a receiver firmware that never answers, or that answers with no temperature) it reads just "not reported"
function tempText(v,st){if(v!==undefined)return v+" °C"+(st==="old"?" (old reading)":"");if(st==="zero"||st==="none")return NO_TEMP;if(st==="ask")return "asking…";return "–";}
function renderGps(j){
 const k=j.kind,asking=j.id==="wait"||j.id==="ask";
 set("gModel",j.model||(k==="um982"?"Unicore":asking&&j.talks?"asking…":"not identified"),j.model||k?"":"warn");
 set("gKind",k==="ublox"?"u-blox":k==="um982"?"Unicore":"–");
 set("gFw",j.fw||"–");set("gProt",j.prot||"–");set("gTemp",tempText(j.temp,j.tempSt));$("gProtT").classList.toggle("hidden",k!=="ublox");$("gProt").classList.toggle("hidden",k!=="ublox");   /* u-blox only */
 const um=k==="um982";                                  /* NMEA version: UM982 only, from its CONFIG (zReceiver.ino) */
 set("gNmea",um&&j.um&&j.um.nmea||"–");$("gNmeaT").classList.toggle("hidden",!um);$("gNmea").classList.toggle("hidden",!um);
 set("gId",!j.talks?"the receiver sends nothing":j.id==="done"?ago(j.idAgo):j.id==="none"?(j.hpr?"no answer (it sends HPR: Unicore)":"no answer"):"asking…",!j.talks||j.id==="none"?"warn":"");
 $("gUbxOn").classList.toggle("hidden",!(j.id==="none"&&!j.hpr&&j.talks));
 $("fu").classList.toggle("hidden",k!=="ublox");
 $("fm").classList.toggle("hidden",k!=="um982");
 $("gUm").classList.toggle("hidden",k!=="um982");   /* the UM982 console: a Unicore only, not while the receiver is not identified yet */
 renderCk(j);
 $("gIdent").disabled=ckBusy0(j);
 $("mHd").classList.toggle("hidden",k==="um982"&&!!((j.ck&&j.ck.umSingle)||(j.model&&j.model!=="UM982")));   /* one antenna: no heading setup */
 if(k==="um982")renderUm(j.um);
 if(k!=="ublox")return;
 const u=j.ubx;
 if(u.seq!==ubxShown&&!u.op){ubxShown=u.seq;fillUbx(u);}
 otherOn("uOther",u.v,UBX_OTHER);
 $("uRead").disabled=$("uWrite").disabled=!!u.op||ckBusy0(j);
 const m=uLocal&&Date.now()-uLocalAt<5000?uLocal:ubxMsg(u);set("uMsg",m[0],m[1]);
 if(!u.op&&u.readAgo<0&&!ubxAsked&&tab==="gps"&&!ckBusy0(j)){ubxAsked=true;gpsAct("act=read");}   /* read once, the first time the tab shows a u-blox */
}
async function gpsAct(body,say){
 say=say||uSay;
 try{const j=await getJ("/api/gps",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:body});
  if(!j.ok){say("Error"+": "+ptErr(j.error),"bad");return false;}
  uLocal=mLocal=null;ckLocal=[null,null];await pollGps();return true;}catch(e){say("No connection to the module.","bad");return false;}
}
let tsSeen=null;
function tsFill(s){$("tsMag").checked=!!s.mag;$("tsGyroErr").checked=!!s.gyroErr;$("tsSelfAdapt").checked=!!s.selfAdapt;$("tsStatus").checked=!!s.status;
 $("tsBoot").value=String(s.boot||0);$("tsAcc").value=(s.accGain/100).toFixed(2);$("tsMagG").value=(s.magGain/100).toFixed(2);
 tsRateSet(s.odr||0);}
// the rate list holds 25, 50 and 100 Hz; a rate read from the TM171 that is not in it is added "as read"
function tsRateSet(v){const sel=$("tsRate");if(!v){sel.value="25";return;}if(![...sel.options].some(o=>+o.value===v)){const o=document.createElement("option");o.value=v;o.textContent=v+" Hz (as read)";sel.appendChild(o);}sel.value=v;}
function renderTmSet(s){
 set("tsRateNow",s.rate+" Hz");set("tsInhibit",s.inhibit>=0?s.inhibit+" ms":"–");set("tsBaud",(s.baud?s.baud+" bps":"–")+(s.baudNow&&s.baudNow!==115200?" (Teensy listening at "+s.baudNow+")":""));
 const key=s.age>=0?s.sw+":"+s.accGain+":"+s.magGain+":"+s.odr+":"+(s.age<2?"n":"o"):null;
 if(s.age>=0&&key!==tsSeen&&(tsSeen===null||s.age<2)){tsSeen=key;tsFill(s);}
 let m="",cls="";
 if(s.pending)m="waiting for the TM171…";
 else if(s.odd){m="Settings received, but the layout is not recognised (switch word 0x"+(s.sw>>>0).toString(16)+", bytes "+(s.raw||"?")+"). Writing is disabled; use ImuAssistant instead, and send these bytes to the firmware's author.";cls="bad";}
 else if(s.age<0){m=s.noAnswer?"No reply from the TM171 (is the TX5 wire connected?)":"not read yet";cls=s.noAnswer?"warn":"";}
 else{m="Read "+(s.age<90?s.age+" s":Math.round(s.age/60)+" min")+" ago"+(s.ackAge>=0?". Last write acknowledged by the TM171 "+(s.ackAge<90?s.ackAge+" s":Math.round(s.ackAge/60)+" min")+" ago":"");cls=s.ackAge>=0&&s.ackAge<30?"ok":"";}
 if(!$("tsMsg").dataset.err)set("tsMsg",m,cls);
 $("tsWrite").disabled=!s.valid||s.pending;$("tsAog").disabled=!s.valid;$("tsRead").disabled=!!s.pending;
 for(const e of $("tmSetDet").querySelectorAll("input,select"))e.disabled=!s.valid;}   /* nothing read: nothing to choose from */
// the wheel IMU's last 5 minutes as one CSV file: /api/wimu gives the rows in pieces (zWheelImu.ino, zWeb.ino apiWimu)
$("wimuCsv").addEventListener("click",async()=>{
 const b=$("wimuCsv");b.disabled=true;set("wimuCsvNote","reading…");
 try{let from=0,lost=0;const parts=[];
  let cut=false;
  for(let i=0;i<60;i++){const r=await fetch("/api/wimu?from="+from,{cache:"no-store"});if(!r.ok)throw new Error("HTTP "+r.status);
   const t=await r.text(),nl=t.indexOf("\n"),next=nl>5?parseInt(t.slice(5,nl),10):NaN,body=nl<0?"":t.slice(nl+1);
   if(isNaN(next))throw new Error("not the module's answer");
   if(i>0&&next<from){cut=true;break;}   /* its rows end before the one asked for: the module restarted meanwhile */
   if(body&&i>0){const first=parseInt(body,10);if(first>from)lost+=first-from;}   /* rows the module's 5 minutes let go of meanwhile */
   if(body)parts.push(body);if(!body||!(next>from))break;from=next;}
  const n=parts.join("").split("\n").filter(x=>x).length;
  if(!n){set("wimuCsvNote","no rows yet","warn");return;}
  const d=new Date(),p=x=>String(x).padStart(2,"0"),name="wheel-imu-"+d.getFullYear()+p(d.getMonth()+1)+p(d.getDate())+"-"+p(d.getHours())+p(d.getMinutes())+".csv";
  const a=document.createElement("a");a.href=URL.createObjectURL(new Blob(["row,time_ms,was_deg,imu_deg,gps_deg,set_deg,speed_kmh,zero_deg,flags\n"].concat(parts),{type:"text/csv"}));
  a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),60000);
  set("wimuCsvNote",n+" rows saved in Downloads ("+name+")"+(lost?" · "+lost+" rows missing: the module's history moved on while it was read":"")+(cut?" · cut short: the module restarted while it was read":""),lost||cut?"warn":"ok");
 }catch(e){set("wimuCsvNote","not saved: "+e.message,"bad");}
 finally{b.disabled=false;}});
$("tsRead").addEventListener("click",()=>{tsSeen=null;delete $("tsMsg").dataset.err;tmCalPost("setread");});
$("tsAog").addEventListener("click",()=>{tsFill({mag:0,gyroErr:1,selfAdapt:1,status:1,boot:0,accGain:350,magGain:100,odr:25});set("tsMsg","Recommended settings loaded into the form, the same values for AgOpenWeb and AgOpenGPS (magnetometer off, GyroErrFilter 3.50, Self-Adapt 1.00, RPY + Status, 25 Hz, Auto boot). Click \"Write to TM171\" to apply.","warn");$("tsMsg").dataset.err="1";});
$("tsWrite").addEventListener("click",async()=>{
 if(!await ask("Write these settings to the TM171"+($("tsSave").checked?" and save them to its flash memory":"")+"?"))return;
 const n=id=>Math.round(parseFloat($(id).value)||0),rate=n("tsRate");
 const b="act=setwrite&mag="+(+$("tsMag").checked)+"&gyroErr="+(+$("tsGyroErr").checked)+"&selfAdapt="+(+$("tsSelfAdapt").checked)+"&status="+(+$("tsStatus").checked)+"&save="+(+$("tsSave").checked)
  +"&boot="+$("tsBoot").value+"&accGain="+Math.round(parseFloat($("tsAcc").value)*100)+"&magGain="+Math.round(parseFloat($("tsMagG").value)*100)+"&odr="+rate;
 delete $("tsMsg").dataset.err;tsSeen=null;
 try{const j=await getJ("/api/imu",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:b});
  if(!j.ok){set("tsMsg","Error"+": "+ptErr(j.error),"bad");$("tsMsg").dataset.err="1";}else set("tsMsg","Sent. Reading back…","");}
 catch(e){set("tsMsg","Cannot reach the module.","bad");$("tsMsg").dataset.err="1";}});
// The start direction test (zStartDir.ino): forward or reverse at a start, from the accelerometer; it only measures
function renderSdir(d,steering){
 const on=!!d.on;$("sdBtn").textContent=on?"Switch off":"Switch on";
 const ST={noData:"on · no IMU data",waitStill:"on · waiting: stand still 3 s",ready:"on · ready: drive off",measuring:"on · measuring this start…",truth:"on · waiting for the antennas' answer…"};
 set("sdSt",on?(ST[d.st]||"on"):"off",on&&d.st==="noData"?"warn":on&&d.st==="ready"?"ok":"");
 let t="–",c="";
 if(on&&d.raw!==undefined){   /* a TM171: its raw data output (TM171.ino tm171RawLoop) */
  if(d.rawCant){t="the TM171 does not answer: its raw data output needs the TX5 wire (pin 20)";c="bad";}
  else if(d.rawRefused){t="switched off again: roll-pitch-yaw fell to "+d.rpyRate+" Hz with it on. Switch the test off and on to try again.";c="bad";}
  else if(d.rawNoTake){t="the TM171 did not take its raw data output. Switch the test off and on to try again.";c="bad";}
  else if(d.raw)t="TM171 raw data "+d.rawRate+" Hz"+(d.rawOurs?" (on for this session)":"")+" · roll-pitch-yaw "+d.rpyRate+" Hz";
  else{t="switching the TM171's raw data output on…"+(steering?" (waits for autosteer off)":"");}}
 else if(on)t=d.rate+" Hz";
 else if(d.raw&&d.rawOurs){   /* switched off, the TM171 still sends it */
  if(d.rawNoTake){t="the TM171 did not switch its raw data output off: it goes off when the TM171 is powered off.";c="warn";}
  else t="switching the TM171's raw data output off…"+(steering?" (waits for autosteer off)":"");}
 if(on&&d.gyroN)t+=" · gyro in "+(d.gyro===1?"rad/s":d.gyro===2?"deg/s":"an unknown unit ("+d.gyroR+")");
 set("sdData",t,c);
 const n=d.n;
 set("sdN",n?n+" · along the IMU's forward axis "+d.fwd+" · against it "+d.rev+" · can't tell "+d.unk+(d.false?" · stopped again before 1.5 km/h "+d.false:""):"none yet");
 const cmp=d.same+d.opp;
 set("sdCmp",cmp?(d.opp===0?"all "+d.same+" the same way as the antennas":d.same===0?"all "+d.opp+" the other way round: the IMU's forward axis points back (it works)":d.same+" the same way, "+d.opp+" the other way round: it does not tell them apart yet")+(d.noTruth?" · "+d.noTruth+" with no answer from the antennas":""):d.noTruth?d.noTruth+" with no answer from the antennas (one antenna, or too short)":"none yet",cmp&&d.same&&d.opp?"warn":cmp?"ok":"");
 const l=d.last;
 if(!l)set("sdLast","–");
 else{const tr=l.truth===2?"antennas: waiting":l.truth>0?"antennas: forward":l.truth<0?"antennas: reverse":"antennas: no answer";
  set("sdLast",(l.dir>0?"along the IMU's forward axis":l.dir<0?"against the IMU's forward axis":"can't tell: "+l.why)+" · k "+fmt(l.k,2,"")+" (without the tilt "+fmt(l.k0,2,"")+") · tilt "+fmt(l.tilt,1,"°")+" · "+fmt(l.secs,1," s")+" · "+tr+" · "+ago(l.ago),l.dir&&(l.truth===1||l.truth===-1)?(l.dir===l.truth?"ok":""):"");}
}
$("sdBtn").addEventListener("click",async()=>{
 const on=$("sdBtn").textContent==="Switch on";
 try{const j=await getJ("/api/imu",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=startdir&on="+(on?1:0)});
  set("sdMsg",j.ok?(on?"Switched on.":"Switched off."):"Error"+": "+ptErr(j.error),j.ok?"ok":"bad");}
 catch(e){set("sdMsg","Cannot reach the module.","bad");}});
async function tmCalPost(act){
 try{const j=await getJ("/api/imu",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act="+act});
  if(!j.ok)set("tmCal","Error"+": "+ptErr(j.error),"bad");}catch(e){set("tmCal","Cannot reach the module.","bad");}}
$("rckRelearn").addEventListener("click",async()=>{
 if(!await ask("Learn the roll check again?\nOnly after moving the AiO box (the IMU) or an antenna on purpose. It forgets the saved difference and learns it again while you drive: some minutes RTK fixed, with some side slope."))return;
 try{const j=await getJ("/api/imu",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=rollrelearn"});
  set("rckNote",j.ok?"Learning again: drive some minutes RTK fixed, with some side slope.":"Error"+": "+ptErr(j.error),j.ok?"ok":"bad");}
 catch(e){set("rckNote","Cannot reach the module.","bad");}});
$("tmCalBtn").addEventListener("click",async()=>{
 const busy=$("tmCalBtn").textContent==="Stop";
 if(!busy&&!await ask("Calibrate the TM171 gyro?\nKeep the tractor parked for 20 s (the engine can stay running). Autosteer must be off."))return;
 tmCalPost(busy?"calibstop":"calib");});
$("tmFixBtn").addEventListener("click",async()=>{
 if(!await ask("Write the AgOpenGPS setup to the TM171?\nUART 115200, magnetometer off, GyroErrFilter 3.50, Self-Adapt 1.00, RPY + Status output, 25 Hz, Auto boot. Saved to the TM171's flash. Autosteer must be off."))return;
 tmCalPost("fixsetup");});
$("tmInstBtn").addEventListener("click",async()=>{
 if(!await ask("Run the TM171 new install calibration?\nKeep the tractor parked for about 20 s and do NOT cut power while it runs (SYD warns this can damage the TM171). It cannot be stopped once started. The result is saved to flash; switch the whole module off and on afterwards."))return;
 tmCalPost("install");});
$("gIdent").addEventListener("click",()=>{ubxAsked=false;ubxShown=-1;umAsked=false;umShown=-1;gpsAct("act=identify");});
$("gUbxOn").addEventListener("click",async()=>{if(await ask("Switch the UBX output of the receiver's UART1 on (u-blox only)? It is saved in the receiver."))gpsAct("act=ubxon");});
$("uRead").addEventListener("click",()=>gpsAct("act=read"));
$("fu").addEventListener("submit",async e=>{e.preventDefault();
 if(!gpsJ||!gpsJ.ubx)return;
 const f=$("fu"),v=gpsJ.ubx.v||{},p=new URLSearchParams();p.set("act","write");const ch=[];
 for(const n of UBX_SEL){if(v[n]===undefined||f[n].disabled)continue;const nv=Number(f[n].value);if(nv!==v[n]){p.set(n,String(nv));ch.push(n);}}
 for(const n of UBX_CB){if(v[n]===undefined||f[n].disabled)continue;if(f[n].checked!==!!v[n]){p.set(n,f[n].checked?"1":"0");ch.push(n);}}
 if(!ch.length){uSay("Nothing changed.","");return;}
 let q=("Write "+ch.length+(ch.length===1?" change":" changes")+" to the receiver?");
 if(ch.some(n=>UBX_SIG.includes(n)))q+="\n\n"+"Changing the constellations restarts the receiver's GNSS: RTK is lost for a few seconds.";
 if(p.get("inRtcm")==="0")q+="\n\n"+"Without RTCM3 corrections the receiver gets no RTK.";
 if(!await ask(q))return;
 gpsAct(p.toString());});
// ---- the UM982 settings (zReceiver.ino)
const UM_SEL=["rate","mode","rtkTo","sbas","hdMode"],UM_NUM=["hdLen","hdTol","hdOff","ptOff"],
 UM_MSG=["ksxt"],UM_SYSN=["gps","glo","gal","bds","qzss"],
 UM_OTHER=["rmc","gsa","gsv","gst","zda","ths"];   /* messages the Teensy does not use: not on the page, only named when the UM982 sends them */
let umShown=-1,umAsked=false,mLocal=null,mLocalAt=0;
function mSay(t,c){mLocal=[t,c];mLocalAt=Date.now();set("mMsg",t,c);}   /* a message of this page, shown for 5 s */
function hz(ms){const f=1000/ms;return (f>=1?String(Math.round(f*10)/10):f.toFixed(2))+" Hz";}
function umMsg(u){
 if(u.op==="read")return ["Reading from the receiver…",""];
 if(u.op==="write")return ["Writing to the receiver…",""];
 const f=(u.fail||[]).length?" "+"Refused:"+" "+u.fail.join("; "):"";
 switch(u.res){
  case "read":return ["Read from the receiver "+(u.readAgo>=0?ago(u.readAgo):"")+".","ok"];
  case "read-none":return ["The UM982 did not answer CONFIG.","bad"];
  case "write":return ["Written to the UM982 (SAVECONFIG) and read back.","ok"];
  case "write-part":return [("Partly written: "+u.okN+" of "+u.cmds+" commands taken (SAVECONFIG done).")+f,"warn"];
  case "write-nosave":return ["Changed, but SAVECONFIG was not confirmed: lost at a power off."+f,"warn"];
  case "write-none":return ["The UM982 took no command: nothing was changed."+f,"bad"];
  default:return ["",""];}
}
function fillUm(u){
 const f=$("fm"),v=u.v||{};
 for(const n of UM_SEL){const s=f[n],has=v[n]!==undefined;
  if(has){const val=String(v[n]);if(![...s.options].some(o=>o.value===val)){const o=document.createElement("option");o.value=val;
   o.textContent=n==="rate"?hz(v[n]):n==="rtkTo"?val+" s":n==="sbas"?"other (see the answers)":val;s.appendChild(o);}}
  s.querySelector('option[value=""]').hidden=has;s.value=has?String(v[n]):"";}
 f.hdLen.value=v.hdLen>0?String(v.hdLen):"";f.hdTol.value=v.hdLen>0&&v.hdTol!==undefined?String(v.hdTol):"";
 f.hdOff.value=v.hdOff!==undefined?String(v.hdOff):"";f.ptOff.value=v.ptOff!==undefined?String(v.ptOff):"";
 f.hdOff.placeholder=f.ptOff.placeholder=v.hdOff===undefined?"–":"";
 for(const n of UM_MSG){const c=f[n];c.checked=v[n]>0;c.dataset.na=v[n]===undefined?"1":"";}
 for(const n of UM_SYSN){const c=f[n];c.checked=v[n]===1;c.dataset.na=v[n]===undefined?"1":"";}
 $("mRateWarn").classList.toggle("hidden",!(v.rate!==undefined&&(v.vtg!==v.rate||v.hpr!==v.rate)));
 const kx=v.ksxt>0&&v.ksxt!==100;   /* a KSXT at another rate: "Write to the receiver" sets it to 10 Hz */
 set("mKsxtWarn",kx?("The KSXT comes at "+hz(v.ksxt)+": writing sets it to 10 Hz."):"","warn");$("mKsxtWarn").classList.toggle("hidden",!kx);
}
function umInfo(u){            /* the read-only part, every poll */
 const port=u.port>0?"COM"+u.port:"";
 set("mPortName",port||"–");
}
function renderUm(u){
 if(!u)return;
 if(u.seq!==umShown&&!u.op){umShown=u.seq;fillUm(u);}
 umInfo(u);
 otherOn("mMsgOther",u.v,UM_OTHER);
 const dis=!!u.op||u.readAgo<0;
 for(const e of $("fm").elements)if(e.name)e.disabled=dis||e.dataset.na==="1";
 $("mRead").disabled=!!u.op||ckBusy0(gpsJ);$("mWrite").disabled=dis||ckBusy0(gpsJ);
 const m=mLocal&&Date.now()-mLocalAt<5000?mLocal:umMsg(u);set("mMsg",m[0],m[1]);
 if(!u.op&&u.readAgo<0&&!umAsked&&tab==="gps"&&!ckBusy0(gpsJ)){umAsked=true;gpsAct("act=umread",mSay);}   /* read once, the first time the tab shows a UM982 */
}
$("mRead").addEventListener("click",()=>gpsAct("act=umread",mSay));
$("fm").addEventListener("submit",async e=>{e.preventDefault();
 if(!gpsJ||!gpsJ.um)return;
 const f=$("fm"),u=gpsJ.um,v=u.v||{},p=new URLSearchParams();p.set("act","umwrite");const ch=[];
 for(const n of UM_SEL){const s=f[n];if(s.disabled||s.value==="")continue;const nv=Number(s.value);if(nv!==v[n]){p.set(n,String(nv));ch.push(n);}}
 if(!ch.includes("rate")&&v.rate!==undefined&&(v.vtg!==v.rate||v.hpr!==v.rate)){p.set("rate",String(v.rate));ch.push("rate");}
 const val=n=>f[n].value.trim(),bad=n=>val(n)!==""&&!f[n].checkValidity();
 for(const n of UM_NUM)if(bad(n)){mSay("Value out of range."+" ("+n+")","bad");f[n].focus();return;}
 const len=val("hdLen"),tol=val("hdTol"),curLen=v.hdLen>0?String(v.hdLen):"",curTol=v.hdLen>0&&v.hdTol!==undefined?String(v.hdTol):"";
 if(!f.hdLen.disabled&&(len!==curLen||(len!==""&&tol!==curTol))){
  if(len===""){if(v.hdLen>0){p.set("hdLen","0");ch.push("hdLen");}}
  else{p.set("hdLen",len);p.set("hdTol",tol||"3");ch.push("hdLen");}}
 const off=val("hdOff"),pt=val("ptOff"),curOff=v.hdOff!==undefined?String(v.hdOff):"",curPt=v.ptOff!==undefined?String(v.ptOff):"";
 if(!f.hdOff.disabled&&(off!==curOff||pt!==curPt)&&(off!==""||pt!=="")){p.set("hdOff",off||"0");p.set("ptOff",pt||"0");ch.push("hdOff");}
 for(const n of UM_MSG.concat(UM_SYSN)){const c=f[n];if(c.disabled)continue;const sys=UM_SYSN.includes(n),on=sys?v[n]===1:v[n]>0;
  if(c.checked!==on||(!sys&&c.checked&&v[n]!==100)){p.set(n,c.checked?(sys?"1":"100"):"0");ch.push(n);}}   /* the KSXT at 10 Hz (KSXT 0.1) */
 if(!ch.length){mSay("Nothing changed.","");return;}
 let q=("Write "+ch.length+(ch.length===1?" change":" changes")+" to the UM982 (and SAVECONFIG)?");
 if(ch.some(n=>UM_SYSN.includes(n))||ch.includes("mode"))q+="\n\n"+"Changing the constellations or the working mode can lose RTK for a few seconds.";
 if(ch.includes("hdLen")&&p.get("hdLen")!=="0")q+="\n\n"+"With a wrong distance between the antennas, the UM982 gives no heading.";
 if(!await ask(q))return;
 gpsAct(p.toString(),mSay);});
async function pollUm(){
 try{const j=await getJ("/api/um982?after="+umAfter);if(j.error)return;
  if(j.next<=umAfter){umAfter=0;return;}
  addLines($("umOut"),j.lines,false);umAfter=j.next-1;}catch(e){}
}
// ---- the receiver check (zRxCheck.ino): the data at 460800, the baud rate, what the Teensy needs, the AgOpenGPS settings
const CK_N={ubxIn:"UBX in on UART1",rtcmIn:"RTCM3 in on UART1",ubxOut:"UBX out on UART1",nmeaOut:"NMEA out on UART1",gga:"GGA on UART1",vtg:"VTG on UART1",
 rate:"time between measurements",navRate:"measurements per solution",baud1:"UART1 baud rate",rtcmOut2:"RTCM3 out on UART2",baud2:"UART2 baud rate",
 relpos:"RELPOSNED on UART1",rtcmIn2:"RTCM3 in on UART2"},
 CK_BOOL=["ubxIn","rtcmIn","ubxOut","nmeaOut","rtcmOut2","rtcmIn2"];
let ckLocal=[null,null],ckLocalAt=[0,0];
const ckBusy0=j=>!!(j&&j.ck&&j.ck.op&&j.ck.port===0);     /* the check has the receiver on Serial7: the GPS tab's reads wait */
function ckName(id){const m=/^r(\d+)$/.exec(id);if(m){const n=m[1]==="4072"?"4072.0":m[1];return ("RTCM "+n+" on UART2");}return (CK_N[id]||id);}
function ckVal(id,v){
 if(CK_BOOL.includes(id))return (v?"on":"off");
 if(id==="rate")return v+" ms";
 if(id==="baud1"||id==="baud2")return v+" baud";
 if(id==="navRate")return String(v);
 return v>0?(v===1?"on":("on, 1 in "+v)):"off";}
const hz10=x=>(x/10).toFixed(x%10?1:0)+" Hz";   /* (no line break before "Hz") */
function ckSay(port,t,c){ckLocal[port]=[t,c];ckLocalAt[port]=Date.now();set("ck"+port+"Msg",t,c);}
function ckHealth(id,p){
 if(!p.on||p.health==="wait"){set(id,"–");return;}
 if(p.health==="ok")pill(id,"valid"+" · "+(p.good+" in 5 s")+(p.at&&p.at!==460800?" (at "+p.at+" baud for now)":""),"ok");
 else if(p.health==="junk")pill(id,"wrong baud rate","bad");
 else pill(id,"nothing arriving","warn");}
// the UM982 (zReceiver.ino's read): GGA, VTG and HPR at 10 Hz on the Teensy's port, that port at 460800
function umNeed(u,single){
 if(!u||u.readAgo<0)return null;
 const v=u.v||{},miss=[];
 for(const n of single?["gga","vtg"]:["gga","vtg","hpr"])if(v[n]!==100)miss.push(n.toUpperCase()+" "+"at 10 Hz");
 const b=u.port>0?(u.baud||{})["COM"+u.port]:0;
 if(b&&b!==460800)miss.push("port at 460800");
 return miss;}
function ckMsgText(c,p,port,um){
 if(c.op&&c.port===port){
  if(c.op==="scan")return [("Finding the baud rate: "+c.baudTry+" baud…"),""];
  if(c.op==="baud")return ["Changing the receiver's baud rate…",""];
  if(c.op==="load")return [c.msgs?("Loading: message "+(c.msg+1)+" of "+c.msgs+"…"):"Loading the commands into the UM982…",""];
  if(c.op==="dump")return [("Reading all the settings: "+c.dumpRead+" read, "+c.dumpN+" differ from the factory defaults…"),""];
  return [c.msgs?("Comparing with the AgOpenGPS settings: "+(c.msg+1)+" of "+c.msgs+"…"):"Checking…",""];}
 const out=[];let cls="";
 const kn={ublox:"u-blox",unicore:"Unicore",nmea:"NMEA"}[p.foundKind]||"";
 const boot=p.boot==="scan"&&p.baud!=="baud-ok"?"At start-up: ":"";
 if(p.scan==="found"){out.push(boot+("the receiver answers at "+p.found+" baud ("+kn+")."));
  if(p.found!==460800){out.push(p.at===p.found?"The port stays at that speed for now: the AgOpenGPS settings, once loaded, set 460800. Or press «Set to 460800 and save».":"The Teensy needs 460800: press «Set to 460800 and save».");cls="warn";}}
 if(p.scan==="notfound"){out.push(boot+"no baud rate gave valid data: nothing connected, a silent receiver, or TX / RX swapped.");cls="bad";}
 if(p.baud==="baud-ok"){out.push("The receiver is at 460800 baud now.");cls="ok";}
 if(p.baud==="baud-fail"){out.push(("No valid data at 460800 after the change: is the receiver still at "+p.found+" baud?"));cls="bad";}
 if(p.chk==="noanswer"){out.push("The receiver did not answer the check (UBX output off on UART1?).");cls="bad";}
 const tot=p.loadTotal,ok=p.loadOk+p.loadRam,w=um?"commands":"messages";
 if(p.load==="loaded"){out.push(("AgOpenGPS settings loaded ("+p.loadFile+"): "+ok+" of "+tot+" "+w+" taken"+(p.loadRam?", "+p.loadRam+" in RAM and BBR only":"")+"."));cls="ok";}
 if(p.load==="load-part"){out.push(("AgOpenGPS settings partly loaded ("+p.loadFile+"): "+ok+" of "+tot+" "+w+" taken, "+p.loadNak+" refused, "+p.loadNone+" not answered"+(um&&p.loadNak+p.loadNone===0?", SAVECONFIG not confirmed":"")+"."));cls="warn";}
 if(p.load==="load-fail"){out.push(("The AgOpenGPS settings were not loaded ("+p.loadFile+"): the receiver did not take them."));cls="bad";}
 if(p.dump==="dumped"){out.push(("All settings read: "+p.dumpN+" of "+p.dumpRead+" differ from the factory defaults")+(p.dumpFull?" (more than the Teensy keeps: the file is incomplete).":"."));cls=p.dumpFull?"warn":"ok";}
 if(p.dump==="dump-fail"){out.push("The settings could not all be read: the receiver refuses the all-items key of UBX-CFG-VALGET.");cls="bad";}
 if(p.dump==="noanswer"){out.push("The receiver did not answer the read of all its settings (UBX output off on UART1?).");cls="bad";}
 if([p.scan,p.baud,p.chk,p.load,p.dump].includes("stopped")){out.push("Stopped: the program (AgIO) took the receiver, or the GPS2 port changed.");cls="warn";}
 return [out.join(" "),cls];}
function renderCk(j){
 const c=j.ck;if(!c)return;
 const ublox=j.kind==="ublox",um=j.kind==="um982";
 for(const port of [0,1]){
  const p=c.ports[port],id="ck"+port;
  if(port===1){$("ck1").classList.toggle("hidden",!p.on);if(!p.on)continue;set("ck1Model",p.model||"–");set("ck1Temp",tempText(p.temp,p.tempSt));}
  ckHealth(id+"Data",p);
  const fast=p.health==="ok"&&Math.abs(p.hz[0]-100)>5?"warn":"";
  if(port===0){const n=["GGA","VTG","HPR"].slice(0,um||p.hz[2]?3:2),hzs=n.map((x,i)=>p.hz[i]);
   set(id+"Hz",p.health!=="ok"?"–":hzs.every(x=>x===hzs[0])?n.join(", ")+": "+hz10(hzs[0]):n.map((x,i)=>x+" "+hz10(hzs[i])).join(" · "),fast);}
  else set(id+"Hz",p.health!=="ok"?"–":p.hz[0]?"RELPOSNED "+hz10(p.hz[0]):p.hz[1]?"NMEA "+hz10(p.hz[1])+", no RELPOSNED":"nothing counted yet",p.health==="ok"&&!p.hz[0]?"warn":fast);
  // the firmware its AgOpenGPS settings are made for (F9P: HPG 1.13, AOGConfigOMatic's; X20P: HPG 2.11 or 2.12, X20P.txt): another
  // one in orange; on an F9P in red, with where to download HPG 1.13
  const fwBad=p.fwSt==="older"||p.fwSt==="newer",f9p=/F9P/.test(p.model||"");
  set(port===0?"gFw":id+"Fw",(port===0&&j.fw)||p.fw||"–",p.fwSt==="same"?"ok":fwBad?(f9p?"bad":"warn"):"");   /* the first receiver's: in the GPS receiver card */
  $(id+"FwNote").classList.toggle("hidden",!(fwBad&&f9p));
  if(port===0)set("ck0Note","Baud rate checked at start-up (460800). AgOpenGPS settings: "+(!ublox&&!um?"–":um?"AOGConfigOMatic (lansalot).":!p.set?"none for this receiver (ZED-F9P and ZED-X20P only).":p.file==="X20P.txt"?"X20P.txt, from a working ZED-X20P, for firmware "+p.setFw+".":"AOGConfigOMatic (lansalot) "+p.file+", for F9P firmware "+p.setFw+".")+" Change only with autosteer off.");
  // what the Teensy needs: u-blox from its keys, the UM982 from the GPS tab's read
  // values read: the wrong ones first (orange), the right ones below in a closed list
  const ub=port===1||ublox,list=[],bad=[];let miss=null;
  if(ub&&p.essAgo>=0){miss=[];
   for(const e of p.ess){const good=e.st===1&&e.v===e.want;if(!good)miss.push(ckName(e.id));
    (good?list:bad).push((good?"✓ ":e.st===2?"? ":"✗ ")+ckName(e.id)+": "+(e.st===1?ckVal(e.id,e.v):e.st===2?"unknown to the receiver":"not read")+(good||e.st===2?"":" — AgOpenGPS: "+ckVal(e.id,e.want)));}}
  if(port===0&&um)miss=umNeed(j.um,c.umSingle);
  set(id+"Need",miss===null?(ub||um?"not checked yet":"–"):miss.length?"missing:"+" "+miss.join(", "):"all good",miss===null?"":miss.length?"bad":"ok");
  $(id+"Vals").classList.toggle("hidden",!list.length&&!bad.length);
  $(id+"Bad").textContent=bad.join("\n");$(id+"Bad").classList.toggle("hidden",!bad.length);
  $(id+"Det").classList.toggle("hidden",!list.length);$(id+"List").textContent=list.join("\n");
  $(id+"OkSum").textContent=("Correct ("+list.length+")");
  // the AgOpenGPS settings: u-blox (F9P, X20P) compared key by key, the UM982 command by command
  let ago="–",agoC="";
  if(ub){if(!p.set)ago="none for this receiver";
   else if(p.cmpAgo>=0){ago=(p.same+" the same, "+p.diff+" different"+(p.unk?", "+p.unk+" not compared":""))+" ("+p.file+")";agoC=p.diff||p.unk?"warn":"ok";}
   else ago="not compared";}
  let differs=ub&&p.set&&p.cmpAgo>=0&&(p.diff>0||p.unk>0);
  if(port===0&&um&&document.activeElement!==$("ck0Um")&&Date.now()-ckUmAt>3000)$("ck0Um").value=c.umSingle?"s":"d";   /* the setting */
  if(!ub&&um){const s=$("ck0Um").value==="s",cmds=s?c.um982s:c.um982d,mask=s?p.umS:p.umD;
   const HM=/^CONFIG HEADING (FIXLENGTH|VARIABLELENGTH|STATIC|LOWDYNAMIC|TRACTOR)$/i,   /* one heading mode at a time: */
    gone=cmds.map((x,i)=>HM.test(x)&&cmds.slice(i+1).some(y=>HM.test(y)));             /* the file's TRACTOR is replaced by its VARIABLELENGTH */
   if(p.umListed){const tot=cmds.filter((x,i)=>!gone[i]).length,n=cmds.filter((x,i)=>!gone[i]&&mask&(1<<i)).length;
    ago=(n+" of "+tot+" in the receiver");agoC=n===tot?"ok":"warn";differs=n<tot;}
   else ago="not read";
   $("ck0CmdList").textContent=cmds.map((x,i)=>(gone[i]?"– ":p.umListed&&mask&(1<<i)?"✓ ":"· ")+x+(gone[i]?" "+"(replaced by the next one)":"")).join("\n");}
  set(id+"Ago",ago,agoC);
  if(port===0){for(const e of ["ck0Um","ck0UmNote","ck0Cmd"])$(e).classList.toggle("hidden",!um);}
  const w=p.health==="junk"?(p.bytes+" bytes in 5 s with nothing valid at 460800 baud: the receiver is at another baud rate (or has other settings, or is wired wrong)."):
   miss&&miss.length?"The receiver lacks settings the Teensy needs. «Load the AgOpenGPS settings» sets them.":"";
  set(id+"Warn",w,"bad");$(id+"Warn").classList.toggle("hidden",!w);
  // the buttons: "set to 460800" when the start-up search found another speed; "load" when something is not as AgOpenGPS wants
  const busy=!!c.op,canLoad=port===1?p.set:(ublox&&p.set)||um;
  $(id+"Check").disabled=busy||p.health==="junk"||(port===0&&!ublox&&!um)||(ub&&!p.set);
  $(id+"Check").textContent=ub&&p.set&&p.file==="X20P.txt"?"Compare with X20P.txt":"Compare with AOGConfigOMatic";
  $(id+"Baud").classList.toggle("hidden",!(p.scan==="found"&&p.found!==460800));$(id+"Baud").disabled=busy;
  $(id+"Load").classList.toggle("hidden",!(canLoad&&((miss&&miss.length)||differs)));
  $(id+"Load").disabled=busy||p.health==="junk";
  const m=ckLocal[port]&&Date.now()-ckLocalAt[port]<5000?ckLocal[port]:ckMsgText(c,p,port,port===0&&um);set(id+"Msg",m[0],m[1]);
 }
}
const ckAct=(port,act,extra)=>gpsAct("act=ck"+act+"&port="+port+(extra||""),(t,c)=>ckSay(port,t,c));
async function ckLoad(port){
 const j=gpsJ;if(!j||!j.ck)return;const p=j.ck.ports[port];
 if(port===0&&j.kind==="um982"){
  const s=$("ck0Um").value==="s",n=(s?j.ck.um982s:j.ck.um982d).length,f=s?"ConfigUM982S.txt":"ConfigUM982D.txt";
  if(await ask(("Load the AgOpenGPS settings into the UM982 ("+(s?"one antenna":"two antennas")+")?\n\nAOGConfigOMatic "+f+": "+n+" commands, one at a time, then SAVECONFIG (kept after a power off). They replace the receiver's settings these commands change. The GPS can drop out for a few seconds.")))ckAct(0,"load","&um="+(s?"s":"d"));
  return;}
 let q=("Load the AgOpenGPS settings into the receiver?\n\nAOGConfigOMatic "+p.file+" ("+p.role+"): "+p.keys+" settings, written to the receiver's RAM, BBR and flash (kept after a power off). They replace its current settings: rate, constellations, messages and ports. The GPS can drop out for a few seconds.");
 if(p.fwSt&&p.fwSt!=="same")q+="\n\n"+("These settings are for firmware "+p.setFw+"; the receiver has "+p.fw+".");
 if(await ask(q))ckAct(port,"load");}
for(const port of [0,1]){
 $("ck"+port+"Check").addEventListener("click",()=>ckAct(port,"check"));
 $("ck"+port+"Baud").addEventListener("click",async()=>{const p=gpsJ&&gpsJ.ck&&gpsJ.ck.ports[port];if(!p)return;
  const uni=port===0&&p.foundKind!=="ublox",ubx=p.foundKind!=="unicore";
  let q=("Set the receiver to 460800 baud and save? It is at "+p.found+" baud.");
  if(ubx)q+="\n\n"+"u-blox: the UART1 speed is written to all the receiver's layers (RAM, BBR and flash).";
  if(uni)q+="\n\n"+"Unicore: CONFIG COM1, COM2 and COM3 460800, then SAVECONFIG.";
  if(await ask(q+"\n\n"+"Only with autosteer off: the GPS stops for a few seconds."))ckAct(port,"baud");});
 $("ck"+port+"Load").addEventListener("click",()=>ckLoad(port));
}
let ckUmAt=0;
$("ck0Um").addEventListener("change",async()=>{     /* UM982 antennas: a setting (Settings block), also the AgOpenGPS file */
 ckUmAt=Date.now();if(gpsJ)renderCk(gpsJ);
 try{const j=await getJ("/api/settings",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"umSingle="+($("ck0Um").value==="s"?1:0)});
  if(!j.ok)ckSay(0,"Error"+": "+ptErr(j.error),"bad");else await pollGps();}catch(e){ckSay(0,"No connection to the module.","bad");}});
// ---- the receiver bridge (zRxPass.ino): u-center on a PC talks to the receiver through the module
let rpJ=null,rpLocal=null,rpLocalAt=0,rpAsked=0,rpDrawn=0,rpSpeedBusy=0;
function rpSay(t,c){rpLocal=[t,c];rpLocalAt=Date.now();set("rpMsg",t,c);}
const rpKB=n=>n<10240?n+" B":Math.round(n/1024)+" kB";
async function pollRp(){const n=++rpAsked;try{const j=await getJ("/api/rxpass");if(n<rpDrawn)return;rpDrawn=n;if(j.error)return;rpJ=j;renderRp(j);}catch(e){if(n>rpDrawn)rpDrawn=n;}}   /* an older answer after a newer one, failed or not: dropped */
function renderRp(j){
 const on=!!j.on;
 for(const e of document.querySelectorAll(".rpIp"))e.textContent=lastS&&lastS.ip||"the module's address";
 $("rpStart").classList.toggle("hidden",on);$("rpStop").classList.toggle("hidden",!on);$("rpPort").disabled=on;
 if(on){
  $("rpPort").value=String(j.port);
  if(document.activeElement!==$("rpSpeed"))$("rpSpeed").value=String(j.rawBaud);
  set("rpState","ON, "+(j.port===1?"GPS2":"GPS")+" port: steering off, no GPS to the program","warn");
  set("rpPc",j.conn?j.peer+" · "+(j.mode==="rfc2217"?"COM port program (RFC 2217, port "+j.portRfc+")":"TCP (port "+j.portRaw+")"):"waiting for u-center (port "+j.portRaw+" or "+j.portRfc+")",j.conn?"ok":"");
  set("rpBaud",j.baud+" baud"+(j.speeds?" · changed "+j.speeds+"× by the PC":""));
  set("rpBytes",rpKB(j.toRx)+" to the receiver · "+rpKB(j.toPc)+" back"+(j.refused?" · "+j.refused+" other PC(s) turned away":""));
  set("rpLeft","after "+Math.ceil(j.leftS/60)+" min more with nothing from the PC");
 }else{
  const why=$("rpPort").value==="1"?j.why2:j.why;
  set("rpState",why?"off: "+why:"off",why?"warn":"");
  for(const id of ["rpPc","rpBaud","rpBytes","rpLeft"])set(id,"–");
 }
 if(rpLocal&&Date.now()-rpLocalAt<5000)set("rpMsg",rpLocal[0],rpLocal[1]);else set("rpMsg","");
 renderRpCmd();
}
// the update command for u-blox's ubxfwupdate, as it worked on 13 Dec 2026 (X20P HPG 2.11 to 2.12 in 38 s): straight on port 2218
// (it asks the module for each speed change, GET /goform/setPortConfig in zWeb.ino), safe boot and training (-s 1 -t 1: without them
// the update stops at "Failed flash retention"), chip erase, restart at the end. Its folder and Downloads through cmd's own variables.
const RP_FILES={x20p:"UBX_20_HPG212.5c1b96e8ee887898483da8b094ad196c.bin",f9p:"UBX113.bin"};
let rpFileFor=null,rpFileEdited=false,rpWhereFor=null,rpCmdParts=null;
function rpRx(){            /* the receiver on the chosen port: "x20p", "f9p", "um982" or "" (not identified) */
 const g=gpsJ;if(!g)return "";
 const p1=$("rpPort").value==="1",m=p1?(g.ck&&g.ck.ports&&g.ck.ports[1]&&g.ck.ports[1].model)||"":g.model||"";
 return /X20P/.test(m)?"x20p":/F9P|^u-blox F9$/.test(m)?"f9p":!p1&&g.kind==="um982"?"um982":"";}   /* "u-blox F9": hardware 00190000 without MOD= */
// The card closed when nothing needs it: every receiver already on the firmware this card would install (F9P: HPG 1.13,
// X20P: HPG 2.12 or newer) or a UM982 (not u-blox's). Open with a receiver on another firmware, an unknown u-blox, or the
// bridge on. It opens or closes by itself only when that changes: a tap on its line stays until then.
const RP_NEWEST={x20p:212};let rpFoldKey="";
function rpHpg(fw){const m=/HPG\s*(\d+)\.(\d+)/.exec(fw||"");return m?parseInt(m[1],10)*100+parseInt(m[2],10):0;}   /* "HPG 1.13" -> 113 */
function rpFold(){
 const g=gpsJ,c=g&&g.ck&&g.ck.ports||[];let key="",txt="Checking the receiver's firmware…",cls="";
 if(rpJ&&rpJ.on){key="on";txt="Bridge on.";}
 else if(g&&g.kind==="um982"){key="ok:um982";txt="UM982: u-blox's update program does not update it (the bridge still lets a program on the PC look at it).";}
 else if(g){
  const rx=[["GPS",g.model||"",g.fw||(c[0]&&c[0].fw)||""]];
  if(c[1]&&c[1].on)rx.push(["GPS2",c[1].model||"",c[1].fw||""]);
  const ok=[],bad=[];let unk=false;
  for(const [port,m,fw] of rx){
   const v=rpHpg(fw),x20=/X20P/.test(m),f9=/F9P|^u-blox F9$/.test(m),name=x20?"ZED-X20P":f9?"ZED-F9P":m,at=rx.length>1?" ("+port+" port)":"";
   if(!m)continue;   /* not identified yet: wait for it */
   if(!x20&&!f9||!v){unk=true;continue;}   /* another receiver, or its firmware not readable as HPG x.yy */
   if(x20?v>=RP_NEWEST.x20p:v===113)ok.push(fw+" on the "+name+at);
   else bad.push(fw+" on the "+name+at+": "+(x20?"HPG 2.12 is out":"AgOpenGPS uses HPG 1.13"));}
  if(bad.length){key="bad:"+bad.join("|");txt=bad.join("; ")+". The update command is below.";cls="warn";}
  else if(unk){key="unk:"+rx.map(r=>r.join(" ")).join("|");txt="Receiver or firmware not identified: the bridge and the update command.";}
  else if(ok.length===rx.length){key="ok:"+ok.join("|");txt=ok.join(", ")+": the right firmware, nothing to update.";cls="ok";}}
 set("rpSum",txt,cls);
 if(key&&key!==rpFoldKey){rpFoldKey=key;$("rpDet").open=key.slice(0,3)!=="ok:";}}   /* which receiver and firmware: another one needing an update opens it again */
// u-blox's update program as AOGConfigOMatic has it (ubxfwupdate 24.11, one file, the same network bridge code as u-center 2's 26.05:
// "-p <ip>:<port>" and /goform/setPortConfig), downloaded by «Download ubxfwupdate.exe» from AOGConfigOMatic's GitHub with UBX113.bin
// (u-blox's HPG 1.13 file: its MD5, 7e6e899c..., is in u-blox's name for it). A web page cannot open a folder of the PC.
const RP_EXE="%USERPROFILE%\\Downloads\\ubxfwupdate.exe";
function rpClean(v){return v.replace(/"/g,"").trim();}
function rpSplit(p){const i=Math.max(p.lastIndexOf("\\"),p.lastIndexOf("/"));return i<0?["",p]:[p.slice(0,i),p.slice(i+1)];}   /* folder, name */
function rpPlace(d){return d.replace(/^%USERPROFILE%\\Downloads$/i,"Downloads").replace(/%USERPROFILE%/gi,"your user's folder").replace(/%LOCALAPPDATA%/gi,"AppData\\Local")||"Downloads";}
function renderRpCmd(){
 rpFold();
 const rx=rpRx(),ip=lastS&&lastS.ip;   /* the last address the module told, shown while it is silent too (Copy waits for it) */
 $("rpCmdBox").classList.toggle("hidden",rx==="um982");$("rpCmdUm").classList.toggle("hidden",rx!=="um982");
 for(const e of document.querySelectorAll(".rpFor"))e.classList.toggle("hidden",e.dataset.rx!==rx);
 $("rpGet").classList.toggle("hidden",rx!=="f9p");
 if(rx!==rpFileFor){rpFileFor=rx;if(!rpFileEdited)$("rpFile").value=RP_FILES[rx]||"";}   /* a name typed in stays */
 if(gpsJ&&rx!==rpWhereFor){rpWhereFor=rx;$("rpWhereDet").open=rx===""||rpFileEdited||$("rpExe").value.trim()!=="";}   /* open for a receiver the card has no file for, and while something typed there counts */
 // the receiver's speed: while the bridge is on, the one it has (a refused change is not it); the module's address once it told it
 const baud=rpJ&&rpJ.on?rpJ.rawBaud:$("rpSpeed").value;
 $("rpFile").placeholder=RP_FILES[rx]||"firmware .bin";
 const f=rpClean($("rpFile").value)||RP_FILES[rx]||"firmware.bin",path=/[\\/:]/.test(f)?f:"%USERPROFILE%\\Downloads\\"+f;
 const ex=rpClean($("rpExe").value),exe=!ex?RP_EXE:/\.exe$/i.test(ex)?ex:ex.replace(/[\\/]+$/,"")+"\\ubxfwupdate.exe";
 // the two places on their own lines, the way Explorer shows them: the long command itself is folded below the Copy button
 const [ed,en]=rpSplit(exe),[fd,fn]=rpSplit(path);
 set("rpExeName",en);set("rpExeWhere",exe===RP_EXE?"in Downloads: «Download ubxfwupdate.exe»":"in "+rpPlace(ed));
 set("rpFileName",fn);set("rpFileWhere","in "+rpPlace(fd)+(path!=="%USERPROFILE%\\Downloads\\"+fn?"":rx==="f9p"&&fn==="UBX113.bin"?": «Download UBX113.bin»":rx==="x20p"?", from u-blox's ZED-X20P page":""));
 $("rpCmd").value=ip?'"'+exe+'" -p '+ip+":2218 -b "+baud+':9600:460800 --no-fis 1 -s 1 -t 1 -C 1 -R 1 -v 2 "'+path+'"':"";
 $("rpCmd").placeholder="Waiting for the module's address…";$("rpCopy").disabled=$("rpBat").disabled=!ip||!online||rpSpeedBusy>0;   /* silent module or a speed change on its way: not yet */
 rpCmdParts={rx,ip,baud,exe,path,fn,port:$("rpPort").value==="1"?"GPS2":"GPS"};
}
$("rpFile").addEventListener("input",()=>{rpFileEdited=$("rpFile").value.trim()!=="";renderRpCmd();});
$("rpExe").addEventListener("input",renderRpCmd);
// A web page cannot start a program on the PC: the nearest is a small .bat with the same command, saved in Downloads by the
// browser and started with a double-click. It works from its own folder (%~dp0, where the browser also saved the two files),
// fetches ubxfwupdate.exe and UBX113.bin from AOGConfigOMatic's GitHub with Windows' curl when they are not there (a cut download
// deleted), waits for a key, asks the module that the bridge is on for its port and speed (GET /api/rxpass), runs the update and
// tells its result by ubxfwupdate's exit status (its help: 0 on success, 2 if the update failed). ASCII and CRLF, as cmd wants.
// AOGConfigOMatic's files at one commit (a link to "main" could change under the user), checked by the .bat before it runs them:
// ubxfwupdate.exe 24.11 (signed by u-blox AG) by its SHA-256, UBX113.bin too, wherever it is; a file named the u-blox way by the
// MD5 in its name (PowerShell's Get-FileHash: one digest, whatever the Windows); a program or a file of the user's own it cannot
// check is said so. Windows' tools by their whole path (%SystemRoot%\System32): cmd looks in the current folder first, and Downloads
// is anyone's. A %NAME% in a typed place is cmd's variable on purpose (the hint gives %LOCALAPPDATA%), as in the copied command.
const RP_GH="https://raw.githubusercontent.com/lansalot/AOGConfigOMatic/cd8800f98c1d80fda9a3da470d6875cceb4f43b9/AOGConfigOMatic/",
 RP_SHA={exe:"cd9dc0b3584eb3341d1731e05f9dc15a4816193a150d11266059fafff3466f93",f9p:"6a4ba45804f88e60ca61583015c2d792e51f1ba83ec5b4268666fff8b5c94f8f"};
function rpBatText(c){
 const name={x20p:"ZED-X20P",f9p:"ZED-F9P"}[c.rx]||"the receiver",dl="%USERPROFILE%\\Downloads\\";
 const exe=c.exe===RP_EXE?"%~dp0ubxfwupdate.exe":c.exe,bin=c.path.indexOf(dl)===0?"%~dp0"+c.path.slice(dl.length):c.path;
 const getExe=c.exe===RP_EXE,f9=c.rx==="f9p"&&rpSplit(bin.replace(/^%~dp0/,""))[1].toLowerCase()==="ubx113.bin",getBin=c.rx==="f9p"&&bin.toLowerCase()==="%~dp0ubx113.bin";
 const md5=(/\.([0-9a-f]{32})\.bin$/i.exec(bin)||[])[1];   /* u-blox's own file names carry their MD5 */
 const sha=(v,h,bad)=>"\"%PS%\" -NoProfile -Command \"if((Get-FileHash -Algorithm "+(h.length===32?"MD5":"SHA256")+" -LiteralPath $env:"+v+").Hash -ne '"+h+"'){exit 1}\" || goto "+bad;
 const L=["@echo off",
  "rem Firmware update of "+name+" through the AiO module's receiver bridge, made by the module's page",
  "rem (GPS tab, Receiver firmware update over the network) on "+new Date().toISOString().slice(0,10)+". It runs u-blox's ubxfwupdate.",
  "setlocal","cd /d \"%~dp0\"","set \"SYS=%SystemRoot%\\System32\"","set \"PS=%SystemRoot%\\System32\\WindowsPowerShell\\v1.0\\powershell.exe\"","set \"EXE="+exe+"\"","set \"BIN="+bin+"\""];
 if(getExe)L.push("if exist \"%EXE%\" goto haveexe","echo Downloading ubxfwupdate.exe from AOGConfigOMatic on GitHub...","\"%SYS%\\curl.exe\" -fL --connect-timeout 20 -m 600 -o \"%EXE%\" \""+RP_GH+"ubxfwupdate.exe\" || del /q \"%EXE%\" 2>nul",":haveexe");
 L.push("if not exist \"%EXE%\" goto noexe",getExe?sha("EXE",RP_SHA.exe,"badexe"):"echo Not checked: the program is a copy of your own (this file knows the one from AOGConfigOMatic only).");
 if(getBin)L.push("if exist \"%BIN%\" goto havebin","echo Downloading UBX113.bin from AOGConfigOMatic on GitHub...","\"%SYS%\\curl.exe\" -fL --connect-timeout 20 -m 600 -o \"%BIN%\" \""+RP_GH+"UBX113.bin\" || del /q \"%BIN%\" 2>nul",":havebin");
 L.push("if not exist \"%BIN%\" goto nobin",f9?sha("BIN",RP_SHA.f9p,"badbin"):md5?sha("BIN",md5,"badbin"):"echo Not checked: the firmware file is one of your own (no u-blox name with its MD5).");
 const ps="try{$j=(Invoke-WebRequest -UseBasicParsing -TimeoutSec 5 'http://"+c.ip+"/api/rxpass').Content|ConvertFrom-Json}catch{exit 2};"+
  "if($j.on -and $j.port -eq "+(c.port==="GPS2"?1:0)+" -and $j.rawBaud -eq "+c.baud+"){exit 0};exit 1";
 L.push("echo.",
  "echo Receiver: "+name+" on the "+c.port+" port of "+c.ip,"echo Firmware: %BIN%","echo.",
  "echo First start the bridge on the module's page: GPS tab, port "+c.port+", speed "+c.baud+", Start the bridge.",
  "echo Tractor parked, autosteer off, no u-center connected. Then press a key here.",
  ":ask","pause",
  "\"%PS%\" -NoProfile -Command \""+ps+"\"",
  "if errorlevel 2 goto nomodule","if errorlevel 1 goto nobridge",
  "\"%EXE%\" -p "+c.ip+":2218 -b "+c.baud+":9600:460800 --no-fis 1 -s 1 -t 1 -C 1 -R 1 -v 2 \"%BIN%\"",
  "if errorlevel 1 goto failed","echo.",
  "echo Firmware Update SUCCESS: press Stop on the module's page. The Teensy loads the AgOpenGPS settings by itself.",
  "echo No receiver data on the GPS tab a minute after Stop: cut the board's power for 10 s.","goto end",
  ":failed","echo.","echo The update FAILED (ubxfwupdate's code %errorlevel%): download the report on the module's Firmware tab BEFORE Stop.","goto end",
  ":nomodule","echo The module at "+c.ip+" does not answer: is this PC on the tractor's network? Press a key to ask again.","goto ask",
  ":nobridge","echo The bridge is not on for the "+c.port+" port at "+c.baud+" (module's page, GPS tab: Start the bridge, Speed for port 2218). Press a key to ask again.","goto ask",
  ":noexe","echo ubxfwupdate.exe is not there: "+(getExe?"no internet? Download ubxfwupdate.exe on the module's page, next to this file.":"check the program's place on the module's page."),"goto end",
  ":badexe","echo %EXE% is not the expected ubxfwupdate.exe 24.11: delete it and start this file again.","goto end",
  ":badbin","echo %BIN% is not the file its name or the card says: delete it and download it again.","goto end",
  ":nobin","echo The firmware file is not there: "+(getBin?"no internet? Download UBX113.bin on the module's page, next to this file.":c.rx==="x20p"?"save it from u-blox's ZED-X20P page next to this file.":"check the firmware file on the module's page."),
  ":end","echo.","pause");
 return L.join("\r\n")+"\r\n";}
$("rpBat").addEventListener("click",async()=>{
 await pollRp();renderRpCmd();const c=rpCmdParts;if(!c||!c.ip)return;   /* the bridge as it is now, not as the last poll had it (another tab) */
 const t=rpBatText(c);
 if(/[^\x20-\x7e\r\n]/.test(t)){rpSay("Not made: the program's or the file's place has a letter cmd may read wrong; use «Copy the command».","warn");return;}
 if(/[&^<>|]/.test(c.exe+c.path)){rpSay("Not made: the program's or the file's place has a sign cmd reads as a command (& ^ < > |); use «Copy the command».","warn");return;}
 const a=document.createElement("a"),n="aio-update-"+({x20p:"x20p",f9p:"f9p"}[c.rx]||"receiver")+"-"+c.port.toLowerCase()+".bat";
 a.href=URL.createObjectURL(new Blob([t],{type:"application/octet-stream"}));a.download=n;document.body.appendChild(a);a.click();a.remove();
 setTimeout(()=>URL.revokeObjectURL(a.href),60000);
 rpSay(n+" saved in Downloads: start the bridge, then double-click it (the browser may ask to keep it).","ok");});
$("rpCopy").addEventListener("click",async()=>{
 renderRpCmd();const t=$("rpCmd");let ok=false;
 try{if(navigator.clipboard&&window.isSecureContext){await navigator.clipboard.writeText(t.value);ok=true;}}catch(e){}
 if(!ok){$("rpCmdDet").open=true;t.focus();t.select();try{ok=document.execCommand("copy");}catch(e){}}   /* http: no clipboard API, the old way (the box opened to select it) */
 rpSay(ok?"Command copied: paste it in the Command Prompt (right click).":"Not copied: select the command and copy it by hand.",ok?"ok":"warn");});
$("rpPort").addEventListener("change",()=>{if(rpJ)renderRp(rpJ);else renderRpCmd();});
$("rpStart").addEventListener("click",async()=>{
 const gps2=$("rpPort").value==="1";
 if(!await ask("Start the receiver bridge on the "+(gps2?"GPS2":"GPS")+" port?"+"\n\n"+"Steering stays off and no GPS goes to the program until Stop (the Teensy then restarts)."))return;
 try{const j=await getJ("/api/rxpass",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=start&port="+(gps2?1:0)+"&baud="+$("rpSpeed").value});
  if(!j.ok)rpSay("Error"+": "+ptErr(j.error),"bad");else rpSay("Bridge on: connect u-center now.","ok");await pollRp();}catch(e){rpSay("No connection to the module.","bad");}});
$("rpSpeed").addEventListener("change",async()=>{renderRpCmd();if(!rpJ||!rpJ.on)return;
 const want=$("rpSpeed").value,back=()=>{if(!rpSpeedBusy)$("rpSpeed").value=String(rpJ.rawBaud);};   /* refused: the selector shows the speed kept */
 rpSpeedBusy++;renderRpCmd();   /* Copy waits for every change on its way */
 try{const j=await getJ("/api/rxpass",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=baud&baud="+want});
  if(!j.ok){rpSpeedBusy--;rpSay("Error"+": "+ptErr(j.error),"bad");back();}
  else{rpSpeedBusy--;rpJ.rawBaud=parseInt(want,10);rpSay("Speed for port 2218: "+want+" baud.","ok");}   /* taken: the bridge's now, before the next poll */
  await pollRp();}catch(e){rpSpeedBusy--;rpSay("No connection to the module.","bad");back();}
 renderRpCmd();});
$("rpStop").addEventListener("click",async()=>{
 await pollRp();const pc=rpJ&&rpJ.on&&rpJ.conn;   /* a program on the PC still connected (an update, from this page or another) */
 const q="Stop the bridge? The Teensy restarts and checks the receiver again; GPS and steering come back after a few seconds.";
 if(!await(pc?askShow({text:"A program on the PC is connected to the bridge"+(rpJ.peer?" ("+rpJ.peer+")":"")+": if it is updating the receiver, Stop cuts the update and leaves the receiver in its loader (then cut the board's power for 10 s and update again). Wait for its result first.\n\n"+q,force:"Stop it anyway",okText:"Stop"}):ask(q)))return;
 try{await getJ("/api/rxpass",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=stop"});}catch(e){}
 rpSay("Restarting…","warn");});
function show(t){
 tab=t;for(const b of document.querySelectorAll("nav button")){b.classList.toggle("on",b.dataset.t===t);if(b.dataset.t===t)b.classList.remove("hidden");}   /* a link opens a tab not shown yet too */
 $("guide").hash=t==="log"?"messages":t;   // the guide has a section for each tab, by its name
 for(const s of document.querySelectorAll("main>section"))s.classList.toggle("hidden",s.id!=="t-"+t);
 if(t==="settings"){loadSettings();if(!noteLoaded)loadNote();}
 if(t==="gps"){pollGps();pollRp();}
 if(t==="log"){const b=$("log");b.scrollTop=b.scrollHeight;}
}
$("nav").addEventListener("click",e=>{if(e.target.dataset.t)show(e.target.dataset.t);});
document.addEventListener("click",e=>{const a=e.target.closest("a[data-go]");if(a){e.preventDefault();show(a.dataset.go);}});

// ---- the "?" on a card's title: opens the card's long notes
function whyInit(){
 for(const w of document.querySelectorAll(".why")){
  const at=w.closest(".card").querySelector("h2");
  w.classList.add("hidden");
  let b=at.querySelector(".q");
  if(!b){b=document.createElement("button");b.type="button";b.className="q";b.textContent="?";b.title="What this is";b.setAttribute("aria-expanded","false");at.appendChild(b);}
  b.addEventListener("click",e=>{e.preventDefault();b.setAttribute("aria-expanded",String(!w.classList.toggle("hidden")));});}}
whyInit();

// ---- settings
function selVal(e,v){e.value=String(v);if(e.value!==String(v)){const o=document.createElement("option");o.value=String(v);o.textContent=String(v);e.appendChild(o);e.value=String(v);}}
function fillSettings(s){
 const f=$("fs");
 f.querySelector('input[name=outputMode][value="'+s.outputMode+'"]').checked=true;
 f.hprAcceptFloat.checked=s.hprAcceptFloat==1;f.tm171SwapRollPitch.checked=s.tm171SwapRollPitch==1;
 f.epochWaitMs.value=String(s.epochWaitMs);
 if(f.epochWaitMs.value!==String(s.epochWaitMs)){const o=document.createElement("option");o.textContent=s.epochWaitMs;f.epochWaitMs.appendChild(o);f.epochWaitMs.value=String(s.epochWaitMs);}
 f.tm171YawSign.value=String(s.tm171YawSign);f.xiaoOff.value=String(s.xiaoOff);
 f.wasCheckOn.checked=s.wasCheckOff!=1;f.wdtOn.checked=s.wdtOff!=1;f.simMode.checked=s.simMode==1;
 selVal(f.steerMinKmhX10,s.steerMinKmhX10);selVal(f.steerMaxKmh,s.steerMaxKmh);selVal(f.softStartX10ms,s.softStartX10ms);selVal(f.keyaSoft,s.keyaSoft===undefined?0:s.keyaSoft);if(s.keyaSoft>0)$("ksRow").classList.remove("hidden");selVal(f.currentKickX10ms,s.currentKickX10ms);selVal(f.steerLoop100,s.steerLoop100);selVal(f.role,s.role===undefined?0:s.role);selVal(f.wasFrom,s.wasFrom===undefined?0:s.wasFrom);selVal(f.port3,s.port3===undefined?0:s.port3);selVal(f.tractorBrand,s.tractorBrand===undefined?0:s.tractorBrand);lastSet=s;
 selVal(f.ledMode,s.ledMode===undefined?0:s.ledMode);ledHelp();
}
/* the board LEDs (zLeds.ino): what each one means with the choice shown */
const LED_HELP=["PWR/ETH: red no network cable, orange no program, green the program talking. GPS: red no fix, orange not RTK fixed, green RTK fixed. STEER: red a fault, orange ready, green steering.",
 "As the AiO v4. PWR/ETH: red no network cable, green connected. GPS: green two antennas, red one antenna with the IMU, blinking red no IMU. STEER: red autosteer off, green steering, off without the WAS board (ADS1115)."];
function ledHelp(){$("ledHelp").textContent=LED_HELP[$("fs").ledMode.value==="1"?1:0];}
$("fs").ledMode.addEventListener("change",ledHelp);ledHelp();
/* the role saved and the one running (zSettings.h): a change takes effect at the next start */
function roleShow(j){const d=j.roleNow!==undefined&&j.settings.role!=j.roleNow;$("roleRow").classList.toggle("hidden",!d);
 if(d)$("roleMsg").textContent=(j.settings.role==1?"Implement":"Tractor")+" saved: it takes effect when the module restarts.";}
let setSeq=0;   // the saves sent: a read asked before one, its answer late, does not put the older values (nor an empty message) over it
async function loadSettings(){const q=setSeq;try{const j=await getJ("/api/settings");if(j.ok&&q===setSeq){fillSettings(j.settings);roleShow(j);const m=$("setMsg");m.className="note";m.textContent=j.saved?"":"(defaults: nothing saved yet)";return true;}}catch(e){}return false;}
let setTurn=Promise.resolve();   // one save at a time: what was changed is told against what the one before left
function postSettings(body){return setTurn=setTurn.then(()=>postSettings1(typeof body==="function"?body():body));}
async function postSettings1(body){
 const m=$("setMsg");if(body===null)return;setSeq++;
 try{const j=await getJ("/api/settings",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:body});
  if(j.ok){fillSettings(j.settings);roleShow(j);m.textContent="Saved.";m.className="note ok";}else{m.textContent="Error"+": "+ptErr(j.error);m.className="note bad";}
 }catch(e){m.textContent="No connection to the module.";m.className="note bad";}
}
// the question before a tractor's brand is chosen: what its CAN bus says now, what then happens, and how to begin
async function trAsk(e){
 const v=+e.value,name=e.options[e.selectedIndex].textContent;let h="";
 try{canJ=await getJ("/api/can");const on=canCtl();
  h=on.length?on.some(f=>CAN_STEER[canKey(f)]===v)?"Its steering controller is heard on the CAN bus now.":"Careful: the CAN bus has a "+CAN_KNOWN[canKey(on[0])]+", not this one. Autosteer would stay off."
   :!canLive()?"Nothing at all is heard on the CAN bus now: check the ignition, the plug, and that CAN H and CAN L are not swapped. Nothing is sent until something is heard."
   :"No steering controller is heard on the CAN bus now: autosteer stays off until it is. One may answer only once the module calls it.";}catch(x){}
 const k=lastS&&lastS.steer&&lastS.steer.keya;
 return "Steer a "+name+" through its own CAN bus?\n\n"+(h?h+"\n\n":"")+(k&&k.found?"A Keya is on the CAN bus: it goes on steering, and nothing is sent to the tractor while it does.\n\n":"The module then sends steering commands on that bus, and the WAS, the wheel IMU and the board's motor output are not used.\n\n")
  +"New, and not yet tried on a tractor. First with nobody near the wheels, then slowly in an open field, a hand near the wheel. In the program: Steer Switch on Button, Proportional Gain 15, Max Limit 254, Min To Move 5."+(v===4?" A Fendt's own button is on another CAN bus: engage on the screen.":"");}
$("fs").addEventListener("submit",async e=>{e.preventDefault();const f=$("fs");
 // an implement's GPS: what its page does not show (.noImpl) is not sent, so a Save there cannot change it (the module keeps what is not sent)
 const impl=document.body.classList.contains("impl"),sent=el=>!(impl&&el.closest(".noImpl"));
 const p=new URLSearchParams(),om=f.querySelector("input[name=outputMode]:checked");if(sent(om))p.set("outputMode",om.value);
 p.set("hprAcceptFloat",f.hprAcceptFloat.checked?"1":"0");p.set("epochWaitMs",f.epochWaitMs.value);
 p.set("tm171SwapRollPitch",f.tm171SwapRollPitch.checked?"1":"0");p.set("tm171YawSign",f.tm171YawSign.value);
 p.set("xiaoOff",f.xiaoOff.value);
 if(sent(f.wasCheckOn)){
  if(!f.wasCheckOn.checked&&(!lastSet||lastSet.wasCheckOff!=1)&&!await ask("Switch the WAS check off? Do it only on a bench with no WAS connected."))return;
  p.set("wasCheckOff",f.wasCheckOn.checked?"0":"1");}
 p.set("wdtOff",f.wdtOn.checked?"0":"1");
 if(sent(f.simMode)){
  if(f.simMode.checked&&(!lastSet||lastSet.simMode!=1)&&!await ask("Switch the simulator mode on? Only for tests with the program's simulator: the GPS is no longer sent to the program."))return;
  p.set("simMode",f.simMode.checked?"1":"0");}
 // the role only when chosen here (against what the page last read): a page open since before another changed it keeps theirs
 if(lastSet&&lastSet.role!==undefined&&f.role.value!==String(lastSet.role)){
  if(f.role.value==="1"&&!await ask("Make this module an implement's GPS? After the restart it never steers, and its positions go to UDP 9990 (Network IO > Implement GPS in renatorgr/AgOpenWeb), never to the program as the tractor's GPS. Never on the tractor's own module."))return;
  if(f.role.value==="0"&&!await ask("Make this module a tractor's steer module again? After the restart its positions go to AgOpenWeb: never while it is on an implement on the tractor's network, or AgOpenWeb gets two GPS."))return;
  p.set("role",f.role.value);}
 for(const n of ["steerMinKmhX10","steerMaxKmh","softStartX10ms","currentKickX10ms","steerLoop100"])if(sent(f[n]))p.set(n,f[n].value);
 // a Keya soft near the set point, only when chosen here (as the role)
 if(sent(f.keyaSoft)&&lastSet&&f.keyaSoft.value!==String(lastSet.keyaSoft===undefined?0:lastSet.keyaSoft))p.set("keyaSoft",f.keyaSoft.value);
 // what is wired to the radio port, only when chosen here (as the role)
 if(sent(f.port3)&&lastSet&&f.port3.value!==String(lastSet.port3===undefined?0:lastSet.port3)){
  const nt=lastS&&lastS.net;
  if(f.port3.value==="1"&&!await ask((nt&&nt.radio?"Corrections arrive from a radio on this port now, and they would stop. ":"")+"Use the radio port for the wheel's TM171? No correction radio is read there any more: the corrections must come from the program (NTRIP). The node on the CAN bus, if there is one, is not used either."))return;
  p.set("port3",f.port3.value);}
 // where the wheel angle comes from, only when chosen here (as the role)
 if(sent(f.wasFrom)&&lastSet&&f.wasFrom.value!==String(lastSet.wasFrom===undefined?0:lastSet.wasFrom)){
  const wn=lastS&&lastS.steer&&lastS.steer.wimu;
  if(f.wasFrom.value==="1"&&!await ask((wn&&wn.heard&&!wn.lost?"":(f.port3.value==="1"?"The wheel's TM171 is not heard on the radio port now: autosteer stays off until it is. ":"No wheel IMU node is heard on the CAN bus now: autosteer stays off until one is. "))+"Steer by the wheel IMU instead of the WAS? New, and not yet proven in the field: compare the two angles on the Status tab first, then try it slowly in an open field, a hand near the wheel. Autosteer waits for a turn and 5 m straight after every start."))return;
  p.set("wasFrom",f.wasFrom.value);}
 // the tractor steered through its own CAN bus, the same: before it sends anything there, what is heard on it now
 if(sent(f.tractorBrand)&&lastSet&&f.tractorBrand.value!==String(lastSet.tractorBrand===undefined?0:lastSet.tractorBrand)){
  if(f.tractorBrand.value!=="0"&&!await askShow({text:await trAsk(f.tractorBrand)}))return;
  p.set("tractorBrand",f.tractorBrand.value);}
 // the LEDs only when chosen here (as the role): a page open since before another changed them keeps theirs
 if(lastSet&&f.ledMode.value!==String(lastSet.ledMode===undefined?0:lastSet.ledMode))p.set("ledMode",f.ledMode.value);
 // only what was changed here goes out: a page left open does not put back what another page changed meanwhile (the WAS check, a speed limit)
 postSettings(()=>{if(lastSet)for(const [k,v] of [...p])if(String(lastSet[k])===v)p.delete(k);
  if([...p].length)return p.toString();
  loadSettings().then(ok=>{const m=$("setMsg");m.className="note"+(ok?"":" bad");m.textContent=ok?"Nothing was changed on this page: these are the module's settings.":"No connection to the module.";});return null;});});
$("roleRestart").addEventListener("click",async()=>{if(!await ask("Restart the Teensy now? GPS stops for a few seconds."))return;
 try{await getJ("/api/reboot",{method:"POST"});}catch(e){}$("roleMsg").textContent="Restarting…";});
$("defaults").addEventListener("click",async()=>{if(await ask(document.body.classList.contains("impl")?"Restore the defaults of this page? The steering settings, not shown on an implement's GPS, go back to their defaults too.":"Restore the defaults of this page?"))postSettings("defaults=1");});

// ---- UM982
for(const b of document.querySelectorAll("[data-c]"))b.addEventListener("click",()=>{$("umCmd").value=b.dataset.c;$("umCmd").focus();});
async function umSend(){
 const c=$("umCmd").value.trim();if(!c)return;
 if(/^(FRESET|RESET|UNLOG\b)/i.test(c)||/^CONFIG\s+COM\d\s+\d+/i.test(c)){if(!await ask("This command can cut the link between the UM982 and the Teensy. Send it anyway?"))return;}
 addLines($("umOut"),["> "+c],false);
 try{const j=await getJ("/api/um982",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"cmd="+encodeURIComponent(c)});
  if(!j.ok)addLines($("umOut"),["error"+": "+ptErr(j.error)],false);}catch(e){addLines($("umOut"),["no connection to the module"],false);}
 umUntil=Date.now()+6000;$("umCmd").select();
}
$("umSend").addEventListener("click",umSend);
$("umCmd").addEventListener("keydown",e=>{if(e.key==="Enter")umSend();});

// ---- firmware: the one on GitHub, or a chosen .hex; both are checked before they are sent (the file here, then by the Teensy),
// and every installation is confirmed in one box that shows what is in the file, compared with what runs now
function ptErr(e){return String(e||"");}
function fwMsg(t,c){const m=$("fwMsg");m.textContent=t;m.className="note "+(c||"");}
function fwButtons(){$("ghInstall").disabled=!ghNewer()||busy;$("hexFile").disabled=busy;$("fileBtn").classList.toggle("off",busy);$("revert").disabled=busy||!(lastS&&lastS.prev);}
// What is inside a chosen .hex (Renato, 2026-10-24): the data records of the Intel HEX file put together, then the
// "[boot] vX.Y_AiO_WEB, built Mmm dd yyyy hh:mm:ss" line the firmware prints at start-up gives the version and the
// build date and time; "fw_teensy41" says it is a Teensy 4.1 firmware and the family marker (zOTA.ino) that it has
// this update page inside. Read in this browser, nothing is sent.
function hexRead(text){
 let s="";
 for(const ln of text.split("\n")){if(ln.charCodeAt(0)!==58||ln.substr(7,2)!=="00")continue;const n=parseInt(ln.substr(1,2),16);let o="";for(let i=0;i<n;i++)o+=String.fromCharCode(parseInt(ln.substr(9+2*i,2),16));s+=o;}
 const m=/\[boot\] (v[\w.]+_AiO_WEB), built ([A-Z][a-z]{2} [ \d]\d \d{4} \d\d:\d\d:\d\d)/.exec(s);
 return {fw:m?m[1]:"",built:m?m[2].replace("  "," "):"",t41:s.includes("fw_teensy41"),marker:s.includes("AiO-WEB-OTA-1")};
}
function fwText(fw,built){return String(fw||"").split(" ")[0]+", built "+(builtText(built)||built);}
function fwNow(){return lastS?fwText(lastS.fw,lastS.built):"–";}
// a firmware (its version, its build) against the one running: >0 newer
function fwCmp(fw,built){const v=(/^v(\d+(?:\.\d+)*)_/.exec(fw||"")||[])[1],r=runningVer();return v&&r?verCmp(v,r)||builtCmp(built,lastS.built):NaN;}
function verdict(c){return c>0?["✓ Newer than the one installed.","ok"]:c===0?["The same as the one installed.",""]:c<0?["Older than the one installed.","warn"]:null;}
const FW_SAFE="Autosteer must be off and the tractor stopped. Autosteer is off during the update.";
// Install from a file: the .hex is read as soon as it is chosen, and the box says what it is
$("hexFile").addEventListener("change",()=>{const inp=$("hexFile"),f=inp.files[0];inp.value="";   // the same file again is a new choice
 if(!f||busy)return;fwMsg("");
 const r=new FileReader();
 r.onload=()=>hexChosen(f,hexRead(r.result));
 r.onerror=()=>fwMsg("The file could not be read.","bad");
 r.readAsText(f);
});
async function hexChosen(f,b){
 const file=f.name+" · "+Math.round(f.size/1024)+" kB";
 const bad=!f.name.toLowerCase().endsWith(".hex")?"Choose a .hex file (vX.Y_AiO_WEB.ino.hex).":!b.t41?"Not a Teensy 4.1 firmware (no fw_teensy41 inside): the Teensy refuses it.":"";
 if(bad){if(await askShow({title:"This file cannot be installed",rows:[["File",file]],verdict:["✗ "+bad,"bad"],okText:"Choose another file",noText:"Close"}))$("hexFile").click();return;}
 // without AiO_WEB build data or without this update page inside, the Teensy installs it only when told to (force)
 const other=!b.fw||!b.marker;
 const warn=!b.fw&&!b.marker?"Another firmware, with no update page inside: the next update will have to be by USB.":
  !b.fw?"Another firmware (no AiO_WEB build data inside).":"No update page inside: the next update will have to be by USB.";
 if(!await askShow({title:"Install this file?",rows:[["File",file],["Inside",b.fw?fwText(b.fw,b.built):"a Teensy 4.1 firmware, not AiO_WEB"],["Runs now",fwNow()]],
  verdict:other?["! "+warn,"warn"]:verdict(fwCmp(b.fw,b.built)),text:FW_SAFE,force:other?"Install it anyway":null,okText:"Install"}))return;
 busy=true;fwButtons();const p=$("prog");p.classList.remove("hidden");p.value=0;
 sendHex(f,other,0);
}
// The previous firmware back (POST /api/revert): the Teensy has it in its flash, nothing is sent
$("revert").addEventListener("click",async()=>{
 const pv=lastS&&lastS.prev;if(!pv||busy)return;
 if(!await askShow({title:"Go back to the previous firmware?",rows:[["Previous",fwText(pv.fw,pv.built)],["Runs now",fwNow()]],
  text:"Autosteer must be off and the tractor stopped. The firmware running now is replaced; the settings are kept.",okText:"Go back"}))return;
 busy=true;fwButtons();fwMsg("Asking the Teensy…");
 const back=()=>{busy=false;fwButtons();renderGh();};
 try{const j=await getJ("/api/revert",{method:"POST"});
  if(j.ok){upBefore=lastUp;bootAt=Date.now();waitingBoot=true;setOnline(false);fwMsg(("Going back to "+pv.fw.split(" ")[0]+", built "+pv.built+". Installing and restarting — do not switch the power off…"),"warn");}
  else{back();fwMsg("Not done: "+ptErr(j.error)+". The current firmware keeps running.","bad");}
 }catch(e){back();fwMsg("No answer: the Teensy may be going back now. Do not switch the power off for a minute, then look here which firmware runs.","warn");}
});
// The .hex to the Teensy (a chosen file, or one downloaded from GitHub); progress from p0 to 95 %
function sendHex(blob,force,p0){
 const p=$("prog");fwMsg("Sending the file…");
 const x=new XMLHttpRequest();
 x.open("POST","/api/ota"+(force?"?force=1":""));
 x.setRequestHeader("Content-Type","text/plain");
 x.upload.onprogress=e=>{if(e.lengthComputable)p.value=p0+Math.round(e.loaded/e.total*(95-p0));};
 let sent=false;x.upload.onload=()=>{sent=true;fwMsg("File sent; the Teensy is checking and writing it…");};
 const fail=(t,c)=>{busy=false;fwButtons();renderGh();p.classList.add("hidden");fwMsg(t,c||"bad");};
 x.onload=()=>{let j={};try{j=JSON.parse(x.responseText);}catch(e){}
  if(x.status===200&&j.ok){p.value=100;upBefore=lastUp;bootAt=Date.now();waitingBoot=true;setOnline(false);
   fwMsg(("Checked ("+Math.round(j.size/1024)+" kB). Installing and restarting — do not switch the power off…"),"warn");}
  else fail("Not installed: "+ptErr(j.error||("error"+" "+x.status))+". The current firmware keeps running.");};
 x.onerror=()=>sent?fail("No answer after the whole file was sent: the module may be installing it now. Do not switch the power off for a minute, then look here which firmware runs.","warn"):fail("The connection failed. The current firmware keeps running.");
 x.send(blob);
}

// ---- the installation note (Settings tab): plain text, GET / POST /api/note, kept in the Teensy's EEPROM. Loaded once (not
// again at every visit of the tab: typed text would be lost) and after a save; the module counts bytes, the box characters.
// The box and its button stay off until the module's note has been read (the tab opened again reads it again): left blank
// by a read that failed, with Save on, a save put an empty note over the one kept.
let noteLoaded=false,noteMax=1200;
function noteBytes(s){return new TextEncoder().encode(s).length;}
function noteCount(){const t=$("noteTxt"),m=$("noteMsg"),n=noteBytes(t.value);m.className="note"+(n>noteMax?" bad":"");
 m.textContent=t.value.length+" / 1000 characters"+(n>noteMax?" · too long for the module: "+n+" bytes of "+noteMax+" (an accented letter counts 2)":"");}
async function loadNote(){const t=$("noteTxt"),m=$("noteMsg");
 try{const j=await getJ("/api/note");if(j.ok){t.value=j.note||"";if(j.max)noteMax=j.max;noteLoaded=true;t.disabled=false;$("noteSave").disabled=false;noteCount();return;}}catch(e){}
 m.className="note bad";m.textContent="The notes kept in the module could not be read: open this tab again to read them.";}
$("noteTxt").addEventListener("input",noteCount);
$("noteSave").addEventListener("click",async()=>{const t=$("noteTxt"),m=$("noteMsg");if(noteBytes(t.value)>noteMax){noteCount();return;}
 m.className="note";m.textContent="Saving…";
 try{const j=await getJ("/api/note",{method:"POST",headers:{"Content-Type":"text/plain; charset=utf-8"},body:t.value});
  if(j.ok){t.value=j.note||"";noteCount();m.className="note ok";m.textContent="Saved. "+t.value.length+" / 1000 characters";}else{m.className="note bad";m.textContent="Error: "+ptErr(j.error);}
 }catch(e){m.className="note bad";m.textContent="No connection to the module.";}});

// ---- the report for an analysis: every answer of the module in one .json file, downloaded by this browser
$("dumpBtn").addEventListener("click",async()=>{
 const b=$("dumpBtn"),m=$("dumpMsg");b.disabled=true;m.className="note";m.textContent="Gathering…";
 const r={made:new Date().toString(),page:location.href,browser:navigator.userAgent};
 for(const [k,u] of [["diag","/api/diag"],["status","/api/status"],["settings","/api/settings"],["gps","/api/gps"],["note","/api/note"]]){try{r[k]=await getJ(u);}catch(e){r[k]={error:String(e)};}}
 const log=[];let after=0;
 for(let i=0;i<30;i++){let j;try{j=await getJ("/api/log?after="+after);}catch(e){break;}
  if(!j.lines||!j.lines.length)break;for(const l of j.lines)log.push(dur(Math.floor(l.t/1000))+"  "+l.x);
  after=j.lines[j.lines.length-1].s;if(after>=j.next-1)break;}
 r.log=log;
 try{const j=await getJ("/api/um982?after=0");r.um982Console=j.lines||j;}catch(e){}
 const d=new Date(),z=n=>String(n).padStart(2,"0"),fw=((r.status&&r.status.fw)||"teensy").split(" ")[0];
 const name=fw+"_report_"+d.getFullYear()+"-"+z(d.getMonth()+1)+"-"+z(d.getDate())+"_"+z(d.getHours())+z(d.getMinutes())+".json";
 const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([JSON.stringify(r,null,1)],{type:"application/json"}));a.download=name;
 document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),10000);
 m.className="note ok";m.textContent="Downloaded: "+name;b.disabled=false;});

// ---- a newer version on GitHub (renatorgr/Boards, folder Firmware, one folder per version:
// vX.Y_AiO_WEB with vX.Y_AiO_WEB.hex in it).
// Asked by this browser when the page opens, every 6 hours, and with "Check now".
// The newest version folder on GitHub and, from firmware.json (written by Firmware/simulator/build.py on every
// change on main and published with the simulator), the .hex in it and when it was compiled: a new build of the
// same version shows as new. Without firmware.json, the folder names alone (the version number only).
const GH_API="https://api.github.com/repos/renatorgr/Boards/contents/Firmware",GH_WEB="https://github.com/renatorgr/Boards/tree/main/Firmware";
const GH_PUB="https://renatorgr.github.io/Boards/firmware.json";
const GH_RX=/^v(\d+(?:\.\d+)*)_AiO_WEB$/,MON="JanFebMarAprMayJunJulAugSepOctNovDec";
let gh=null,ghState="",ghAt=0;
function verCmp(a,b){const x=String(a).split(".").map(Number),y=String(b).split(".").map(Number);for(let i=0;i<Math.max(x.length,y.length);i++){const d=(x[i]||0)-(y[i]||0);if(d)return d;}return 0;}
function builtKey(b){const m=/^([A-Z][a-z]{2}) +(\d{1,2}) (\d{4}) (\d\d):(\d\d):(\d\d)$/.exec(String(b||"").trim()),i=m?MON.indexOf(m[1]):-1;   // "Oct 31 2026 19:28:53" -> "20261031192853"
 return i<0||i%3?"":m[3]+String(i/3+1).padStart(2,"0")+m[2].padStart(2,"0")+m[4]+m[5]+m[6];}
function builtCmp(a,b){a=builtKey(a);b=builtKey(b);return a&&b?(a>b)-(a<b):0;}
function builtText(b){const k=builtKey(b);return k?(+k.slice(6,8))+" "+MON.substr(k.slice(4,6)*3-3,3)+" "+k.slice(0,4)+" "+k.slice(8,10)+":"+k.slice(10,12):"";}   // "31 Oct 2026 19:28"
function verText(v,b){const t=builtText(b);return v+(t?", built "+t:"");}
function runsText(){const t=lastS&&builtText(lastS.built);return t?"the build of "+t:"version "+runningVer();}   // what this module runs
function runningVer(){const m=lastS&&/^v(\d+(?:\.\d+)*)_/.exec(lastS.fw);return m?m[1]:"";}
async function ghList(path){const r=await fetch(GH_API+(path?"/"+path:"")+"?ref=main");/* a simple request: no CORS preflight */if(!r.ok)throw new Error("HTTP "+r.status);return r.json();}
async function ghCheck(){
 if(ghState==="busy")return;
 ghState="busy";renderGh();
 let best=null;
 try{const r=await fetch(GH_PUB,{cache:"no-store"}),j=r.ok?await r.json():null,m=j&&j.teensy&&GH_RX.exec(j.folder||"");
  if(m)best={ver:m[1],dir:j.folder,file:j.teensy.file,built:j.teensy.built||""};}catch(e){}
 try{if(!best){const l=await ghList("");
   for(const e of l)if(e.type==="dir"){const m=GH_RX.exec(e.name);if(m&&(!best||verCmp(m[1],best.ver)>0))best={ver:m[1],dir:e.name};}}
  gh=best;ghState=best?"ok":"none";}
 catch(e){ghState="fail";}
 ghAt=Date.now();renderGh();
}
function ghCmp(){const r=runningVer();return gh&&r?verCmp(gh.ver,r)||builtCmp(gh.built,lastS.built):NaN;}   // >0: GitHub's is newer
function ghNewer(){return ghCmp()>0;}
function renderGh(){
 const c=ghCmp(),nw=c>0,e=$("ghVer");
 if(ghState==="busy"||ghState==="fail"||ghState==="none"||!gh)set("ghVer",ghState==="busy"?"checking…":ghState==="fail"?"no answer from GitHub (does this device have internet?)":ghState==="none"?"no version on GitHub":"–",ghState==="fail"?"warn":"");
 else{set("ghVer",verText(gh.ver,gh.built),nw?"ok":"");   // and a pill: newer (green), installed, older (orange)
  const p=c>0?["newer","ok"]:c===0?["installed",""]:c<0?["older","warn"]:null;
  if(p){const b=document.createElement("span");b.className="pill "+p[1];b.textContent=p[0];if(c<0)b.title="The new .hex is not on GitHub yet";e.append(" ",b);}}
 const at=ghAt?new Date(ghAt):null;
 $("ghAt").textContent=ghState!=="busy"&&at?"checked at "+String(at.getHours()).padStart(2,"0")+":"+String(at.getMinutes()).padStart(2,"0")+" · ":"";
 fwButtons();
 $("ghLink").href=gh?GH_WEB+"/"+gh.dir:GH_WEB;
 const n=$("ghNote");n.textContent=nw?("New firmware on GitHub: "+verText(gh.ver,gh.built)+". This module runs "+runsText()+". Install it in the Firmware tab."):"";
 n.classList.toggle("hidden",!nw);
 const b=document.querySelector('nav button[data-t="firmware"]');b.classList.toggle("new",nw);b.title=nw?"A newer firmware is on GitHub":"";   // a dot on the tab, as on the sprayer page
}
async function ghInstall(){
 if(!ghNewer()||busy)return;
 const names=[gh.file,gh.dir+".hex",gh.dir+".ino.hex"].filter(Boolean);   // the Arduino IDE exports vX.Y_AiO_WEB.ino.hex
 if(!await askShow({title:"Install from GitHub?",rows:[["On GitHub",verText(gh.ver,gh.built)],["Runs now",fwNow()]],verdict:verdict(ghCmp()),text:FW_SAFE,okText:"Install"}))return;
 busy=true;fwButtons();const p=$("prog");p.classList.remove("hidden");p.value=0;
 fwMsg("Downloading from GitHub…");
 try{
  const l=await ghList(gh.dir),f=names.map(n=>l.find(e=>e.type==="file"&&e.name===n)).find(Boolean);
  if(!f)throw new Error(("the file "+names[0]+" is not on GitHub"));
  const res=await fetch(f.download_url);if(!res.ok)throw new Error("GitHub: HTTP "+res.status);
  const rd=res.body.getReader(),parts=[];let got=0;
  for(;;){const {done,value}=await rd.read();if(done)break;parts.push(value);got+=value.length;p.value=Math.round(got/f.size*45);}
  const blob=new Blob(parts);
  if(blob.size!==f.size)throw new Error(("file incomplete ("+blob.size+" of "+f.size+" bytes)"));
  sendHex(blob,false,45);
 }catch(e){busy=false;fwButtons();p.classList.add("hidden");renderGh();
  fwMsg("Not downloaded: "+e.message+". The current firmware keeps running.","bad");}
}
$("ghCheck").addEventListener("click",ghCheck);
$("ghInstall").addEventListener("click",ghInstall);
$("reboot").addEventListener("click",async()=>{if(!await ask("Restart the Teensy? Autosteer and GPS stop for a few seconds."))return;
 try{await getJ("/api/reboot",{method:"POST"});}catch(e){}fwMsg("Restarting…","warn");});
$("logPause").addEventListener("click",()=>{logPaused=!logPaused;$("logPause").textContent=(logPaused?"Resume":"Pause");});
$("logClear").addEventListener("click",()=>{$("log").textContent="";});

// ---- the Keya's wheel zero, without a WAS (zKeyaZero.ino): "The wheels are straight now"
$("kzBtn").addEventListener("click",async()=>{
 if(!await askShow({text:"Are the front wheels pointing straight ahead now? The Keya's position becomes the zero of the wheel angle."}))return;
 const r=await getJ("/api/keya",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=zero"}).catch(()=>({}));
 set("kzNote",r.ok?"Zero set: the wheel angle is 0° now.":"Not set: "+(r.error||"no answer"),r.ok?"ok":"bad");});

// ---- CAN tab (zCanMonitor.ino): what the module hears on the CAN bus; the page names what it knows, and shows the tractor
// steered through it (zTractorCan.ino, its brand chosen in Settings). The tab itself only listens.
// The steering controllers and their messages: the identifiers of the AgOpenGPS CANBUS firmware (AgOpenGPS-Official/Boards).
const CAN_KNOWN={x07000001:"Keya motor: heartbeat",x06000001:"Keya motor: commands",s300:"Wheel IMU node: yaw",s301:"Wheel IMU node: health",
 x0CAC1E13:"Claas steering controller",x0CAC1C13:"Valtra / Massey Ferguson / McCormick steering controller (or an AgOpenGPS CAN module)",x0CACAA08:"Case IH / New Holland steering controller",
 x0CEF2CF0:"Fendt steering controller",x0CACAB13:"JCB steering controller",x0CACF013:"Lindner steering controller",x18EF1CF0:"Cat MT (late) steering controller",x0CEFFF76:"Cat MT (early) steering controller",
 x18EF1CD2:"Claas engage message",x1CFFE6D2:"Claas work message (CEBIS)",x18EF1C32:"Valtra engage message",x18EF1CFC:"McCormick engage message",x18EF1C00:"Massey Ferguson engage message",
 x18FF8306:"McCormick joystick",x18FFBB03:"Case IH / New Holland engage message",x0CEFAB27:"JCB engage message",x18EFAB27:"JCB engage message",x0CEFF021:"Lindner engage message",x19EF1C13:"AgOpenGPS CAN module error",
 x0CAC1CD2:"Claas Xerion steering controller",x0CFFA25A:"Claas Xerion curve, yaw rate and heading",x18FFE1D2:"Claas Xerion steering state",x18EF1C13:"Massey Ferguson 5S engage message",
 x10613173:"Claas Xerion autosteer button (cab bus)",x18FF5806:"Deutz engage message (cab bus)",x14FF7706:"Case IH / New Holland engage message (cab bus)",s613:"Fendt engage message (cab bus)"};
// ...and the brand to choose for each (tractorBrand, zSettings.h; 0: named only, this firmware does not steer it)
const CAN_STEER={x0CAC1E13:1,x0CAC1C13:2,x0CACAA08:3,x0CEF2CF0:4,x0CACAB13:5,x0CACF013:6,x18EF1CF0:7,x0CEFFF76:8,x0CAC1CD2:0};
// what a guidance system sends to those controllers: heard here, another one is on the tractor (a module does not hear its own)
const CAN_CMD={x0CAD131E:"a Claas",x0CAD131B:"a Claas",x0CAD131C:"a Valtra / Massey Ferguson / McCormick",x0CAD08AA:"a Case IH / New Holland",x0CEFF02C:"a Fendt",x0CAD13AB:"a JCB",x0CAD13F0:"a Lindner",
 x1CEFF01C:"a Cat MT (late)",x0CEF762C:"a Cat MT (early)",x0CADD21C:"a Claas Xerion"};
for(const k in CAN_CMD)CAN_KNOWN[k]="Guidance commands to "+CAN_CMD[k];
const hx=(v,n)=>v.toString(16).toUpperCase().padStart(n,"0");
const canKey=f=>(f.x?"x"+hx(f.id,8):"s"+hx(f.id,3));
function canWhat(f){const k=canKey(f);if(CAN_KNOWN[k])return CAN_KNOWN[k];if(!f.x)return "";
 const pf=(f.id>>>16)&255,ps=(f.id>>>8)&255,sa=f.id&255,dp=(f.id>>>24)&3;   /* J1939: priority, data page, PDU format, PDU specific, source */
 return pf<240?"PGN "+hx(dp<<16|pf<<8,5)+" to "+hx(ps,2)+" from "+hx(sa,2):"PGN "+hx(dp<<16|pf<<8|ps,5)+" from "+hx(sa,2);}
const canHeard=k=>canJ&&canJ.list?canJ.list.find(f=>canKey(f)===k&&f.ago<3000):undefined;   /* (the Xerion's comes at 1 Hz) */
const canCtl=()=>Object.keys(CAN_STEER).map(canHeard).filter(f=>f);
let canJ=null,canPaused=false;
const canLive=()=>!!canJ&&(canJ.hz>0||canJ.list.some(f=>f.ago<3000));   /* some frame in the last seconds: not only since the start */
async function pollCan(){if(canPaused)return;let j=null;try{j=await getJ("/api/can");}catch(e){}if(j&&j.list){canJ=j;renderCan();}}   /* no answer (a restart, a cable): asked again a second later */
function renderCan(){
 const j=canJ,flt=$("canFilter").value.trim().toLowerCase(),tb=$("canTbl").tBodies[0];
 const rows=j.list.slice().sort((a,b)=>(a.x-b.x)||(a.id-b.id));
 tb.textContent="";
 let shown=0;
 for(const f of rows){
  const what=canWhat(f),idT="0x"+canKey(f).slice(1)+(f.x?"":" (11-bit)");
  if(flt&&!idT.toLowerCase().includes(flt)&&!what.toLowerCase().includes(flt))continue;
  shown++;
  const tr=document.createElement("tr"),td=t=>{const c=document.createElement("td");c.textContent=t;tr.appendChild(c);return c;};
  td(idT);td(what);td(String(f.hz));td(String(f.n));
  const c=td("");f.d.split(" ").forEach((b,i)=>{const e=document.createElement("span");e.textContent=(i?" ":"")+b;if(f.chg>>i&1)e.className="chg";c.appendChild(e);});
  td(f.ago<1000?"now":dur(Math.round(f.ago/1000))+" ago");
  tb.appendChild(tr);}
 set("canNote",j.list.length+" identifiers"+(shown<j.list.length?", "+shown+" shown":"")+" · "+j.hz+" Hz · listening since "+dur(j.since)+(j.full?" · "+j.full+" frames of more identifiers than the table holds":"")+(canPaused?" · paused":""));
 renderTr();}
// the card on top: the steering controller heard, and with its brand chosen how its steering goes
const CAN_MUTE="Not one frame since start-up. Is the ignition on? Then swap CAN H and CAN L: some tractors have them the wrong way round inside the plug. Still nothing: try the next plug.";
function renderTr(){
 const on=canCtl(),cmd=Object.keys(CAN_CMD).map(canHeard).filter(f=>f),st=lastS&&lastS.steer||{},t=st.tractor,u=!!(t&&t.used);
 const other=cmd.length?" Another guidance system talks to it (0x"+cmd.map(f=>canKey(f).slice(1)).join(", 0x")+").":"";
 $("trRows").classList.toggle("hidden",!u);
 const tip=(x,go,c)=>{const e=$("trTip");e.textContent=x;e.className="note "+(c||"");if(go){const a=document.createElement("a");a.href="#";a.dataset.go="settings";a.textContent="Settings";e.append(" ",a);}};
 if(u){
  set("canFind",t.name+": "+(t.on?"steering":t.block&&t.why?"autosteer blocked":t.ready?"ready":"not ready"),t.on||t.ready&&!t.block?"ok":"bad");
  tip(t.block&&!t.heard&&!canLive()?CAN_MUTE:t.block?(t.why?t.why.charAt(0).toUpperCase()+t.why.slice(1)+".":"Ready again: turn the steer switch off and on.")+(t.why&&!t.ready&&(t.heard||!t.other)?" Switched on and wired, and still so? Some newer tractors need their maker's unlock before another make's guidance can steer them.":"")+(t.other?" Heard: "+t.other+". Choose the tractor's brand in":""):"The module steers it through this bus."+other,t.block&&!!t.other,t.block?"warn":"");
  set("trCtl",!t.heard?"not heard":t.ready?"heard · ready":"heard · not ready (state "+t.state+")",!t.heard?"bad":t.ready?"":"warn");
  set("trDeg",!t.heard?"–":"measured "+fmt(t.now,1,"°")+" · commanded "+fmt(t.cmd,1,"°"));
  set("trBtn",t.brand===4?"on another CAN bus: engage on the program's screen":t.presses?"heard · pressed "+t.presses+"×":"not heard yet: press it");
  set("trSent",t.sent+(t.on?" · steer":" · do not steer"));
  return;}
 set("canFind",on.length?"Heard: "+on.map(f=>CAN_KNOWN[canKey(f)]+" (0x"+canKey(f).slice(1)+", "+f.hz+" Hz)").join("; "):canLive()?"No steering controller heard":"Nothing heard on the CAN bus",on.length?"ok":canLive()?"":"warn");
 const b=on.map(f=>CAN_STEER[canKey(f)]).find(x=>x),o=b&&$("fs").tractorBrand.querySelector('option[value="'+b+'"]');
 if(t)tip("A Keya is on the bus and steers: the brand chosen ("+t.name+") is not used.",false,"warn");
 else if(o)tip("To steer it: Tractor's own steering, "+o.textContent+", in",true);
 else if(on.length)tip("This firmware does not steer it: a recording of its bus (below) is what it takes to add it."+other);
 else if(!canLive())tip(CAN_MUTE,false,"warn");
 else tip("Only a tractor sold ready for autosteer has one. One may stay silent until its brand is chosen in",true);
 if(o&&other)$("trTip").append("."+other);}
$("canPause").addEventListener("click",()=>{canPaused=!canPaused;$("canPause").textContent=canPaused?"Go on":"Pause";if(canJ)renderCan();});
$("canClear").addEventListener("click",async()=>{try{await getJ("/api/can",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"act=clear"});}catch(e){return;}canPaused=false;$("canPause").textContent="Pause";await pollCan();});
$("canFilter").addEventListener("input",()=>{if(canJ)renderCan();});
$("canCsv").addEventListener("click",()=>{
 if(!canJ||!canJ.list.length){set("canNote","nothing heard yet","warn");return;}
 const q=v=>'"'+String(v).replace(/"/g,'""')+'"';
 const lines=["identifier,bits,what,hz,frames,last_bytes,last_ms_ago"].concat(canJ.list.map(f=>["0x"+canKey(f).slice(1),f.x?29:11,q(canWhat(f)),f.hz,f.n,f.d,f.ago].join(",")));
 const d=new Date(),p=x=>String(x).padStart(2,"0"),name="can-"+d.getFullYear()+p(d.getMonth()+1)+p(d.getDate())+"-"+p(d.getHours())+p(d.getMinutes())+".csv";
 const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([lines.join("\n")+"\n"],{type:"text/csv"}));
 a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),60000);
 set("canNote","saved in Downloads ("+name+")","ok");});

// ---- "Record": every frame with its time (GET /api/can?from=N, zCanMonitor.ino canLogText) and the step it came in, saved as
// one file in SavvyCAN's own CSV; the steps are its markers, in the notes at the file's end (SavvyCAN V243; lognotes.h)
const CR_STEPS=[[10,"wheels straight","Engine running, tractor standing, wheels straight. Touch nothing."],[15,"turning to full left","Turn the steering wheel slowly to full left and hold it there."],
 [20,"turning to full right","Turn it slowly to full right and hold it there."],[10,"back to straight","Back to straight."],
 [15,"tractor's autosteer button, 3 times","Press the tractor's own autosteer button 3 times, 2 seconds apart."],
 [30,"other guidance steering","If another guidance system is on the tractor: drive slowly in an open field and engage it. If not: Stop and save."]];
const CR_HEAD="Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n";
let cr=null,crShut=false,crSavedAt=-1e9;      /* crShut: the page is about to load again, nothing new is recorded */
const crWait=ms=>new Promise(r=>setTimeout(r,ms));
const crFetch=u=>Promise.race([fetch(u,{cache:"no-store"}).then(async r=>{if(!r.ok)throw new Error("HTTP "+r.status);return r.text();}),crWait(5000).then(()=>{throw new Error("no answer");})]);
function crNextStep(){const c=cr;if(++c.step>=CR_STEPS.length){c.stop="done";return;}
 c.until=Date.now()+CR_STEPS[c.step][0]*1000;c.marks.push([performance.now(),CR_STEPS[c.step][1]]);crShow();}
function crShow(){const c=cr;$("crGo").classList.toggle("hidden",!!c);for(const i of ["crNext","crStop","crStep"])$(i).classList.toggle("hidden",!c||c.step<0);$("crWho").disabled=!!c;
 if(!c||c.step<0||c.step>=CR_STEPS.length)return;
 set("crStep",CR_STEPS[c.step][2]);$("crNext").classList.toggle("hidden",c.step===CR_STEPS.length-1);
 const left=Math.max(0,Math.ceil((c.until-Date.now())/1000));
 set("crNote","step "+(c.step+1)+" of "+CR_STEPS.length+" · "+left+" s left · "+(c.rows.length?c.rows.length+" frames of "+c.ids.size+" identifiers":"nothing heard yet: check CAN H and CAN L")+(c.lost+c.missed?" · "+(c.lost+c.missed)+" lost":""),c.rows.length?"":"warn");}
function crRead(c,t){                                    // one answer; true: there is more to ask for at once
 const nl=t.indexOf("\n"),h=t.slice(0,Math.max(0,nl)).split(",").map(Number);
 if(h.length!==3||h.some(isNaN))throw new Error("not the module's answer");
 if(h[1]<c.from){c.stop="the module restarted";return false;}
 c.lost+=h[0]-c.from;c.from=h[1];c.missed=h[2]-c.missed0;
 const L=t.slice(nl+1).split("\n");L.pop();
 for(const l of L){
  const us=parseInt(l.slice(0,8),16),x=l[8]==="x",id=l.slice(9,17),d=l.slice(17).match(/../g)||[];
  if(c.us>=0)c.t+=(us-c.us)>>>0;c.us=us;                  /* the module's micros() starts again every 71 minutes */
  c.rows.push(String(c.t).padStart(9,"0")+","+id+","+x+",Rx,0,"+d.length+","+d.map(b=>b+",").join("")+"\n");
  const k=(x?"x":"s")+id,e=c.ids.get(k);if(e)e.n++;else c.ids.set(k,{id:parseInt(id,16),x:x,n:1});}
 if(L.length)c.t0=Math.min(c.t0,performance.now()-c.t/1000);   /* the browser's clock at the file's time 0: the steps' times, also on a silent bus */
 return L.length>=300;}
function crSave(c){
 const d=new Date(),p=x=>String(x).padStart(2,"0"),name="can-recording-"+d.getFullYear()+p(d.getMonth()+1)+p(d.getDate())+"-"+p(d.getHours())+p(d.getMinutes())+".csv",lost=c.lost+c.missed;
 const ids=[...c.ids.values()].sort((a,b)=>(a.x-b.x)||(a.id-b.id)).map(f=>"- 0x"+canKey(f).slice(1)+": "+f.n+" frames"+(canWhat(f)?" · "+canWhat(f):""));
 const L=["# SavvyCAN log notes v1","title: Tractor CAN bus, recorded by the steer module","saved: "+d.toISOString().slice(0,19)+"Z","log: "+name,"frames: "+c.rows.length,"",
  "## System",$("crWho").value.trim()||"tractor not written","","## Setup",fwNow()+" on an AiO v4.5, CAN3, 250 kbit/s, only listening","",
  "## Observations",(lost?lost+" frames or more were lost on the way":"No frame lost")+(c.stop&&c.stop!=="done"?". Cut short: "+c.stop:""),...ids,"",
  "## Markers",...c.marks.map(m=>"- "+Math.max(0,(m[0]-c.t0)/1000).toFixed(6)+" s: "+m[1])];
 const notes=L.map(x=>x?"# "+x.replace(/%/g,"%25").replace(/,/g,"%2C"):"#").join("\n")+"\n";   /* (its way of writing commas there) */
 const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([CR_HEAD].concat(c.rows,notes),{type:"text/csv"}));
 a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),60000);crSavedAt=performance.now();
 set("crNote",c.rows.length+" frames of "+c.ids.size+" identifiers saved in Downloads ("+name+")"+(lost?" · "+lost+" or more lost on the way":"")+(c.stop&&c.stop!=="done"?" · cut short: "+c.stop:""),lost||(c.stop&&c.stop!=="done")?"warn":"ok");}
async function crRun(){
 if(cr||busy||crShut)return;
 const c=cr={from:0,rows:[],ids:new Map(),t:0,t0:Infinity,us:-1,lost:0,missed0:0,missed:0,marks:[],step:-1,until:0,stop:"",fails:0};
 crShow();set("crNote","asking the module…");
 try{const j=JSON.parse(await crFetch("/api/can"));if(j.row===undefined)throw new Error("this firmware cannot record: install the newest");c.from=j.row;c.missed0=j.missed;}
 catch(e){cr=null;crShow();set("crNote","not started: "+e.message,"bad");return;}
 crNextStep();
 while(!c.stop){
  let more=false;
  try{const a=await crFetch("/api/can?from="+c.from);if(crShut)break;more=crRead(c,a);c.fails=0;}   /* (after a restart: the new start's frames) */
  catch(e){if(++c.fails>=5)c.stop="the module stopped answering ("+e.message+")";}
  if(busy&&!c.stop)c.stop="a firmware update started";
  if(!c.stop&&Date.now()>=c.until)crNextStep();
  if(!c.stop){crShow();if(!more)await crWait(c.fails?1000:200);}
 }
 if(c.stop==="done")try{for(let k=0;k<20&&crRead(c,await crFetch("/api/can?from="+c.from));k++);}   /* the frames since the last answer; 20 answers at most */
 catch(e){c.stop="no answer for the last frames ("+e.message+")";}
 cr=null;crShow();
 if(c.rows.length)crSave(c);else set("crNote",(c.stop==="done"?"nothing heard on the bus":c.stop)+": no file. Check CAN H and CAN L, the CAN chip (U17, with D5), and that the tractor's ignition is on.","bad");
}
// the module restarted (pollStatus): the recording is saved before the page is loaded again, and the browser gets time to take the file
async function crEnd(){crShut=true;if(cr&&!cr.stop)cr.stop="the module restarted";while(cr)await crWait(100);await crWait(Math.max(0,crSavedAt+2000-performance.now()));}
$("crGo").addEventListener("click",crRun);
$("crNext").addEventListener("click",()=>{if(cr&&!cr.stop)crNextStep();});
$("crStop").addEventListener("click",()=>{if(cr)cr.stop="done";});

// ---- one request at a time to the module, at 1 Hz
let tickN=0;
async function tick(){
 tickN++;
 if(busy&&!waitingBoot)return;                        // the upload has the module to itself
 await pollStatus();
 if(lastS&&!busy&&(ghAt===0||Date.now()-ghAt>6*3600e3))ghCheck();   // GitHub, not waited for
 if(!online)return;
 if(tab==="log"||tickN%5===0)await pollLog();
 if(tab==="gps"){await pollGps();await pollRp();if(Date.now()<umUntil)await pollUm();}
 if(tab==="can"&&!cr)await pollCan();                  // (a recording has the module to itself)
}
// after a reload for a restart: the same tab, and the update's result
try{const t=sessionStorage.getItem("tab"),m=sessionStorage.getItem("fwMsg");sessionStorage.removeItem("tab");sessionStorage.removeItem("fwMsg");
 if(t&&$("t-"+t))show(t);if(m)fwMsg(m,"ok");}catch(e){}
(async function loop(){try{await tick();}finally{setTimeout(loop,1000);}})();   /* whatever goes wrong in one round, the page goes on asking */
</script>
</body>
</html>
)WEBPAGE";

#endif
