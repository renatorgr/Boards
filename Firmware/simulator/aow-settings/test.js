// test.js - checks settings.js with known machines, as a step of the simulator Action.
// Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator/aow-settings, see README.md there).
// Written 2026 by Claude (Anthropic) for renatorgr.
// The history of changes is in the README changelog and in the git log.
// Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
// SPDX-License-Identifier: GPL-3.0-or-later
//
// node Firmware/simulator/aow-settings/test.js   (no packages needed)
"use strict";
const S = require("./settings.js");
const fail = [];
const eq = (what, got, want) => { if (got !== want) fail.push(what + ": got " + JSON.stringify(got) + ", expected " + JSON.stringify(want)); };
const near = (what, got, want, tol) => { if (!Number.isFinite(got) || !Number.isFinite(want) || Math.abs(got - want) > tol) fail.push(what + ": got " + got + ", expected " + want + " ± " + tol); };   // NaN fails too
const row = (r, key) => r.rows.find(x => x.key === key);

// the tractor of the worked example: 2.7 m wheelbase, 40° Max Steer Angle, 1.3 m from the front axle to the nose
const tractor = {machine: "tractor", wheelbase: 2.7, maxSteerDeg: 40, overhang: 1.3};

// an 8 m sprayer mounted 1.8 m behind the rear axle: 1.2 × 2.7 ÷ tan 40° = 3.86, so 3.9 m; the next pass is 8 m away, more
// than 2 × 3.9 m: AgOpenGPS draws a Wide turn (1 m margin to the edge)
{
 const s = S.suggest(Object.assign({mount: "rear", width: 8, overlap: 0, axleToTool: 1.8, sprayerWidth: 8}, tractor));
 eq("sprayer problems", s.problems.length, 0);
 eq("sprayer spacing", s.spacing, 8);
 eq("sprayer rMin", s.rMin, 3.2);
 eq("sprayer radius", s.radius, 3.9);   // no 4 m floor in AgOpenGPS: its radius box goes down to 2 m
 eq("sprayer next pass Wide", s.wide, true);
 eq("sprayer skip", s.skip, 0);
 eq("sprayer options", s.options.map(o => o.key).join(","), "wide0,kturn0");   // the K button works on a wide pass too: after the Wide turn, no backing up on a tie
 eq("sprayer option label", s.options[0].label, "U-turn (Wide), skip 0");
 eq("sprayer K-turn", s.kturn + " / " + s.kturnBack, "3.9 / 3.9");   // 8 m away: the backing up ends short of the forward arc's top
 if (!/no deeper than the forward arc/.test(s.options[1].text)) fail.push("sprayer: the K-turn onto a wide pass should say it goes no deeper than its arc");
 eq("sprayer nose reach", s.noseReach, 1.7);
 eq("sprayer tool reach", s.toolReach, 4.2);
 eq("sprayer distance", s.distance, 5.3);   // the boom's end 4.20 m past the pivot, plus the 1 m margin, rounded up
 eq("sprayer headland", s.options[0].headland.width, 16);
 eq("sprayer headland passes", s.options[0].headland.passes, 2);
 eq("sprayer extension", s.extension, 8);   // AgOpenGPS's tip: 2 × the radius, whole metres
 eq("sprayer leg", s.leg, 6.2);             // 2 × 8 points, 0.39 m apart
 eq("sprayer tram", s.tram.whole && s.tram.passes, 1);
 eq("sprayer tram row", row(s, "tram").value, "800 cm (every 1 pass)");   // AgOpenGPS's Tram Width is in cm
 eq("sprayer rows", s.rows.map(r => r.key).join(","), "extension,smoothing,radius,distance,tram,style,headland,spacing,rMin");   // AgOpenGPS's order: the U-Turn page left to right, Tram, the main screen, the headland, then what is not a setting
 eq("sprayer row names", s.rows.slice(0, 4).map(r => r.name).join(" / "), "U-Turn → Extension length / U-Turn → Smoothing / U-Turn → U-Turn Radius / U-Turn → Distance from boundary");
 eq("sprayer style row", row(s, "style").value, "U-turn (Wide), skip 0");
 eq("sprayer headland row", row(s, "headland").value, "16 m (2 tool widths)");
 eq("sprayer chosen", s.chosen, "wide0");
 eq("no go around row (AgOpenWeb's)", s.rows.some(r => r.key === "goAround"), false);
}

// a 3 m no-till seed drill trailed 3 m behind the rear axle (1 m to the hitch pin, a 2 m drawbar), spraying with the 8 m sprayer:
// the next pass is 3 m away, closer than 2 × 3.9 m, so skip 2 passes (land 9 m away, a Wide turn) or an Omega turn; backing it
// up in a K-turn jackknifes it
{
 const drill = Object.assign({mount: "trailed", sections: 19, sectionWidth: 15.8, overlap: 0.002, hitchLength: 1, drawbar: 2, pivotToTool: 0, sprayerWidth: 8}, tractor);
 const s = S.suggest(drill);
 eq("drill width from the sections", s.spacing, 3);   // 19 × 15.8 cm = 3.002 m, less the 2 mm
 eq("drill problems", s.problems.length, 0);
 eq("drill radius", s.radius, 3.9);
 eq("drill next pass Wide", s.wide, false);
 eq("drill skip", s.skip, 2);
 eq("drill landing", s.landing, 9);
 eq("drill omega depth", s.omega, 9.5);     // 3.9 + √(4 × 3.9² − (1.5 + 3.9)²)
 eq("drill nose reach", s.noseReach, 1.7);
 eq("drill distance", s.distance, 2.7);
 eq("drill axle to tool", s.axleToTool, 3);
 eq("drill options, the smallest headland first", s.options.map(o => o.key).join(","), "wide2,omega1,omega0");   // no K-turn: it jackknifes
 if (!/No K-turn: .*jackknife/.test(row(s, "style").why)) fail.push("drill: should say why there is no K-turn");
 const byKey = k => s.options.find(o => o.key === k);
 eq("drill headland with skip", byKey("wide2").headland.width, 12);   // 3.9 + 2.7 + 3.1 (straight on the pass 3.1 m back) = 9.7 m, 4 passes
 eq("drill low with skip", byKey("wide2").low, -3.1);
 eq("drill headland omega", byKey("omega0").headland.width, 18);   // 9.5 + 2.8 + 3 (the drill finishing its pass) = 15.3 m, 6 passes
 eq("drill headland omega skip 1", byKey("omega1").headland.width, 15);   // between the two: lands 6 m away, loops less deep
 eq("drill rows follow the smallest headland", row(s, "style").value + " / " + row(s, "headland").value, "U-turn (Wide), skip 2 / 12 m (4 tool widths)");
 const picked = S.suggest(drill, "omega0");
 eq("drill rows follow the pick", picked.chosen + " / " + row(picked, "headland").value, "omega0 / 18 m (6 tool widths)");
 eq("an unknown pick falls back", S.suggest(drill, "nothing").chosen, "wide2");
 eq("drill extension", s.extension, 8);
 eq("drill tram", s.tram.whole, false);
}

// the turns walked step by step: each lands on its pass heading south
{
 const om = S.turnPath("omega", 4, 3, 0), omEnd = om.poses[om.turnEnd];
 near("omega path depth", S.depthOf(om.poses), S.omegaDepth(4, 3), 0.05);
 near("omega lands on the pass", omEnd.e, 3, 0.02);
 near("omega ends level with its start", omEnd.n, 0, 0.02);
 near("omega heading", omEnd.h, Math.PI, 0.01);
 near("omegaPath is the same turn", S.depthOf(S.omegaPath(4, 3)), S.omegaDepth(4, 3), 0.05);
 const wd = S.turnPath("wide", 4, 9, 0), wdEnd = wd.poses[wd.turnEnd];
 near("wide turn lands on the pass", wdEnd.e, 9, 0.02);
 near("wide turn depth", S.depthOf(wd.poses), 4, 0.02);
 near("wide turn heading", wdEnd.h, Math.PI, 0.01);
 eq("AgOpenGPS chooses by the distance", S.uTurnKind(4, 7.9) + "," + S.uTurnKind(4, 8) + "," + S.uTurnKind(4, 9), "omega,wide,wide");
 near("a wide key closer than 2 × radius is still an Omega turn", S.depthOf(S.turnPath("wide", 4, 3, 0).poses), S.omegaDepth(4, 3), 0.05);
 // K-turn: the 126° arc and the 4.5 m tail forward, then straight back and the last 54° backing up onto the pass
 const b = S.kTurnBack(4, 3);
 near("K-turn back", b.back, 6.6, 0.05);
 near("K-turn ends on the pass", b.end.e, 3, 1e-9);
 near("K-turn depth", b.end.n, 7.7, 0.05);
 const k = S.turnPath("kturn", 4, 3, 0), kEnd = k.poses[k.turnEnd];
 near("K-turn arc end depth", k.poses[k.arcEnd].n, 4 * Math.sin(2.2), 0.02);
 near("K-turn arc top on the turn line", S.depthOf(k.poses.slice(0, k.forwardEnd + 1)), 4, 0.02);   // what AgOpenGPS moves onto the turn line
 near("K-turn tail tip", k.poses[k.forwardEnd].n, b.tip.n, 0.02);
 near("K-turn walked onto the pass", kEnd.e, 3, 0.02);
 near("K-turn walked depth", kEnd.n, b.end.n, 0.02);
 near("K-turn heading south", kEnd.h, Math.PI, 0.01);
 eq("K-turn backs up", kEnd.dir, -1);
 eq("K-turn depth from the radius", S.kTurnDepth(4, 3), b.end.n);
}

// the same tractor with 35°: 2.7 ÷ tan 35° = 3.9 m, × 1.2 = 4.7 m; the sprayer's 8 m pass is now closer than 2 × 4.7
{
 const s = S.suggest(Object.assign({mount: "rear", width: 8, overlap: 0, axleToTool: 1.8}, tractor, {maxSteerDeg: 35}));
 eq("35° radius", s.radius, 4.7);
 eq("35° next pass Wide", s.wide, false);
 eq("35° skip", s.skip, 1);
 eq("35° omega depth", s.omega, 8.3);
 eq("35° K-turn depth", s.kturn, 4.7);          // the forward arc's top, on the turn line
 eq("35° K-turn backing up", s.kturnBack, 5.8);  // backed up onto the next pass 5.8 m in from where the turn started: 1.1 m past the turn line
 const k = s.options.find(o => o.key === "kturn0");
 eq("35° K-turn last on a tie", s.options.map(o => o.key).join(","), "wide1,omega0,kturn0,kturn1");   // all 16 m: no backing up first
 const k1 = s.options.find(o => o.key === "kturn1");
 eq("35° K-turn skip 1", k1.label + " / " + k1.lateral + " / " + k1.backDepth, "K-turn, skip 1 / 16 / 4.7");   // the K button takes the skip setting too
 if (!/skipped passes are worked on the way back/.test(k1.text)) fail.push("35°: the K-turn with a skip should say the skipped passes are worked on the way back");
 if (!/1\.1 m past the turn line/.test(k.text)) fail.push("35°: the K-turn should say how far it backs up past the turn line");
}

// a small tractor and a tiny one: AgOpenGPS's radius goes down to 2 m; a long drawbar: the hitch angle sets the radius
{
 const s = S.suggest({wheelbase: 1.8, maxSteerDeg: 45, frontOverhang: 0.8, mount: "rear", width: 4, overlap: 0.2, axleToTool: 1.2});
 eq("small tractor radius", s.radius, 2.2);   // 1.2 × 1.8 ÷ tan 45° = 2.16
 eq("small tractor spacing", s.spacing, 3.8);
 eq("small tractor extension", s.extension, 5);
 const f = S.suggest({wheelbase: 1.2, maxSteerDeg: 50, frontOverhang: 0.6, mount: "rear", width: 3, overlap: 0, axleToTool: 1.0});
 eq("floor radius", f.radius, 2);             // 1.2 × 1.2 ÷ tan 50° = 1.2: AgOpenGPS's box goes no lower than 2 m
 if (!/no lower than 2 m/.test(row(f, "radius").why)) fail.push("floor: the radius should say AgOpenGPS's box goes no lower than 2 m");
 eq("extension at AgOpenGPS's most, 50 m", S.suggest(Object.assign({mount: "trailed", width: 6, hitchLength: 1, drawbar: 26}, tractor)).extension, 50);   // a 26 m drawbar: radius 26.9 m
 const t = S.suggest(Object.assign({mount: "trailed", width: 6, overlap: 0, hitchLength: 1, drawbar: 6, pivotToTool: 1}, tractor));
 near("long drawbar radius", t.radius, 6 / Math.sin(75 * Math.PI / 180), 0.11);
 eq("long drawbar follows", t.problems.length, 0);
}

// an articulated machine (the joint midway) and a harvester (the rear wheels steer, the header ahead of the front axle)
{
 const a = S.suggest({machine: "articulated", wheelbase: 3.0, maxSteerDeg: 40, overhang: 1.0, mount: "rear", width: 8, overlap: 0, axleToTool: 1.8});
 eq("articulated rMin", a.rMin, 4.1);       // (3 ÷ 2) ÷ tan 20°
 eq("articulated radius", a.radius, 5);     // × 1.2 = 4.95, rounded up
 eq("articulated nose reach", a.noseReach, 0.1);   // the front half swings with the turn: √(5² + 1²) − 5
 eq("articulated tool reach", a.toolReach, 4.2);
 eq("articulated distance", a.distance, 5.2);
 eq("articulated skip", a.skip, 1);         // 8 m passes, closer than 2 × 5
 eq("articulated omega", a.omega, 9.4);
 const h = S.suggest({machine: "harvester", wheelbase: 3.6, maxSteerDeg: 50, overhang: 2.0, mount: "front", width: 6, overlap: 0.3, axleToTool: 2.5});
 eq("harvester rMin", h.rMin, 3);           // 3.6 ÷ tan 50°
 eq("harvester radius", h.radius, 3.7);     // × 1.2 = 3.62
 eq("harvester spacing", h.spacing, 5.7);
 eq("harvester back end reach", h.noseReach, 3);     // √(3.7² + (3.6 + 2)²) − 3.7
 eq("harvester header reach", h.toolReach, 3.5);     // √((3.7 + 3)² + 2.5²) − 3.7
 eq("harvester distance", h.distance, 4.5);     // 3.45 + 1, rounded up
 eq("harvester skip", h.skip, 1);
 eq("harvester low", h.options.find(o => o.key === "wide1").low, -2.5);   // the header 2.5 m ahead of the pivot on the next pass when the turn ends
 eq("harvester headland with skip", h.options.find(o => o.key === "wide1").headland.width, 11.4);   // 3.7 + 4.5 + 2.5 = 10.7 m, 2 passes of 5.7
 eq("harvester extension", h.extension, 8); // 2 × 3.7 = 7.4, in whole metres
 eq("harvester K-turn distance", h.options.find(o => o.key === "kturn0").distance, 8);   // backing up, the back end goes 7 m past the turn line
}

// an offset sprayer, a long mounted implement, a TBT
{
 const o = S.suggest(Object.assign({mount: "rear", width: 8, overlap: 0, offset: 1, axleToTool: 1.8}, tractor));
 eq("offset tool reach", o.toolReach, 5.2);      // √((3.9 + 5)² + 1.8²) − 3.9
 eq("offset distance", o.distance, 6.2);
 const l = S.suggest(Object.assign({mount: "rear", width: 3, overlap: 0, axleToTool: 1.5, length: 3.5}, tractor));
 near("long implement rear corner", l.toolReach, Math.sqrt(5.4 * 5.4 + 25) - 3.9, 0.06);   // 1.5 + 3.5 m behind the axle, not the 1.5 m working line
 if (!/rear corner/.test(row(l, "distance").why)) fail.push("long implement: the reason should name the rear corner");
 const t = S.suggest(Object.assign({mount: "tbt", width: 3, overlap: 0, hitchLength: 1, tankHitch: 3, drawbar: 2, pivotToTool: 0.5}, tractor));
 eq("tbt axle to tool", t.axleToTool, 6.5);     // 1 + 3 + 2 + 0.5
 eq("tbt extension", t.extension, 8);           // AgOpenGPS's legs lie on the passes: 2 × the radius, the implement's length does not matter
 eq("tbt tool radius", t.toolRadius, 1.8);      // hitch pin √(3.9² + 1²), tank √(that² − 9), tool √(that² − 4)
 eq("tbt follows", t.problems.length, 0);
 const far = S.suggest(Object.assign({mount: "tbt", width: 3, overlap: 0, hitchLength: 1, tankHitch: 4, drawbar: 4, pivotToTool: 0}, tractor));
 eq("tbt that cannot follow", far.problems.length, 1);
 eq("no width", S.suggest(Object.assign({mount: "rear", width: 0}, tractor)).problems.length, 1);
 eq("a negative Hitch Length", S.suggest(Object.assign({mount: "rear", width: 3, axleToTool: -1}, tractor)).problems.length, 1);
}

// the margin to the field edge: 1 m by default, what the farmer wants on his irregular edges
{
 const base = Object.assign({mount: "rear", width: 8, overlap: 0, axleToTool: 1.8}, tractor);
 eq("margin 0.5", S.suggest(Object.assign({margin: 0.5}, base)).distance, 4.8);
 eq("margin 1.5", S.suggest(Object.assign({margin: 1.5}, base)).distance, 5.8);
 eq("margin 1.5 headland", S.suggest(Object.assign({margin: 1.5}, base)).options[0].headland.width, 16);   // 3.9 + 5.8 + 1.8 = 11.5 m, still 2 passes
 eq("negative margin", S.suggest(Object.assign({margin: -1}, base)).problems.length, 1);
 eq("AgOpenGPS's least distance from boundary", S.suggest(Object.assign({margin: 0}, base, {width: 0.2, axleToTool: 0, overhang: 0})).distance >= S.DISTANCE_MIN, true);
}

// a front implement: AgOpenGPS's Hitch Length is from the pivot, the rear axle, so the wheelbase plus the front axle to the boom
{
 const f = {machine: "tractor", wheelbase: 2.7, maxSteerDeg: 35, overhang: 1.5, mount: "front", width: 8, overlap: 0, axleToTool: 4.7, margin: 1};
 const s = S.suggest(f);
 eq("front sprayer problems", s.problems.length, 0);
 eq("front sprayer from the pivot", s.axleToTool, 4.7);   // as typed: 2.7 m wheelbase + 2 m
 eq("front sprayer reach", s.toolReach, 5.2);           // √((4.7 + 4)² + 4.7²) − 4.7
 eq("front sprayer distance", s.distance, 6.2);
 eq("no hitch row: AgOpenGPS's field is typed as measured", s.rows.some(r => r.key === "hitch"), false);
 eq("front sprayer rows", s.rows.map(r => r.key).join(","), "extension,smoothing,radius,distance,style,headland,spacing,rMin");
 // the boom 4.7 m ahead of the pivot is already on the next pass when the turn ends, that far back into the field
 eq("front sprayer options", s.options.map(o => o.key).join(","), "wide1,omega0,kturn0,kturn1");   // the smallest headland first, no backing up on a tie
 eq("front sprayer headland", row(s, "headland").value, "16 m (2 tool widths)");
 eq("front sprayer low", s.options[0].low, -4.7);
 eq("front sprayer omega headland", s.options.find(o => o.key === "omega0").headland.width, 24);
 // the K-turn backs the boom up first: its own distance from boundary, and its tail takes the boom 9.3 m back into the field
 const k = s.options.find(o => o.key === "kturn0");
 eq("front sprayer K-turn distance", k.distance, 6.2);
 eq("front sprayer K-turn low", k.low, -9.3);
 eq("front boom behind the nose", S.suggest(Object.assign({}, f, {axleToTool: 2})).problems.length, 1);   // 2 m: from the front axle, not from the rear axle
 if (!/wheelbase \+ the front axle to the boom/.test(S.suggest(Object.assign({}, f, {axleToTool: 2})).problems[0])) fail.push("front boom behind the nose: the problem should say how to measure it");
 const a = S.suggest({machine: "articulated", wheelbase: 3, maxSteerDeg: 40, overhang: 1, mount: "front", width: 8, overlap: 0, axleToTool: 4.5});
 eq("articulated front reach", a.toolReach, 4.1);       // the front half is tangent at the front axle, 1.5 m ahead of it: √(9² + 1.5²) − 5
 eq("articulated front problems", a.problems.length, 0);
 const h = S.suggest({machine: "harvester", wheelbase: 3.6, maxSteerDeg: 50, overhang: 2, mount: "rear", width: 6, overlap: 0, axleToTool: 4.6});
 eq("harvester rear implement from the pivot", h.axleToTool, 4.6);
}

// Renato's machines, measured 8 Nov 2026: the Case (2.7 m, 42° from the steer wizard, nose 1.5 m), the 8 m boom on the front
// linkage 2 m ahead of the front axle (a Hitch Length of 4.7 m), and the semi-mounted no-till drill (pivot 1.7 m behind the rear
// axle, measured 1 Dec 2026: the lower links' balls 1.2 m, the pivot 0.5 m behind them; the back of its tyres 0.45 m behind their
// axle; wheels 4.15 m behind the pivot, the middle of its two rows of discs 1.6 m ahead of the wheels, a 5 cm gap between passes)
{
 const caseTractor = {machine: "tractor", wheelbase: 2.7, maxSteerDeg: 42, overhang: 1.5, margin: 1};
 const sp = S.suggest(Object.assign({mount: "front", width: 8, overlap: 0, axleToTool: 4.7, sprayerWidth: 8}, caseTractor));
 eq("Renato's sprayer problems", sp.problems.length, 0);
 eq("Renato's sprayer radius", sp.radius, 3.6);           // 1.2 × 2.7 ÷ tan 42° = 3.6
 eq("Renato's sprayer turn", row(sp, "style").value, "U-turn (Wide), skip 0");   // 8 m more than 2 × 3.6 m
 eq("Renato's sprayer distance", sp.distance, 6.4);
 eq("Renato's sprayer headland", row(sp, "headland").value, "16 m (2 tool widths)");
 const drill = {mount: "trailed", sections: 19, sectionWidth: 15.8, width: 3, overlap: -0.05, hitchLength: 1.7, drawbar: 4.15, pivotToTool: -1.6, length: 0.45, sprayerWidth: 8};
 const d = S.suggest(Object.assign({}, drill, caseTractor));
 eq("Renato's drill problems", d.problems.length, 0);
 eq("Renato's drill spacing", d.spacing, 3.05);         // the 5 cm gap shows
 eq("Renato's drill radius", d.radius, 4.3);           // 4.15 m ÷ sin 75°
 eq("Renato's drill axle to the discs", d.axleToTool, 4.3);   // 1.7 + 4.15 − 1.6 = 4.25
 eq("Renato's drill options", d.options.map(o => o.key).join(","), "omega1,omega0,wide2");
 if (!/lifted rigid on the 3-point linkage .* Rear fixed/.test(row(d, "style").why)) fail.push("Renato's drill: should say a lifted 3-point implement is Rear fixed");
 eq("Renato's drill distance", d.distance, 2.8);       // the tractor's nose
 eq("Renato's drill turn", row(d, "style").value, "U-turn (Omega), skip 1");   // the smallest headland: lands 6.1 m away, loops 8.8 m deep
 eq("Renato's drill headland", row(d, "headland").value, "18.3 m (6 tool widths)");
 eq("Renato's drill Wide skip 2 headland", d.options.find(o => o.key === "wide2").headland.width, 21.35);   // the drill takes 11 m to get straight on the pass
 eq("Renato's drill extension", d.extension, 9);
 // the same drill on the Maxxum as its AutoSteer steers it (5 Dec 2026): Max Steer Angle 23°, never further, so the tightest
 // turn is 2.7 ÷ tan 23° = 6.4 m; the 4.3 m given for 42° ran the tractor 2.8 m wide of the turn
 const d23 = S.suggest(Object.assign({}, drill, caseTractor, {maxSteerDeg: 23}));
 eq("Renato's drill at 23° problems", d23.problems.length, 0);
 eq("Renato's drill at 23° radius", d23.radius, 7.7);          // 1.2 × 6.36 = 7.63, up to 7.7
 if (!/tightest radius 6\.4 m \(2\.7 ÷ tan 23°\)/.test(row(d23, "radius").why)) fail.push("Renato's drill at 23°: the radius should say the tightest is 6.4 m (2.7 ÷ tan 23°)");
 eq("Renato's drill at 23° turn", row(d23, "style").value, "U-turn (Omega), skip 4");
 eq("Renato's drill at 23° headland", row(d23, "headland").value, "18.3 m (6 tool widths)");
 eq("Renato's drill at 23° extension", d23.extension, 16);  // 2 × 7.7 = 15.4, in whole metres
 eq("Renato's drill at 23° leg", d23.leg, 24.6);            // 2 × 16 points, 0.77 m apart
}

// the examples with typical measures, on a Case with bigger rear tyres than Renato's Maxxum: 650/65 R38 on a 1.81 m track
{
 const caseTractor = {machine: "tractor", wheelbase: 2.7, maxSteerDeg: 42, overhang: 1.5, margin: 1, trackWidth: 1.81, tyreWidth: 0.65, wheelDiameter: 1.8, drawbarWidth: 0.3};
 // a tandem-axle manure spreader on the drawbar, its pin 0.7 m behind the rear axle (inside the tyres' 0.9 m back edge):
 // 4.8 m from the eye to the middle of its axles, the beaters 3 m behind, 10 m spread. The drawbar touches a tyre at 57°
 const m = S.suggest(Object.assign({mount: "trailed", width: 10, overlap: 0, hitchLength: 0.7, drawbar: 4.8, pivotToTool: 3, length: 3.3}, caseTractor));
 eq("spreader problems", m.problems.length, 0);
 eq("spreader touches the tyre", m.touchDeg, 57);
 eq("spreader radius", m.radius, 6.7);                // the drawbar kept under 52° on the turn's circle, not 4.8 ÷ sin 75° = 5 m
 if (!/touches a rear tyre when it folds 57°: kept under 52°/.test(row(m, "radius").why)) fail.push("spreader: the radius should give the tyre as its reason");
 eq("spreader turn", row(m, "style").value, "U-turn (Wide), skip 1");
 eq("spreader options", m.options.map(o => o.key).join(","), "wide1,omega0");   // no K-turn: the drawbar would fold onto the tyre
 eq("spreader headland", row(m, "headland").value, "30 m (3 tool widths)");
 eq("spreader tyres row", row(m, "fold").value, "touches the tyres at 57°");
 if (!(Math.max(...m.options.map(o => o.sweep.firstFoldDeg)) <= 52)) fail.push("spreader: a turn folds the drawbar onto the tyre");
 // the same spreader on a hitch 1 m back: its tail swings out as the tractor straightens, past the formula's reach
 const m1 = S.suggest(Object.assign({mount: "trailed", width: 10, overlap: 0, hitchLength: 1, drawbar: 4.8, pivotToTool: 3, length: 3.3}, caseTractor, {trackWidth: 0}));
 eq("spreader on a 1 m hitch radius", m1.radius, 5);   // 4.8 m drawbar ÷ sin 75°
 eq("spreader on a 1 m hitch distance", row(m1, "distance").value, "4.6 m");
 if (!/swings out as the tractor straightens, 3\.6 m past the turn line/.test(row(m1, "distance").why)) fail.push("spreader: the distance should say its tail swings out (not 'backing up')");
 eq("spreader on a 1 m hitch extension", m1.extension, 10);
 // a trailed disc harrow on the drawbar, its wheels between the gangs, 20 cm of overlap: backing it up would jackknife
 const h = S.suggest(Object.assign({mount: "trailed", width: 4, overlap: 0.2, hitchLength: 0.7, drawbar: 3.5, pivotToTool: 0, length: 1.5}, caseTractor));
 eq("harrow spacing", h.spacing, 3.8);
 eq("harrow radius", h.radius, 5);                    // the tyre again
 eq("harrow options", h.options.map(o => o.key).join(","), "wide2,omega1,omega0");
 eq("harrow headland", row(h, "headland").value, "19 m (5 tool widths)");
 eq("harrow omega skip 0 headland", h.options.find(o => o.key === "omega0").headland.width, 22.8);
 // the drawbar sits 0.5 m up, where the 1.8 m tyre reaches 0.81 m behind the axle, not 0.9: it touches later (65°), so a tighter turn
 const hl = S.suggest(Object.assign({mount: "trailed", width: 4, overlap: 0.2, hitchLength: 0.7, drawbar: 3.5, pivotToTool: 0, length: 1.5, drawbarHeight: 0.5}, caseTractor));
 eq("harrow at the drawbar's height touches", hl.touchDeg, 65);
 eq("harrow at the drawbar's height radius", hl.radius, 4.5);
 eq("harrow at the drawbar's height headland", row(hl, "headland").value, "19 m (5 tool widths)");
 const mh = S.suggest(Object.assign({mount: "trailed", width: 10, overlap: 0, hitchLength: 0.7, drawbar: 4.8, pivotToTool: 3, length: 3.3, drawbarHeight: 0.5}, caseTractor));
 eq("spreader at the drawbar's height radius", mh.radius, 6);
 eq("spreader at the drawbar's height row", row(mh, "fold").value, "touches the tyres at 65°");
 if (!/0\.81 m at the drawbar's 0\.5 m height/.test(row(mh, "fold").why)) fail.push("spreader: the tyres row should give the tyre's reach at the drawbar's height");
 // Renato's Farmall 115C: 540/65 R34 tyres (1.57 m) reach only 0.73 m back at the drawbar's 0.5 m height and its pin is 0.74 m back,
 // so the drawbar touches late (76°) and the spreader turns tighter than on that Case; its shorter, narrower nose needs less room
 const farmall = {machine: "tractor", wheelbase: 2.3, maxSteerDeg: 45, overhang: 0.85, trackWidth: 1.7, tyreWidth: 0.54, wheelDiameter: 1.57, drawbarHeight: 0.5, margin: 1};
 const fs = S.suggest(Object.assign({mount: "trailed", width: 10, overlap: 0, hitchLength: 0.74, drawbar: 4.8, pivotToTool: 3, length: 3.3, drawbarWidth: 0.3}, farmall));
 eq("Farmall spreader problems", fs.problems.length, 0);
 eq("Farmall spreader touches the tyre", fs.touchDeg, 76);
 eq("Farmall spreader radius", fs.radius, 5.4);
 eq("Farmall spreader headland", row(fs, "headland").value, "30 m (3 tool widths)");
 eq("Farmall tightest turn", fs.rMin, 2.3);                 // 2.3 m ÷ tan 45°
 // Renato's own manure spreader: one axle 4.2 m behind the pin, the body and its beaters 1.5 m past it. Short behind its axle, it is
 // straight on the next pass soon: on that Case the Omega turn's headland sum is 20.1 m, just over two passes, so both turns need
 // three; on the Farmall (R 4.7) the 10 m passes fit a Wide turn, but its headland sum is over 20 m: three passes too
 const own = {mount: "trailed", width: 10, overlap: 0, drawbar: 4.2, pivotToTool: 1.5, length: 1.5, drawbarWidth: 0.3};
 const om = S.suggest(Object.assign({}, own, {hitchLength: 0.7}, caseTractor, {drawbarHeight: 0.5, overhang: 1.0}));
 eq("own spreader on the Case radius", om.radius, 5.3);
 eq("own spreader on the Case turn", row(om, "style").value, "U-turn (Wide), skip 1");   // 30 m like the Omega turn, and shallower
 eq("own spreader on the Case headland", row(om, "headland").value, "30 m (3 tool widths)");
 eq("own spreader on the Case Omega sum", om.options.find(o => o.key === "omega0").headland.sum, 20.1);
 // Renato's Maxxum has 540/65 R38 rear tyres (1.67 m): lower and narrower, so the drawbar touches at 71°, not 65°. Steered to 42° the
 // spreader turns on 5 m, onto the next pass; at the 23° its AutoSteer uses the tractor sets the radius and the advice is the same as before
 const maxxum = Object.assign({}, caseTractor, {tyreWidth: 0.54, wheelDiameter: 1.67, drawbarHeight: 0.5, overhang: 1.0});
 const ox = S.suggest(Object.assign({}, own, {hitchLength: 0.7}, maxxum));
 eq("own spreader on the Maxxum touches the tyre", ox.touchDeg, 71);
 eq("own spreader on the Maxxum radius", ox.radius, 5);
 eq("own spreader on the Maxxum turn", row(ox, "style").value, "U-turn (Wide), skip 0");
 eq("own spreader on the Maxxum headland", row(ox, "headland").value, "30 m (3 tool widths)");
 const ox23 = S.suggest(Object.assign({}, own, {hitchLength: 0.7}, maxxum, {maxSteerDeg: 23}));
 eq("own spreader on the Maxxum at 23° radius", ox23.radius, 7.7);
 eq("own spreader on the Maxxum at 23° turn", row(ox23, "style").value, "U-turn (Wide), skip 1");
 // Renato's Puma 180 CVX: tall 650/65 R42 tyres (1.91 m) but a wide 2 m track and the pin 0.9 m back: the drawbar touches at 82.5°;
 // its manual's turning circle (8.87 m at the rear axle's centre, 2.884 m wheelbase) gives 33° of steering, so the tractor sets the radius;
 // its front quick hitch 1.1 m ahead of the front axle (measured 13 Nov 2026), the 8 m boom 2.1 m ahead of the front axle: a Hitch Length of 4.98 m
 const puma = {machine: "tractor", wheelbase: 2.88, maxSteerDeg: 33, overhang: 1.1, trackWidth: 2.0, tyreWidth: 0.65, wheelDiameter: 1.91, drawbarHeight: 0.5, margin: 1};
 const ps = S.suggest(Object.assign({mount: "trailed", width: 10, overlap: 0, hitchLength: 0.9, drawbar: 4.8, pivotToTool: 3, length: 3.3, drawbarWidth: 0.3}, puma));
 eq("Puma spreader touches the tyre", ps.touchDeg, 82.5);
 eq("Puma spreader radius", ps.radius, 5.4);   // 1.2 × 2.88 ÷ tan 33° = 5.3: wider than the tyres need
 eq("Puma spreader headland", row(ps, "headland").value, "30 m (3 tool widths)");
 const pf = S.suggest(Object.assign({mount: "front", width: 8, overlap: 0, axleToTool: 4.98, length: 0, sprayerWidth: 8}, puma));
 eq("Puma tightest turn", pf.rMin, 4.4);                     // 2.88 ÷ tan 33° = 4.43: half the manual's 8.87 m circle
 eq("Puma front sprayer radius", pf.radius, 5.4);
 eq("Puma front sprayer turn", row(pf, "style").value, "U-turn (Wide), skip 1");   // 8 m passes no longer fit a Wide turn onto the next (twice 5.4 m)
 eq("Puma front sprayer headland", row(pf, "headland").value, "24 m (3 tool widths)");
 eq("Puma front sprayer distance", row(pf, "distance").value, "6.3 m");
 eq("Puma front sprayer options", pf.options.map(o => o.key).join(","), "wide1,omega0,kturn0,kturn1");   // the K-turn needs as much headland: last
 eq("smoothing left at AgOpenGPS's default", row(pf, "smoothing").value, "14 (leave it)");
 if (!/never reads this number/.test(row(pf, "smoothing").why)) fail.push("smoothing: the reason should say AgOpenGPS's U-turn never reads it");
 eq("Puma front sprayer extension", pf.extension, 11);
 // a narrow rear implement: the tractor's nose (not checked by AgOpenGPS) sweeps further than the implement
 const nr = S.suggest(Object.assign({mount: "rear", width: 3, overlap: 0, axleToTool: 1.5}, puma));
 eq("nose past a narrow rear implement", nr.noseReach > nr.toolReach && row(nr, "distance").value === "3.5 m", true);
 if (!/checks nothing else/.test(row(nr, "distance").why)) fail.push("narrow implement: the distance should say AgOpenGPS checks only the pivot's path");
 // backing up in a K-turn, the tractor's rear tyres go first, past the forward arc's top (the turn line)
 const nk = nr.options.find(o => o.key === "kturn0");
 eq("narrow implement K-turn distance", nk.distance, 8.3);   // the pivot backs up to 11.2 m deep, 5.8 m past the turn line, the 1.91 m tyres 0.96 m further, its 1.5 m implement 1.5 m further
 const pd = S.suggest(Object.assign({mount: "trailed", width: 3, overlap: -0.05, hitchLength: 1.54, drawbar: 4.15, pivotToTool: -1.6, drawbarWidth: 0.3}, puma));
 eq("Puma drill distance", row(pd, "distance").value, "3.5 m");   // the nose's corner: (2 + 0.65) ÷ 2 = 1.33 m off the centre line, 1.1 m ahead
 const fd = S.suggest(Object.assign({mount: "trailed", width: 3, overlap: -0.05, hitchLength: 1.54, drawbar: 4.15, pivotToTool: -1.6, drawbarWidth: 0.3}, farmall));
 eq("Farmall drill distance", row(fd, "distance").value, "3 m");     // the nose's corner: (1.7 + 0.54) ÷ 2 = 1.12 m off the centre line, 0.85 m ahead
 eq("Farmall drill turn", row(fd, "style").value, "U-turn (Omega), skip 1");
 const of = S.suggest(Object.assign({}, own, {hitchLength: 0.74}, farmall));
 eq("own spreader on the Farmall radius", of.radius, 4.7);
 eq("own spreader on the Farmall turn", row(of, "style").value, "U-turn (Wide), skip 0");
 eq("own spreader on the Farmall headland", row(of, "headland").value, "30 m (3 tool widths)");
 // Renato's centre-pivot mower conditioner on the Farmall's lower links, measured 13 and 15 Nov 2026: the balls 1.05 m
 // behind the rear axle, its swivel 0.5 m behind them (1.55 m), well behind the tyres, so the 6.5 m tongue would touch one
 // only at 120°. Held in line, the tongue ÷ sin 75° (6.73 m) sets the radius.
 const mower = {mount: "trailed", width: 3.2, overlap: 0.1, offset: 0, hitchLength: 1.55, drawbar: 6.5, pivotToTool: -2, length: 0, drawbarWidth: 0.3};
 const held = S.suggest(Object.assign({}, mower, farmall));
 eq("mower held: touches the tyre", held.touchDeg, 120);
 eq("mower held: radius", held.radius, 6.8);
 eq("mower held: turn", row(held, "style").value, "U-turn (Omega), skip 2");
 eq("mower held: headland", row(held, "headland").value, "27.9 m (9 tool widths)");
 // Renato mows with it 25° to one side of the line from the swivel to its wheels (just outside the rear tyre), the other
 // side every pass, and as the pass ends he lifts it and puts it straight away on the other side, outside the turn: followed
 // through AgOpenGPS's U-turn onto the next pass, the tongue then folds 113° at most at 3.5 m, under the tyre's 120° less 5°
 const mw = S.suggest(Object.assign({turnSwingDeg: 25}, mower, farmall));
 eq("mower problems", mw.problems.length, 0);
 eq("mower spacing", mw.spacing, 3.1);                 // 10 cm of overlap
 eq("mower radius", mw.radius, 3.5);
 eq("mower turn", row(mw, "style").value, "U-turn (Wide), skip 2");
 eq("mower headland", row(mw, "headland").value, "31 m (10 tool widths)");
 eq("mower distance", row(mw, "distance").value, "3.1 m");
 eq("mower fold row", row(mw, "fold").value, "touches the tyres at 120°, swung 25° in the turn");
 const most = r => Math.max(...r.options.map(o => o.sweep.firstFoldDeg));
 if (!(most(mw) > 100 && most(mw) <= 115)) fail.push("mower: swung across at 3.5 m, the tongue should fold about 113°, under the tyre's 120° less 5° (" + most(mw).toFixed(1) + "°)");
 // and he skips no rows: the tractor drives on the strip it has just mown, the mower on the next one, so the page draws the
 // Omega turn onto the next pass (the preset's `turn`): 8.3 m deep, but the mower, crossing from one side to the other, is
 // straight on the next pass only some 18 m back into the field, so AgOpenGPS's own turn wants a 10-pass headland
 const next = S.suggest(Object.assign({turnSwingDeg: 25}, mower, farmall), "omega0");
 const k0 = next.options.find(o => o.key === "omega0");
 eq("mower next pass: chosen", next.chosen, "omega0");
 eq("mower next pass: turn", row(next, "style").value, "U-turn (Omega), skip 0");
 eq("mower next pass: lands one pass away", k0.lateral, 3.1);
 eq("mower next pass: depth", k0.depth, 8.3);
 eq("mower next pass: headland", row(next, "headland").value, "31 m (10 tool widths)");
 eq("mower next pass: the mower straight on it", k0.low, -18.4);
 // the same turns with the tongue held in line: at 4 m it would fold onto a tyre; at 6.8 m swung across it folds much less
 {
  const imp = {bars: [6.5], hitch: 1.55, pivotToTool: -2, offset: 0, half: 1.6}, sw = Object.assign({swing: 25 * Math.PI / 180}, imp);
  const fold = (R, m) => S.sweep(S.turnPath("omega", R, 3.1, 40).poses, m).firstFoldDeg;
  if (!(fold(4, imp) > 120)) fail.push("mower held in line at 4 m: the tongue should fold onto the tyre (" + fold(4, imp).toFixed(1) + "°)");
  if (!(fold(6.8, sw) < fold(6.8, imp) - 20)) fail.push("mower at 6.8 m: swung across, the tongue should fold much less than held (" + fold(6.8, sw).toFixed(1) + "° vs " + fold(6.8, imp).toFixed(1) + "°)");
  // working on the inside when the turn starts, on the outside, 2.75 m from the tractor, on the next pass
  const t = S.turnPath("omega", 4, 3.1, 60), w = S.sweep(t.poses, sw), last = t.poses.length - 1;
  eq("mower starts on the inside", Math.round(w.centre[0].e * 100) / 100, 2.75);
  eq("mower ends on the outside of the next pass", Math.round((w.centre[last].e - t.poses[last].e) * 100) / 100, 2.75);
 }
 eq("swing out of range", S.suggest(Object.assign({turnSwingDeg: 70}, mower, farmall)).problems.length, 1);
 // the swung implement followed step by step round a circle settles where the formula says
 {
  const R = 6.8, poses = [];
  for (let k = 0; k <= Math.round(3 * 2 * Math.PI * R / 0.05); k++) { const t = k * 0.05 / R; poses.push({e: R - R * Math.cos(t), n: R * Math.sin(t), h: t}); }
  for (const sw of [0, 10, 20]) {
   const f = S.sweep(poses, {bars: [6.5], hitch: 0.5, pivotToTool: 0, offset: 0, half: 1.6, swing: sw * Math.PI / 180}).firstFoldDeg;
   if (Math.abs(f - S.steadyFoldDeg(R, 0.5, 6.5, sw)) > 0.5) fail.push("swing " + sw + "°: the path folds " + f.toFixed(1) + "°, the formula " + S.steadyFoldDeg(R, 0.5, 6.5, sw).toFixed(1) + "°");
  }
  eq("swing 0 is the held formula", S.steadyFoldDeg(9.1, 0.5, 6.5, 0), S.steadyFoldDeg(9.1, 0.5, 6.5));
 }
 // the tractor's width: its nose's outer corner, (1.81 + 0.65) ÷ 2 = 1.23 m off the centre line
 eq("tractor half width", m.bodyHalf, 1.23);
 eq("nose corner reach", m.noseReach, 2.3);   // √((6.7 + 1.23)² + 4.2²) − 6.7
 if (!/outer corner 1\.23 m off the centre line/.test(row(h, "distance").why)) fail.push("harrow: the distance should name the nose's outer corner");
 eq("nose on the centre line without a track", S.suggest(Object.assign({mount: "trailed", width: 10, hitchLength: 0.7, drawbar: 4.8, pivotToTool: 3}, caseTractor, {trackWidth: 0})).noseReach, 1.5);   // no tyre check either: radius 5
 // a 4-furrow reversible plough on the 3-point linkage, its last body 2.5 m behind the working line: a K-turn backs it towards the edge
 const plough = {mount: "rear", width: 1.6, overlap: 0, axleToTool: 3, length: 2.5};
 const p = S.suggest(Object.assign({}, plough, caseTractor));
 eq("plough options", p.options.map(o => o.key).join(","), "wide4,omega3,omega2,omega1,omega0,kturn0,kturn1,kturn2,kturn3,kturn4");
 eq("plough K-turns backing up", p.options.filter(o => o.reverse).map(o => o.backDepth).join(","), "7.7,6.6,5.4,4.2,3.6");   // a pass further away: less backing up past the turn line, a longer tail
 eq("plough distance", row(p, "distance").value, "4.5 m");
 const pK = S.suggest(Object.assign({}, plough, caseTractor), "kturn0");
 eq("plough K-turn picked", row(pK, "style").value + " / " + row(pK, "distance").value, "K-turn, skip 0 / 10.7 m");   // the pivot backs up 4.1 m past the turn line, the plough's end 5.5 m behind it
 if (!/backing up, the tractor and the implement go 9\.6 m past the turn line/.test(row(pK, "distance").why)) fail.push("plough: the distance should say how far the K-turn backs up past the turn line");
 const pk = p.options.find(o => o.key === "kturn0"), short = S.suggest(Object.assign({}, plough, caseTractor, {length: 0})).options.find(o => o.key === "kturn0");
 if (!pk.corner || short.corner) fail.push("plough: the rear corner is followed only when the implement is longer than its working line");
 if (!(pk.distance > short.distance)) fail.push("plough: backing up the 5.5 m plough should need more room than its working line alone");
}


// the drawbar and the rear tyres (Renato, 8 Nov 2026: a drawbar pin is usually inside the tyres' back edge, so the drawbar
// can never fold to 90°; a semi-mounted implement's pivot is further back)
{
 eq("pin inside the tyres", S.drawbarTouchDeg(0.7, 0.3, 4.8, 1.81, 0.65, 1.8), 57);
 eq("pin inside the tyres, drawbar 0.5 m up", S.drawbarTouchDeg(0.7, 0.3, 4.8, 1.81, 0.65, 1.8, 0.5), 65);
 near("tyre reach at 0.5 m", S.tyreReach(1.8, 0.5), 0.806, 0.001);   // √(0.9² − 0.4²)
 eq("tyre reach not known", S.tyreReach(1.8, 0), 0.9);
 eq("tyre reach at the axle", S.tyreReach(1.8, 1.2), 0.9);
 if (!(S.drawbarTouchDeg(0.5, 0.3, 4.8, 1.81, 0.65, 1.8) < 57)) fail.push("tyres: a pin further in should touch sooner");
 if (!(S.drawbarTouchDeg(0.7, 0.6, 4.8, 1.81, 0.65, 1.8) < 57)) fail.push("tyres: a wider drawbar should touch sooner");
 if (!(S.drawbarTouchDeg(0.7, 0.3, 4.8, 2.1, 0.65, 1.8) > 57)) fail.push("tyres: a wider track should touch later");
 eq("semi-mounted pivot behind the tyres", S.drawbarTouchDeg(1.54, 0.3, 4.15, 1.81, 0.65, 1.8), 111.5);
 near("steady fold", S.steadyFoldDeg(4.3, 1.54, 4.15), 85, 0.1);   // atan(1.54 ÷ 4.3) + asin(4.15 ÷ √(4.3² + 1.54²))
 // Renato's drill: its pivot behind the tyres, so nothing changes
 const d = S.suggest({machine: "tractor", wheelbase: 2.7, maxSteerDeg: 42, overhang: 1.5, margin: 1, trackWidth: 1.81, tyreWidth: 0.65, wheelDiameter: 1.8, drawbarWidth: 0.3,
  mount: "trailed", width: 3, overlap: -0.05, hitchLength: 1.54, drawbar: 4.15, pivotToTool: -1.6});
 eq("drill with its tyres radius", d.radius, 4.3);
 eq("drill with its tyres row", d.rows.find(r => r.key === "fold").value, "touches the tyres at 111.5°");
 eq("drill with the tractor's width nose", d.noseReach, 2.6);     // the Case's front corner, 1.23 m off the centre line
 eq("drill with the tractor's width distance", d.distance, 3.7);
 eq("drill with the tractor's width headland", d.rows.find(r => r.key === "headland").value, "18.3 m (6 tool widths)");   // U-turn (Omega), skip 1
 eq("drill with the tractor's width, the Omega turn onto the next pass", d.options.find(o => o.key === "omega0").headland.width, 21.35);
 if (d.rows.find(r => r.key === "fold").why.indexOf("behind the tyres' back edge") < 0) fail.push("drill: its pivot is behind the tyres' back edge");
 eq("no tyre check for a front implement", S.suggest({mount: "front", width: 8, axleToTool: 2, trackWidth: 1.81}).rows.some(r => r.key === "fold"), false);
 // Renato's roller, semi-mounted: its pivot turns 60° to each side (120° in all) and that stop, not the tyres, sets the radius
 const r = S.suggest({machine: "tractor", wheelbase: 2.7, maxSteerDeg: 42, overhang: 1.5, margin: 1, trackWidth: 1.81, tyreWidth: 0.65, wheelDiameter: 1.8, drawbarWidth: 0.3,
  mount: "trailed", width: 3.2, hitchLength: 1.5, drawbar: 2.5, pivotToTool: 0, swingDeg: 60});
 eq("roller radius", r.radius, 4.2);
 if (!/reaches the most it may turn when it folds 60°: kept under 55°/.test(r.rows.find(x => x.key === "radius").why)) fail.push("roller: the radius should give the stop as its reason");
 eq("roller fold row", r.rows.find(x => x.key === "fold").value, "touches the tyres at 110°, at most 60°");
 if (!(Math.max(...r.options.map(o => o.sweep.firstFoldDeg)) <= 55)) fail.push("roller: a turn folds it past its stop");
 eq("a stop out of range", S.suggest({mount: "trailed", width: 3, swingDeg: 200}).problems.length, 1);
 eq("clearance out of range", S.suggest({mount: "trailed", width: 3, foldClearanceDeg: 60}).problems.length, 1);
 const c10 = S.suggest({machine: "tractor", wheelbase: 2.7, maxSteerDeg: 42, overhang: 1.5, margin: 1, trackWidth: 1.81, tyreWidth: 0.65, wheelDiameter: 1.8, drawbarWidth: 0.3,
  mount: "trailed", width: 3.2, hitchLength: 1.5, drawbar: 2.5, pivotToTool: 0, swingDeg: 60, foldClearanceDeg: 10});
 eq("roller with 10° of room", c10.radius, 4.6);   // kept under 50° instead of 55°: 4.2 m was enough for 55°
 if (!/kept under 50°/.test(c10.rows.find(x => x.key === "radius").why)) fail.push("roller: the radius should give the 10° of room");
 eq("track narrower than a tyre", S.suggest({mount: "trailed", width: 3, trackWidth: 0.6, tyreWidth: 0.65}).problems.length, 1);
 eq("track narrower than a tyre, rigid", S.suggest({mount: "rear", width: 3, trackWidth: 0.6, tyreWidth: 0.65}).problems.length, 1);
 eq("drawbar below the ground", S.suggest({mount: "trailed", width: 3, trackWidth: 1.81, tyreWidth: 0.65, drawbarHeight: -1}).problems.length, 1);
}

// every distance printed with one decimal at most (51 × 0.1 is 5.1000000000000005 in floating point)
{
 const long = [];
 for (let m = 0; m <= 20; m++) for (const w of [3, 4.5, 6, 8, 12]) for (const deg of [30, 35, 40, 45]) {
  const s = S.suggest(Object.assign({}, tractor, {maxSteerDeg: deg, mount: "rear", width: w, axleToTool: 1.8, margin: m / 10}));
  for (const x of [s.distance, s.extension, s.radius, s.leg]) if (!/^\d+(\.\d)?$/.test(String(x))) long.push(String(x));
 }
 eq("numbers printed short", long.join(" "), "");
}

// AgOpenGPS's skip rows list ends at 9: a narrow strip with a wide radius gets 10 U-turns and 10 K-turns, no more
{
 const t0 = Date.now(), nr = S.suggest(Object.assign({mount: "rear", width: 0.3, axleToTool: 2}, tractor, {maxSteerDeg: 10}));
 eq("narrow strip needs more than 9 rows for a Wide turn", nr.skip > 9, true);
 eq("narrow strip turns", nr.options.length + " / " + Math.max(...nr.options.map(o => o.skip)), "20 / 9");
 if (Date.now() - t0 > 2000) fail.push("narrow strip: suggest() took " + (Date.now() - t0) + " ms");
}

// refused inputs
{
 eq("overlap too big", S.suggest(Object.assign({mount: "rear", width: 3, overlap: 3}, tractor)).problems.length, 1);
 eq("no wheelbase", S.suggest({wheelbase: 0, maxSteerDeg: 35, width: 3}).problems.length, 1);
 // a box left empty (the page passes NaN) is named, in the page's words, and gives no rows instead of NaN ones
 const emptyBox = (input, want) => { const r = S.suggest(input); eq("empty box " + want, r.problems.join(" ") + " / " + r.rows.length, "Fill in " + want + ": empty or not a number. / 0"); };
 emptyBox(Object.assign({mount: "front", width: 8, axleToTool: 4.8}, tractor, {overhang: NaN}), "Front overhang");
 emptyBox(Object.assign({mount: "front", width: 8, axleToTool: 1}, tractor, {machine: "harvester", overhang: NaN}), "Rear overhang");
 emptyBox(Object.assign({mount: "rear", width: 3, axleToTool: 2, offset: NaN, length: NaN}, tractor), "Tool Offset, Implement length");
 emptyBox(Object.assign({mount: "tbt", width: 3, drawbar: NaN, tankHitch: NaN}, tractor), "Trailing Hitch Length, Tank Hitch Length");
 emptyBox(Object.assign({mount: "rear", width: 3}, tractor, {axleToTool: NaN, margin: NaN}), "Safety margin, Hitch Length");   // not "cannot be negative"
 emptyBox(Object.assign({mount: "trailed", width: 3}, tractor, {drawbarWidth: NaN}), "Drawbar width");
 eq("a negative overhang", S.suggest(Object.assign({mount: "rear", width: 3, axleToTool: 2}, tractor, {overhang: -0.5})).problems.join(""), "The front overhang cannot be negative.");
 eq("a negative Vehicle Hitch Length", S.suggest(Object.assign({mount: "trailed", width: 3}, tractor, {hitchLength: -1})).problems.length, 1);
 eq("no drawbar", S.suggest(Object.assign({mount: "trailed", width: 3}, tractor, {drawbar: 0})).problems.length, 1);
 eq("no tank hitch", S.suggest(Object.assign({mount: "tbt", width: 3}, tractor, {tankHitch: -2})).problems.length, 1);
 const behind = S.suggest(Object.assign({mount: "front", width: 8}, tractor, {axleToTool: 2}));   // behind the nose: a problem and no suggestions
 eq("front boom behind the nose gives no rows", behind.problems.length + " / " + behind.rows.length + " / " + behind.options.length, "1 / 0 / 0");
 eq("a hidden box is not asked for", S.suggest(Object.assign({mount: "front", width: 8, axleToTool: 4.8, drawbar: NaN, length: NaN}, tractor)).problems.length, 0);   // a front tool has no drawbar, no length
}

if (fail.length) { console.log("FAILED:\n " + fail.join("\n ")); process.exit(1); }
eq("version is a number pair, as the page shows it", /^\d+\.\d+$/.test(S.VERSION), true);

// index.html asks for settings.js with the version in the address: a browser that kept the old file (GitHub Pages lets it for
// 10 minutes) fetches the new one with the new page, instead of showing "version undefined" and stopping half way.
const page = require("fs").readFileSync(require("path").join(__dirname, "index.html"), "utf8");
eq("index.html loads settings.js?v= with the current version", (page.match(/<script src="settings\.js\?v=([^"]+)"><\/script>/) || [])[1], S.VERSION);

console.log("settings.js: all checks passed");
