// settings.js - the AgOpenGPS settings worked out from the tractor and implement measures, and every U-turn it can make.
// Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Firmware/simulator/aow-settings, see README.md there).
// Written 2026 by Claude (Anthropic) for renatorgr.
// The history of changes is in the README changelog and in the git log.
// Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Pure arithmetic, no page: the same file runs in the browser (window.AowSettings) and in Node (test.js). Everything in
// metres and degrees (the page turns AgOpenGPS's centimetres into metres), but `sectionWidth`: centimetres, as AgOpenGPS's
// Sections page has it. The rules follow AgOpenGPS's own U-turn code
// (CYouTurn, CDubins, CBoundary; 6.8.6 and develop of December 2026): the turn is drawn by the tractor's pivot (the middle
// of the rear axle), and AgOpenGPS moves it until its deepest point touches the turn line, the field boundary pulled in by
// "Distance from boundary"; it checks nothing else. The U-turn button (U) gives an Omega turn (a loop) onto a pass closer
// than twice the radius and a Wide turn (two quarter circles and a straight) onto one further away; the K button gives the
// K-turn, which backs up.
"use strict";
(function (root) {
 const VERSION = "2.0";        // shown under the page's title and in index.html's "settings.js?v=": raise both with every change
 const RADIUS_FACTOR = 1.2;    // the turn radius over the tightest AutoSteer steers: the steering stays off its Max Steer Angle
 const RADIUS_FLOOR = 2.0;     // AgOpenGPS's U-Turn Radius box goes no lower than 2 m
 const MARGIN = 1.0;           // room kept between what sweeps the widest and the field edge, unless `margin` says otherwise
 const MAX_HITCH_DEG = 75;     // drawbar ÷ sin 75°: the radius where a trailed implement's wheels still roll round a circle of
                               // their own; backing up, a drawbar folded past it is a jackknife
 const FOLD_CLEARANCE_DEG = 5; // and it stays this far from where it touches a rear tyre or reaches its own stop
 const SMOOTHING = 14;         // AgOpenGPS's U-Turn Smoothing default: its U-turn never reads it (it always smooths with 6)
 const K_TURN_ARC = 2.2;       // radians: the forward arc AgOpenGPS draws for a K-turn before the tractor backs up
 const EXTENSION_MIN = 3, EXTENSION_MAX = 50;   // AgOpenGPS's Extension length box: whole metres, 3 to 50
 const DISTANCE_MIN = 0.2;     // AgOpenGPS's Distance from boundary box goes no lower than 0.2 m
 const MAX_SKIP = 9;           // AgOpenGPS's skip rows list on the main screen: 0 to 9
 // the measures each implement needs, by the names the page gives their boxes: one left empty (or not a number) is refused
 const BOX_NAMES = {wheelbase: "Wheelbase", maxSteerDeg: "Max Steer Angle", margin: "Safety margin", axleToTool: "Hitch Length", overhang: "overhang", trackWidth: "Track", tyreWidth: "Rear tyre width", overlap: "Overlap / Gap", offset: "Tool Offset",
  sprayerWidth: "Tram Width", length: "Implement length", hitchLength: "Hitch Length (the Vehicle's)", tankHitch: "Tank Hitch Length",
  drawbar: "Trailing Hitch Length", pivotToTool: "Pivot Distance", wheelDiameter: "Rear wheel height", drawbarHeight: "Drawbar height",
  drawbarWidth: "Drawbar width", swingDeg: "Most the drawbar may turn", turnSwingDeg: "Swing in the turn", foldClearanceDeg: "Room kept before it touches"};
 const rad = d => d * Math.PI / 180;
 const deg = r => r * 180 / Math.PI;
 const r1 = v => Math.round(v * 10) / 10;
 const r2 = v => Math.round(v * 100) / 100;   // the track spacing: a 5 cm gap must show
 const up = (v, step) => Math.round(Math.ceil(v / step - 1e-9) * step * 1000) / 1000;   // rounded again: 51 × 0.1 is 5.1000000000000005

 // How far past its start an Omega turn onto a pass `lateral` metres away reaches. AgOpenGPS draws it as the shortest
 // Dubins path (CDubins), which for a pass closer than 2 × radius is a counter-arc, the main arc and a counter-arc: the
 // main arc's centre plus its radius.
 function omegaDepth(radius, lateral) {
  const across = Math.min(Math.max(lateral, 0), 2 * radius) / 2 + radius;
  return radius + Math.sqrt(Math.max(0, 4 * radius * radius - across * across));
 }
 const depthOf = path => path.reduce((m, p) => Math.max(m, p.n), 0);

 // The K-turn from (0, 0) heading north onto the pass `lateral` metres to the right. AgOpenGPS draws only its first part
 // (CYouTurn.KStyleTurnAB): an arc of 2.2 rad (126°), moved until it touches the turn line, and a straight tail of 1.5 ×
 // the distance to the next pass. As soon as the tractor reverses the turn is over for AgOpenGPS and its guidance is on
 // the next pass, backing up too. The shortest way back onto that pass at the same radius: straight back along the tail by
 // `back` metres, then a reverse arc through the remaining 54°, which ends on the pass heading south at `end`.
 function kTurnBack(radius, lateral) {
  const tip = {e: radius * (1 - Math.cos(K_TURN_ARC)) + 1.5 * lateral * Math.sin(K_TURN_ARC), n: radius * Math.sin(K_TURN_ARC) + 1.5 * lateral * Math.cos(K_TURN_ARC)};
  const back = (tip.e - lateral - radius * (1 + Math.cos(K_TURN_ARC))) / Math.sin(K_TURN_ARC);
  return {tip, back, end: {e: lateral, n: tip.n - back * Math.cos(K_TURN_ARC) + radius * Math.sin(K_TURN_ARC)}};
 }
 // the pivot's deepest point in a K-turn: where the backing up ends, past the top of the forward arc (which is on the turn line)
 const kTurnDepth = (radius, lateral) => Math.max(radius, kTurnBack(radius, lateral).end.n);
 // ---- the drawbar and the rear tyres ----

 // How far behind (and ahead of) the axle a wheel `dia` high reaches at `height` above the ground: the half chord of its
 // circle there. The drawbar sits low, where the tyre is shorter than at the axle. 0 (not known) or a height at the axle
 // or above: the whole wheel, dia ÷ 2.
 function tyreReach(dia, height) {
  const r = dia / 2;
  return height > 0 && height < r ? Math.sqrt(r * r - (r - height) * (r - height)) : r;
 }
 // Does the drawbar, folded `angle` degrees against the tractor, overlap a rear tyre? Seen from above, in the tractor's
 // frame (x to the side it swings to, y back from the rear axle): the drawbar a strip `bar` wide from the hitch pin `hitch`
 // metres behind the axle, `len` long; the tyre a rectangle `tyre` wide round its centre `track` ÷ 2 out, reaching
 // tyreReach(dia, height) behind and ahead of the axle. Separating axes of two rectangles.
 function drawbarTouches(angle, hitch, bar, len, track, tyre, dia, height) {
  const a = rad(angle), u = [Math.sin(a), Math.cos(a)], n = [Math.cos(a), -Math.sin(a)], strip = [];
  for (const s of [0, len]) for (const w of [-bar / 2, bar / 2]) strip.push([s * u[0] + w * n[0], hitch + s * u[1] + w * n[1]]);
  const x0 = track / 2 - tyre / 2, x1 = track / 2 + tyre / 2, back = tyreReach(dia, height), box = [[x0, -back], [x1, -back], [x1, back], [x0, back]];
  for (const ax of [[1, 0], [0, 1], u, n]) {
   const A = strip.map(p => p[0] * ax[0] + p[1] * ax[1]), B = box.map(p => p[0] * ax[0] + p[1] * ax[1]);
   if (Math.max(...A) < Math.min(...B) || Math.max(...B) < Math.min(...A)) return false;
  }
  return true;
 }
 // The angle (every 0.5°) where the drawbar first touches a rear tyre; null when it never does before 180°. A drawbar pin
 // inside the tyres' back edge touches them long before 90°.
 function drawbarTouchDeg(hitch, bar, len, track, tyre, dia, height) {
  for (let d = 0; d <= 180; d += 0.5) if (drawbarTouches(d, hitch, bar, len, track, tyre, dia, height)) return d;
  return null;
 }
 // How far a drawbar `len` long from a hitch pin `hitch` behind the pivot folds against the tractor when everything runs
 // round a circle of `radius` at the pivot: the pin is at √(radius² + hitch²) from the centre and the implement's axle,
 // with no side slip, where the drawbar is tangent to its own circle. 180 when it cannot follow. `swingDeg`: a
 // centre-pivot implement (a mower) swung that much against its drawbar, outwards: its axle runs on a wider circle,
 // ra = len sin s + √(rh² − len² cos² s) (the drawbar meets the axle's radius at 90° − s), and the drawbar folds less.
 function steadyAxleRadius(radius, hitch, len, swingDeg) {
  const rh = Math.hypot(radius, hitch), s = rad(swingDeg || 0), d = rh * rh - Math.pow(len * Math.cos(s), 2);
  return d < 0 ? null : len * Math.sin(s) + Math.sqrt(d);
 }
 function steadyFoldDeg(radius, hitch, len, swingDeg) {
  const rh = Math.hypot(radius, hitch);
  if (!(swingDeg > 0)) return len >= rh ? 180 : deg(Math.atan2(hitch, radius) + Math.asin(len / rh));
  const ra = steadyAxleRadius(radius, hitch, len, swingDeg), x = ra === null ? 2 : ra * Math.cos(rad(swingDeg)) / rh;
  return x > 1 ? 180 : deg(Math.atan2(hitch, radius)) + 90 - deg(Math.asin(x));
 }

 // ---- the whole turn step by step: the pivot's position and heading every 0.1 m, then where the implement goes ----

 const STEP = 0.1;
 const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
 // `pieces`: {len, dir: 1 forward or -1 backing up, turn: 0 straight, 1 right (the heading grows) or -1 left, r}. Returns
 // the poses {e, n, h (heading clockwise from north), dir} and the index where each piece ends.
 function walk(pieces) {
  const poses = [{e: 0, n: 0, h: 0, dir: 1}], ends = [];
  let e = 0, n = 0, h = 0;
  for (const p of pieces) {
   const steps = Math.max(1, Math.ceil(p.len / STEP - 1e-9)), ds = p.len / steps, dir = p.dir || 1;
   for (let k = 0; k < steps; k++) {
    const dh = p.turn ? p.turn * ds / p.r : 0, hm = h + dh / 2;
    e += dir * ds * Math.sin(hm); n += dir * ds * Math.cos(hm); h += dh;
    poses.push({e, n, h, dir});
   }
   ends.push(poses.length - 1);
  }
  return {poses, ends};
 }

 // The pivot's path for a turn from (0, 0) heading north onto the pass `lateral` metres to the right, then `exit` metres
 // down that pass. "kturn": the K-turn's forward arc and tail, then the backing up onto the pass. Any other key: the U-turn
 // AgOpenGPS draws for that pass (it chooses by the distance, not by a setting): an Omega turn (counter-arc, main arc,
 // counter-arc) when the pass is closer than 2 × radius, else a Wide turn (a quarter circle, a straight, a quarter circle).
 // `turnEnd`: where the turn ends; a K-turn's `arcEnd` and `forwardEnd` (the tail between them), the backing up after it.
 function turnPath(key, radius, lateral, exit) {
  const R = radius, pieces = [];
  if (key === "kturn") {
   pieces.push({len: K_TURN_ARC * R, turn: 1, r: R}, {len: 1.5 * lateral, turn: 0},
    {len: kTurnBack(R, lateral).back, dir: -1, turn: 0}, {len: (Math.PI - K_TURN_ARC) * R, dir: -1, turn: 1, r: R});
  } else if (lateral < 2 * R - 1e-9) {
   const across = Math.max(lateral, 0) / 2 + R, c = Math.atan2(Math.sqrt(Math.max(0, 4 * R * R - across * across)), across);
   pieces.push({len: c * R, turn: -1, r: R}, {len: (Math.PI + 2 * c) * R, turn: 1, r: R}, {len: c * R, turn: -1, r: R});
  } else pieces.push({len: Math.PI / 2 * R, turn: 1, r: R}, {len: Math.max(0, lateral - 2 * R), turn: 0}, {len: Math.PI / 2 * R, turn: 1, r: R});
  pieces.push({len: exit, turn: 0});
  const w = walk(pieces), turnEnd = w.ends[w.ends.length - 2];
  return {poses: w.poses, turnEnd, arcEnd: key === "kturn" ? w.ends[0] : turnEnd, forwardEnd: key === "kturn" ? w.ends[1] : turnEnd};
 }
 // The Omega turn's path alone (no way out), for a pass closer than 2 × radius
 const omegaPath = (radius, lateral) => turnPath("omega", radius, Math.min(Math.max(lateral, 0), 2 * radius - 1e-6), 0).poses;
 // AgOpenGPS's U-turn for a pass `lateral` metres away
 const uTurnKind = (radius, lateral) => lateral < 2 * radius - 1e-9 ? "omega" : "wide";

 // Where the implement's two ends go along `poses`, and the machine's far end (`body` metres ahead of the pivot, behind
 // when negative; null: not followed; `bodyHalf`: half its width, so its two corners `bodyLeft` and `bodyRight` are
 // followed too). `imp`: rigid {along: + ahead of the pivot, − behind} or trailed {hitch: behind the pivot, bars: [tank
 // hitch,] drawbar, pivotToTool}; offset (right +), half (the width ÷ 2). A trailed implement's axle follows its hitch
 // with no side slip: its heading turns by the hitch's sideways move ÷ the drawbar, forwards and backing up. `swing`
 // (radians): a centre-pivot implement on one drawbar, a mower, heading that much away from its drawbar's line, as it
 // works to one side of the tractor: working on the inside of the turn when the turn starts, it is swung across to the
 // outside at once (put straight away on the other side, ready for the next pass) and stays there, so its axle runs wider
 // and the drawbar folds less (the drawbar's heading turns by the move across the axle's heading ÷ (drawbar × cos swing)).
 // `foldDeg`: the most a drawbar folds against what pulls it; `firstFoldDeg`: the first one against the machine.
 function sweep(poses, imp) {
  const u = h => ({e: Math.sin(h), n: Math.cos(h)}), rt = h => ({e: Math.cos(h), n: -Math.sin(h)});
  const left = [], right = [], centre = [], heading = [], body = [], bodyLeft = [], bodyRight = [];
  const bars = imp.bars || [], phis = bars.map(() => poses[0].h), prev = bars.map(() => null), bh = imp.bodyHalf || 0;
  const swing = bars.length === 1 && imp.swing > 0 ? imp.swing : 0;
  if (swing) phis[0] = poses[0].h - swing;   // working on the inside of the turn (its main arc is to the right)
  let fold = 0, firstFold = 0, first = true;
  for (const p of poses) {
   const f = u(p.h);
   if (imp.body != null) {
    const b = {e: p.e + imp.body * f.e, n: p.n + imp.body * f.n}, s = rt(p.h);
    body.push(b); bodyLeft.push({e: b.e - bh * s.e, n: b.n - bh * s.n}); bodyRight.push({e: b.e + bh * s.e, n: b.n + bh * s.n});
   }
   let c, th;
   if (!bars.length) { c = {e: p.e + imp.along * f.e, n: p.n + imp.along * f.n}; th = p.h; }
   else {
    let pt = {e: p.e - imp.hitch * f.e, n: p.n - imp.hitch * f.n}, pull = p.h, sw = 0;
    bars.forEach((bar, j) => {
     sw = first ? swing : -swing;   // still working on the inside, then swung across to the outside
     if (prev[j]) { const r = rt(phis[j] + sw); phis[j] += ((pt.e - prev[j].e) * r.e + (pt.n - prev[j].n) * r.n) / (bar * Math.cos(sw)); }
     prev[j] = pt;
     fold = Math.max(fold, Math.abs(wrap(phis[j] - pull)));
     if (j === 0) firstFold = Math.max(firstFold, Math.abs(wrap(phis[j] - pull)));
     pull = phis[j];
     const b = u(phis[j]); pt = {e: pt.e - bar * b.e, n: pt.n - bar * b.n};
    });
    th = phis[phis.length - 1] + sw;   // the implement's own heading: its drawbar's, plus the swing
    const b = u(th); c = {e: pt.e - imp.pivotToTool * b.e, n: pt.n - imp.pivotToTool * b.n};
   }
   const r = rt(th);
   first = false;
   c = {e: c.e + imp.offset * r.e, n: c.n + imp.offset * r.n};
   centre.push(c); heading.push(th);
   left.push({e: c.e - imp.half * r.e, n: c.n - imp.half * r.n}); right.push({e: c.e + imp.half * r.e, n: c.n + imp.half * r.n});
  }
  return {left, right, centre, heading, body, bodyLeft, bodyRight, foldDeg: deg(fold), firstFoldDeg: deg(firstFold)};
 }

 // `input`: machine ("tractor": the front wheels steer, the pivot is the rear axle; "articulated": the machine bends at a
 // joint midway between the axles; "harvester": the rear wheels steer, the pivot is the front axle: AgOpenGPS's Vehicle ›
 // Type), wheelbase, maxSteerDeg (AgOpenGPS's AutoSteer › Max Steer Angle, the most it ever steers: the front wheels', the
 // articulation's or the rear wheels' angle; their stop if that is less), overhang (tractor and articulated: front axle to
 // the nose; harvester: rear axle to the back end). The implement as AgOpenGPS's Tool pages have it: mount ("front",
 // "rear", "trailed" or "tbt": Front fixed, Rear fixed, Trailing, TBT), width (or sections × sectionWidth, the one measure in centimetres), overlap
 // (a gap is negative), offset (the working line's centre right of the machine's, left is negative: Tool Offset),
 // axleToTool (a fixed implement: its Hitch Length, the pivot to the working line: a front implement on a tractor is the
 // wheelbase plus the front axle to the boom), hitchLength (a trailed implement: the Vehicle's Hitch Length, rear axle to
 // the hitch pin), tankHitch (TBT: hitch pin to the tank's axle), drawbar (hitch pin, or the tank's axle, to the
 // implement's axle: Trailing Hitch Length), pivotToTool (its axle to the working line, behind = +: Pivot Distance), length
 // (to its rearmost point: from the working line for a fixed rear implement, from its own axle for a trailed one; 0 = not
 // known), sprayerWidth (0 = no tram check), trackWidth and tyreWidth (the rear wheels, centre to centre, and the tyre's
 // width: together the machine's width, whose front corner sweeps the widest; trackWidth 0 = the centre line only, and no
 // tyre check), wheelDiameter (the rear wheel's height), drawbarHeight (the hitch pin above the ground: the tyre is shorter
 // there than at the axle; 0 = the whole wheel counts), drawbarWidth (a trailed implement's drawbar near the hitch, where it
 // can reach those tyres), swingDeg (the most the drawbar may turn to each side against the machine: a semi-mounted pivot's
 // stop, or what the farmer knows it takes; 0 = only the tyres limit it), turnSwingDeg (a centre-pivot implement, a mower,
 // that works to one side of the tractor, the other side every pass: how far it heads away from its drawbar's line, swung
 // across to the outside of the turn as the turn starts, so the drawbar folds less; 0 = held), foldClearanceDeg (how far
 // short of that the turn keeps the drawbar: 5° by default), margin (the room kept between what sweeps the widest in the
 // turn and the field edge: 1 m by default, more where the edge is irregular). `pick`: the key of the turn option the rows
 // describe (the one with the smallest headland when missing or unknown). Returns the numbers, `options` (every turn
 // AgOpenGPS can make here, the smallest headland first), `chosen` (the key described) and `rows`, one per setting, with
 // the reason.
 function suggest(input, pick) {
  const i = Object.assign({machine: "tractor", wheelbase: 2.5, maxSteerDeg: 35, overhang: 1.2, mount: "rear", width: 6, sections: 0, sectionWidth: 0,
   overlap: 0, offset: 0, axleToTool: 1.8, hitchLength: 1.0, tankHitch: 3.0, drawbar: 3.0, pivotToTool: 0, length: 0, sprayerWidth: 0, margin: MARGIN,
   trackWidth: 0, tyreWidth: 0.6, wheelDiameter: 1.8, drawbarHeight: 0, drawbarWidth: 0.3, swingDeg: 0, turnSwingDeg: 0, foldClearanceDeg: FOLD_CLEARANCE_DEG}, input);
  if (i.frontOverhang !== undefined && input.overhang === undefined) i.overhang = i.frontOverhang;
  if (i.sections > 0 && i.sectionWidth > 0 && !(input.width > 0)) i.width = i.sections * i.sectionWidth / 100;
  const trailed = i.mount === "trailed" || i.mount === "tbt", tbt = i.mount === "tbt", front = i.mount === "front", problems = [];
  const articulated = i.machine === "articulated", harvester = i.machine === "harvester";
  const spacing = i.width - i.overlap, offset = Math.abs(i.offset), length = Math.max(0, i.length);
  // first the boxes left empty (the width has its own message below), alone: an empty box is never called negative or
  // too small, and no arithmetic runs on it; then the values out of range
  const blank = ["wheelbase", "maxSteerDeg", "overhang", "trackWidth", "tyreWidth", "margin", "overlap", "offset", "sprayerWidth"]
   .concat(trailed ? ["hitchLength", "drawbar", "pivotToTool", "length", "wheelDiameter", "drawbarHeight", "drawbarWidth", "swingDeg", "turnSwingDeg", "foldClearanceDeg"] : front ? ["axleToTool"] : ["axleToTool", "length"], tbt ? ["tankHitch"] : [])
   .filter(k => typeof i[k] !== "number" || !Number.isFinite(i[k]));
  if (blank.length) return {problems: ["Fill in " + blank.map(k => k === "overhang" ? (harvester ? "Rear" : "Front") + " overhang" : BOX_NAMES[k]).join(", ") + ": empty or not a number."], rows: [], options: []};
  if (i.wheelbase <= 0 || i.maxSteerDeg <= 0 || i.maxSteerDeg >= 90) problems.push("The wheelbase and the Max Steer Angle must be above 0 (the angle below 90°).");
  if (i.overhang < 0) problems.push("The " + (harvester ? "rear" : "front") + " overhang cannot be negative.");
  if (!(i.width > 0)) problems.push("The implement needs a width (or sections and a section width).");
  else if (!(spacing > 0.01)) problems.push("The overlap must be less than the implement width.");
  if (i.margin < 0) problems.push("The safety margin to the field edge cannot be negative.");
  if (!trailed && i.axleToTool < 0) problems.push("The Hitch Length of a fixed implement (the pivot to its working line) cannot be negative.");
  if (trailed && i.hitchLength < 0) problems.push("The Vehicle's Hitch Length (the rear axle to the hitch) cannot be negative: the hitch is behind the axle.");
  if (trailed && i.drawbar <= 0) problems.push("The Trailing Hitch Length (the hitch to the implement's wheels) must be above 0.");
  if (tbt && i.tankHitch <= 0) problems.push("The Tank Hitch Length (the hitch to the tank's axle) must be above 0.");
  // the machine's width, from its rear track and tyres: its front corner (a harvester's rear corner) sweeps wider than its centre line
  const tyresOk = i.tyreWidth > 0 && i.trackWidth > i.tyreWidth;
  if (i.trackWidth > 0 && !tyresOk) problems.push("The rear tyres need a width, and the track must be wider than a tyre.");
  const bodyHalf = i.trackWidth > 0 ? (i.trackWidth + i.tyreWidth) / 2 : 0;
  // the drawbar against the rear tyres: a tractor's or an articulated machine's (a harvester's rear wheels steer)
  const tyreCheck = trailed && !harvester && i.trackWidth > 0;
  if (tyreCheck && tyresOk && !(i.wheelDiameter > 0 && i.drawbarWidth >= 0 && i.drawbarWidth < i.trackWidth - i.tyreWidth && i.drawbarHeight >= 0))
   problems.push("The rear wheels need a height, the drawbar must pass between the tyres, and its height cannot be negative.");
  if (trailed && !(i.swingDeg >= 0 && i.swingDeg <= 180)) problems.push("The most the drawbar may turn must be between 0 (the tyres only) and 180°.");
  if (trailed && !(i.foldClearanceDeg >= 0 && i.foldClearanceDeg <= 45)) problems.push("The room kept before the drawbar touches must be between 0 and 45°.");
  if (trailed && !(i.turnSwingDeg >= 0 && i.turnSwingDeg <= 60)) problems.push("The swing in the turn must be between 0 (held) and 60°.");
  const turnSwing = trailed && !tbt ? i.turnSwingDeg : 0;   // a TBT's tank and implement are not swung
  if (problems.length) return {problems, rows: [], options: []};
  // the working line from the pivot, along the machine: a fixed implement's Hitch Length is measured from the pivot already
  const axleToTool = trailed ? i.hitchLength + (tbt ? i.tankHitch : 0) + i.drawbar + i.pivotToTool : i.axleToTool;

  // the tightest turn: a bicycle model for a tractor (and a harvester, steered from the back, pivot on the front axle);
  // an articulated machine with the joint midway turns both axles on (wheelbase ÷ 2) ÷ tan(angle ÷ 2)
  const rMin = articulated ? (i.wheelbase / 2) / Math.tan(rad(i.maxSteerDeg / 2)) : i.wheelbase / Math.tan(rad(i.maxSteerDeg));
  const rMinWhy = articulated ? "(wheelbase ÷ 2) ÷ tan(articulation angle ÷ 2), with the joint midway between the axles: both axles run on the same circle"
   : harvester ? "wheelbase ÷ tan(rear wheel angle), the radius at the front axle (the pivot of a harvester) with the wheels at the Max Steer Angle"
   : "wheelbase ÷ tan(Max Steer Angle), the radius at the pivot with the wheels at the most AutoSteer steers (AutoSteer › Max Steer Angle: AgOpenGPS never steers more, in a U-turn too)";
  let radius = Math.max(RADIUS_FACTOR * rMin, RADIUS_FLOOR), why = [];
  why.push(RADIUS_FACTOR + " × the tightest radius " + r1(rMin) + " m (" + (articulated ? "(" + i.wheelbase + " ÷ 2) ÷ tan(" + i.maxSteerDeg + "° ÷ 2)" : i.wheelbase + " ÷ tan " + i.maxSteerDeg + "°") + ")");
  if (radius === RADIUS_FLOOR && RADIUS_FACTOR * rMin < RADIUS_FLOOR) why.push("AgOpenGPS's U-Turn Radius box goes no lower than " + RADIUS_FLOOR + " m");
  const longestBar = trailed ? Math.max(i.drawbar, tbt ? i.tankHitch : 0) : 0;
  const hitchMin = longestBar / Math.sin(rad(MAX_HITCH_DEG));
  // (a swung centre-pivot implement is followed through the turn instead, below: it does not go round long enough for that)
  if (!(turnSwing > 0) && hitchMin > radius) { radius = hitchMin; why.push("the " + longestBar + " m drawbar ÷ sin " + MAX_HITCH_DEG + "°, so the implement's wheels still roll round a circle of their own: at least " + r1(hitchMin) + " m"); }
  // the drawbar that the machine pulls (a TBT's tank's) folds no further than where it touches a rear tyre or reaches its
  // own stop (a semi-mounted implement's pivot), with some room, on the turn's circle
  const firstBar = tbt ? i.tankHitch : i.drawbar;
  const tyreBack = tyreReach(i.wheelDiameter, i.drawbarHeight);   // how far behind the axle the tyre reaches at the drawbar's height
  const touchDeg = tyreCheck ? drawbarTouchDeg(i.hitchLength, i.drawbarWidth, firstBar, i.trackWidth, i.tyreWidth, i.wheelDiameter, i.drawbarHeight) : null;
  const stopDeg = trailed && i.swingDeg > 0 ? i.swingDeg : null;
  const limits = [];
  if (touchDeg !== null) limits.push({at: touchDeg, what: "touches a rear tyre", onto: "onto a rear tyre (it touches at " + touchDeg + "°)"});
  if (stopDeg !== null) limits.push({at: stopDeg, what: "reaches the most it may turn", onto: "past the most it may turn (" + stopDeg + "° to each side)"});
  const limit = limits.length ? limits.reduce((a, b) => b.at < a.at ? b : a) : null;
  const clearance = i.foldClearanceDeg, foldLimit = limit ? limit.at - clearance : null;
  if (turnSwing > 0) {
   // a swung centre-pivot implement, a mower: put on the outside of the turn as the turn starts, it is followed through
   // AgOpenGPS's U-turn onto the next pass and its drawbar kept under the limit there (without one, under MAX_HITCH_DEG)
   const swungImp = {bars: [i.drawbar], hitch: i.hitchLength, pivotToTool: i.pivotToTool, offset: 0, half: i.width / 2, swing: rad(turnSwing)};
   const most = r => sweep(turnPath(uTurnKind(r, spacing), r, spacing, 3 * i.drawbar).poses, swungImp).firstFoldDeg;
   const keep = limit ? foldLimit : MAX_HITCH_DEG;
   let r = up(radius, 0.1);
   while (most(r) > keep && r < 200) r = r1(r + 0.1);
   const what = "the implement swung " + turnSwing + "° across to the outside as the turn starts, followed through the turn onto the next pass: its drawbar folds " + Math.round(most(r)) + "° at most, kept under " + keep + "°"
    + (limit ? " (it " + limit.what + " at " + limit.at + "°)" : "");
   if (r >= 200) problems.push("The swung implement's drawbar folds past " + keep + "° in every turn: check the hitch, the drawbar, the track and the swing.");
   else if (r > radius + 1e-9) { radius = r; why.push(what + ", at least " + r1(r) + " m"); }
   else why.push(what);
  } else if (limit) {
   let r = up(radius, 0.1);   // in steps of 0.1 m, as the radius is given
   while (steadyFoldDeg(r, i.hitchLength, firstBar, 0) > foldLimit && r < 200) r = r1(r + 0.1);
   if (r >= 200) problems.push("The drawbar " + limit.what + " almost straight behind the tractor (at " + limit.at + "°): check the hitch, the drawbar, the track and the swing.");
   else if (r > radius + 1e-9) { radius = r; why.push("the drawbar " + limit.what + " when it folds " + limit.at + "°: kept under " + foldLimit + "° on the turn's circle, at least " + r1(up(r, 0.1)) + " m"); }
  }
  if (problems.length) return {problems, rows: [], options: []};
  radius = up(radius, 0.1);

  // the U-turn onto the next pass: a Wide turn when the pass is 2 × radius or more away, else an Omega turn (or skip passes)
  const wide = spacing >= 2 * radius - 1e-9;   // the next pass gets a Wide turn
  const skip = wide ? 0 : Math.ceil(2 * radius / spacing - 1e-9) - 1;
  const lastSkip = Math.min(skip, MAX_SKIP);   // past 9 rows only Omega turns: AgOpenGPS's list ends there
  const landing = (skip + 1) * spacing;
  const omega = wide ? null : r1(omegaDepth(radius, spacing));
  const kturn = r1(radius);                               // the K button's turn onto the next pass, whatever its distance
  const kturnBack = r1(kTurnDepth(radius, spacing));

  // what sweeps the widest in the turn: the machine's body (a tractor's nose, an articulated machine's nose, which swings
  // with its front half, a harvester's back end), at its outer corner, half the machine's width out from the pivot's
  // circle; or the implement's outer corner: its half width plus the offset out from that circle, and the working line
  // or its rearmost point along it
  const bodyName = harvester ? "the back end" : "the nose";
  const noseAlong = articulated ? i.overhang : i.wheelbase + i.overhang;
  const noseReach = Math.sqrt(Math.pow(radius + bodyHalf, 2) + noseAlong * noseAlong) - radius;
  const noseFormula = "√((" + r1(radius) + (bodyHalf > 0 ? " + " + r2(bodyHalf) : "") + ")² + " + (articulated ? i.overhang : "(" + i.wheelbase + " + " + i.overhang + ")") + "²) − " + r1(radius)
   + (bodyHalf > 0 ? ": its outer corner " + r2(bodyHalf) + " m off the centre line, half the " + r2(i.trackWidth + i.tyreWidth) + " m over the rear tyres" : "")
   + (articulated ? "; the front half swings with the turn" : "");
  const halfOut = i.width / 2 + offset, outName = "half the width" + (offset > 0 ? " plus the " + r1(offset) + " m offset" : "");
  // an articulated machine's front half runs tangent to the circle at the front axle: a front implement there is measured from it
  const frontLine = front && articulated ? Math.max(0, axleToTool - i.wheelbase) : axleToTool;
  let toolReach, toolWhy, follows = true, toolRadius = radius;
  if (!trailed) {
   // the working line, or the rearmost corner of a rear implement (its length behind the working line)
   const corner = !front && length > 0 ? axleToTool + length : 0;
   const along = Math.max(frontLine, corner);
   toolReach = Math.sqrt(Math.pow(radius + halfOut, 2) + along * along) - radius;
   const alongName = corner > frontLine ? "its rear end " + r1(corner) + " m behind the pivot (the working line " + r1(axleToTool) + " m + its length " + r1(length) + " m behind it)"
    : front && articulated ? "the working line " + r1(frontLine) + " m ahead of the front axle, which swings with the turn"
    : "the working line " + r1(frontLine) + " m " + (front ? "ahead of" : "behind") + " the pivot (its Hitch Length)";
   toolWhy = "the " + (front ? "front " : "") + "implement's outer " + (corner > frontLine ? "rear corner" : "end") + " " + r1(toolReach) + " m (√((" + r1(radius) + " + " + r1(halfOut) + ")² + " + r1(along) + "²) − " + r1(radius) + ": " + outName + ", " + alongName + ")";
  } else {
   // a trailed implement cuts inside: its axle runs on a smaller circle than the hitch pin (and a TBT's tank between them)
   // (a swung centre-pivot implement: on a wider one)
   let r = Math.sqrt(radius * radius + i.hitchLength * i.hitchLength);
   if (turnSwing > 0) r = steadyAxleRadius(radius, i.hitchLength, i.drawbar, turnSwing) || 0;
   else for (const bar of tbt ? [i.tankHitch, i.drawbar] : [i.drawbar]) { if (bar >= r) { follows = false; r = 0; break; } r = Math.sqrt(r * r - bar * bar); }
   toolRadius = r;
   const along = Math.max(i.pivotToTool, length);
   toolReach = Math.max(0, Math.sqrt(Math.pow(toolRadius + halfOut, 2) + along * along) - radius);
   toolWhy = "the " + (tbt ? "TBT" : "trailed") + " implement's axle runs " + r1(toolRadius) + " m from the turn's centre, inside the " + (harvester ? "machine" : "tractor") + ": its outer " + (along > i.pivotToTool ? "rear corner" : "end") + " (" + outName + ") reaches " + r1(toolReach) + " m past the pivot's path";
   if (turnSwing > 0) {
    // swung across to the outside it does not settle on a circle in so short a turn: followed through the U-turn onto
    // the next pass, how far past the pivot's deepest point its ends go
    const swungImp = {bars: [i.drawbar], hitch: i.hitchLength, pivotToTool: i.pivotToTool, offset: i.offset, half: i.width / 2, swing: rad(turnSwing)};
    const t = turnPath(uTurnKind(radius, spacing), radius, spacing, 0), w = sweep(t.poses, swungImp), P = t.poses.slice(0, t.turnEnd + 1);
    toolReach = Math.max(0, Math.max(...P.map((p, j) => Math.max(w.left[j].n, w.right[j].n))) - Math.max(...P.map(p => p.n)));
    toolWhy = "the " + (tbt ? "TBT" : "trailed") + " implement, swung across to the outside as the turn starts and followed through the turn onto the next pass: its outer end (" + outName + ") reaches " + r1(toolReach) + " m past the pivot's path";
   }
  }
  const reach = Math.max(noseReach, toolReach);
  const margin = i.margin, distance = Math.max(DISTANCE_MIN, up(reach + margin, 0.1));
  const noseWhy = bodyName + " of the machine sweeps " + r1(noseReach) + " m past the pivot's path (" + noseFormula + ")";
  const distanceWhy = (noseReach >= toolReach ? noseWhy + ", more than " + toolWhy : toolWhy + ", more than " + bodyName + " of the machine (" + r1(noseReach) + " m)") + "; plus the " + r1(margin) + " m safety margin";

  // Each turn followed step by step (the implement and the machine's far end with it): how deep the pivot's drawn path
  // goes (that point is on the turn line), what goes further past the turn line (a K-turn backs the pivot and the implement
  // past it), and how far back into the field anything not yet straight on a pass reaches: the implement finishing its pass
  // when the turn starts, its ends swinging, a front implement or a trailed one until it is straight on the next pass
  // (within 10 cm and 2°), a K-turn's tail
  const imp = trailed ? {bars: tbt ? [i.tankHitch, i.drawbar] : [i.drawbar], hitch: i.hitchLength, pivotToTool: i.pivotToTool, offset: i.offset, half: i.width / 2, swing: rad(turnSwing)}
   : {along: front ? axleToTool : -axleToTool, offset: i.offset, half: i.width / 2};
  imp.body = articulated ? null : harvester ? -(i.wheelbase + i.overhang) : i.wheelbase + i.overhang;
  imp.bodyHalf = bodyHalf;
  // a tractor's rear tyres, half a wheel behind the pivot, at their outer edges: backing up in a K-turn they go first
  const rearTyre = harvester || articulated ? 0 : i.wheelDiameter / 2;
  // a long implement's rear corners, past its working line: followed too, as a K-turn backs them up first
  const cornerImp = front || !(length > 0) ? null : trailed ? (length > i.pivotToTool ? Object.assign({}, imp, {pivotToTool: length}) : null)
   : Object.assign({}, imp, {along: -(axleToTool + length)});
  const exitLen = Math.max(20, 15 * axleToTool);
  const implName = front ? "the front implement" : trailed ? "the " + (tbt ? "TBT" : "trailed") + " implement" : "the implement";
  function study(key, lateral, depth) {
   const path = turnPath(key, radius, lateral, exitLen), sw = sweep(path.poses, imp), P = path.poses, end = path.turnEnd;
   const corner = cornerImp ? sweep(path.poses, cornerImp) : null;
   // the furthest anything goes, the way out included (a trailed implement's tail still swings out after the pivot's
   // turn), and the pivot itself with the rear tyres: in a K-turn they back up past the top of the arc, which is what
   // AgOpenGPS puts on the turn line
   let top = 0;
   for (let k = 0; k < P.length; k++) {
    top = Math.max(top, P[k].n, sw.left[k].n, sw.right[k].n);
    if (corner) top = Math.max(top, corner.left[k].n, corner.right[k].n);
    if (imp.body != null && k <= end) top = Math.max(top, sw.bodyLeft[k].n, sw.bodyRight[k].n);
    if (rearTyre > 0 && k <= end) top = Math.max(top, P[k].n - rearTyre * Math.cos(P[k].h) + bodyHalf * Math.abs(Math.sin(P[k].h)));
   }
   const own = top - depth > reach + 0.01 ? top - depth : reach;
   const dist = Math.max(DISTANCE_MIN, up(own + margin, 0.1));
   let low = 0, lowWhy = "";
   const take = (n, what) => { if (n < low - 1e-6) { low = n; lowWhy = what; } };
   const inTail = k => key === "kturn" && k >= path.arcEnd && k <= path.forwardEnd;
   for (let k = 0; k < end; k++) take(Math.min(sw.left[k].n, sw.right[k].n), k === 0 ? "start" : inTail(k) ? "tail" : "swing");
   if (key === "kturn" && imp.body > 0) for (let k = path.arcEnd; k <= path.forwardEnd; k++) take(Math.min(sw.bodyLeft[k].n, sw.bodyRight[k].n), "nose");
   const target = sw.centre[P.length - 1].e;
   let aligned = P.length - 1;
   for (let k = end; k < P.length; k++) {
    if (Math.abs(sw.centre[k].e - target) < 0.1 && Math.abs(wrap(sw.heading[k] - Math.PI)) < rad(2)) { aligned = k; take(sw.centre[k].n, "exit"); break; }
    take(Math.min(sw.left[k].n, sw.right[k].n), "exit");
   }
   const sum = r1(depth) + dist - low, passes = Math.ceil(sum / spacing - 0.001);
   const lowText = lowWhy === "start" ? implName + " " + r1(-low) + " m behind the pivot finishing its pass when the turn starts"
    : lowWhy === "exit" ? (trailed ? implName + " straight on the next pass (within 10 cm) only " + r1(-low) + " m back from where the turn started"
     : implName + " " + r1(-low) + " m ahead of the pivot when the turn ends, already on the next pass")
    : lowWhy === "nose" ? "the K-turn's tail taking the tractor's nose " + r1(-low) + " m back into the field"
    : lowWhy === "tail" ? "the K-turn's tail taking " + implName + "'s end " + r1(-low) + " m back into the field"
    : lowWhy === "swing" ? implName + "'s end swinging " + r1(-low) + " m back into the field" : "";
   return {path: Object.assign(path, {aligned}), sweep: sw, corner, distance: dist, top: r1(top), low: r1(low), lowText,
    headland: {sum: r1(sum), passes, width: r2(passes * spacing)}};
  }
  // Every turn AgOpenGPS can make onto the passes within reach, with 0 to `skip` rows skipped (9 at most, as AgOpenGPS's list): the U-turn (an Omega turn
  // while the landing pass is closer than 2 × radius, a Wide turn from there on: AgOpenGPS chooses by the distance) and the
  // K-turn (the K button takes the same skip setting: CYouTurn.KStyleTurnAB). Sorted by the headland each one needs; on a
  // tie, no backing up first, then the shallowest turn.
  const option = (kind, style, skipRows, lateral, depth, text) => Object.assign({key: kind + skipRows, kind, style, skip: skipRows, lateral: r2(lateral), depth,
   label: style + (kind === "kturn" ? "" : " (" + (kind === "omega" ? "Omega" : "Wide") + ")") + ", skip " + skipRows}, study(kind, lateral, depth), {text});
  const options = [];
  const rows_ = s => s + (s === 1 ? " row" : " rows");
  const whereOf = (s, lat) => s ? "the turn lands " + r2(lat) + " m away" : "the next pass is " + r2(lat) + " m away";
  const workedOf = s => s ? "; the skipped passes are worked on the way back" : "";
  for (let s = 0; s <= lastSkip; s++) {
   const lat = (s + 1) * spacing, where = whereOf(s, lat), worked = workedOf(s);
   if (uTurnKind(radius, lat) === "wide") {
    const straight = r1(lat - 2 * radius);
    options.push(option("wide", "U-turn", s, lat, r1(radius), "U-turn, skip " + rows_(s) + ": " + where + ", 2 × " + r1(radius) + " m or more, so AgOpenGPS draws a Wide turn: two quarter circles " + r1(radius) + " m deep"
     + (straight > 0 ? " with " + straight + " m straight between them" : "") + worked));
   } else {
    const d = r1(omegaDepth(radius, lat));
    options.push(option("omega", "U-turn", s, lat, d, "U-turn, skip " + rows_(s) + ": " + where + ", closer than 2 × " + r1(radius) + " m, so AgOpenGPS draws an Omega turn: it swings out the other way first, then loops " + d + " m deep" + worked));
   }
  }
  // the K-turn backs up: a trailed implement pushed back along that path folds; past the hitch limit it is left out
  const kRefused = [];
  for (let s = 0; s <= lastSkip; s++) {
   const lat = (s + 1) * spacing, kb = kTurnBack(radius, lat), back = r1(kTurnDepth(radius, lat)), backed = r1(kb.back + (Math.PI - K_TURN_ARC) * radius);
   const k = option("kturn", "K-turn", s, lat, kturn, ""), past = r1(back - kturn);
   k.reverse = true;
   k.backDepth = back;
   k.text = "K-turn, skip " + rows_(s) + ": " + whereOf(s, lat) + "; AgOpenGPS drives a 126° arc forward, its top on the turn line, and a straight tail of " + r1(1.5 * lat) + " m; as soon as you back up the turn is over for AgOpenGPS and its guidance is on the "
    + (s ? "landing" : "next") + " pass, backing up too: you back up " + backed + " m until you are on it and straight, "
    + (past > 0 ? back + " m deep (" + past + " m past the turn line: AgOpenGPS puts only the forward arc on it)" : "no deeper than the forward arc")
    + ", then drive forward. A stop and a reverse at every pass; the Extension length is not used" + workedOf(s);
   const what = "backing the " + (tbt ? "TBT" : "trailed") + " implement up those " + backed + " m folds its drawbar ";
   if (foldLimit !== null && k.sweep.firstFoldDeg > foldLimit) kRefused.push({s, why: what + "to " + Math.round(k.sweep.firstFoldDeg) + "°, " + limit.onto});
   else if (trailed && k.sweep.foldDeg > MAX_HITCH_DEG) kRefused.push({s, why: what + "past " + MAX_HITCH_DEG + "° (a jackknife); an implement lifted rigid on the 3-point linkage for the turn is Rear fixed here"});
   else { if (trailed) k.text += "; backing up a trailed implement takes care: its drawbar folds to " + Math.round(k.sweep.foldDeg) + "°"; options.push(k); }
  }
  const kTurnOut = !kRefused.length ? "" : (kRefused.length > lastSkip ? "No K-turn" : "No K-turn with skip " + kRefused.map(k => k.s).join(", ")) + ": " + kRefused[0].why;
  options.sort((a, b) => a.headland.width - b.headland.width || !!a.reverse - !!b.reverse || a.depth - b.depth || a.skip - b.skip);   // backing up only when it saves headland
  const chosen = options.find(o => o.key === pick) || options[0];
  const headlandOf = o => o.headland.width + " m (" + o.headland.passes + " tool width" + (o.headland.passes > 1 ? "s" : "") + ")";
  // Extension length: AgOpenGPS's own tip, 2 × the radius, in whole metres. Each straight leg in and out of a U-turn is
  // twice that many points: radius ÷ 10 apart on an AB line (CYouTurn.AddABSequenceLines), the curve's own points on a curve
  const extension = Math.min(EXTENSION_MAX, Math.max(EXTENSION_MIN, Math.ceil(2 * radius - 1e-9)));
  const leg = r1(2 * extension * radius * 0.1);
  let tram = null;
  if (i.sprayerWidth > 0) {
   const passes = i.sprayerWidth / spacing, whole = Math.abs(passes - Math.round(passes)) < 0.01;
   tram = {width: i.sprayerWidth, cm: Math.round(i.sprayerWidth * 100), passes: whole ? Math.round(passes) : r1(passes), whole};
  }

  const o = chosen, others = options.length > 1 ? ". The other turns are in the list below, the smallest headland first; pick one and these rows follow it" : "";
  // In the order AgOpenGPS shows them, so they can be typed in from top to bottom: the settings' U-Turn page (left to
  // right), its Tram page, then the main screen's U-turn buttons, then the field's headland, then what is not a setting.
  const rows = [];
  const pastLine = r1(o.top - o.depth);
  const distWhy = "AgOpenGPS pulls the field boundary in by this to make the turn line and moves the pivot's turn until its deepest point touches it; it checks nothing else, so this is the room for whatever goes further than the pivot. "
   + distanceWhy[0].toUpperCase() + distanceWhy.slice(1) + (o.distance !== distance ? ". " + o.label + ": " + (o.reverse ? "backing up, the tractor and " + implName + " go " : implName + (trailed ? " swings out as the tractor straightens, " : " reaches ")) + pastLine + " m past the turn line; plus the margin" : "");
  rows.push(
   {key: "extension", name: "U-Turn → Extension length", value: extension + " m",
    why: "AgOpenGPS's tip: 2 or 3 × the radius (2 × " + r1(radius) + " m, in whole metres" + (extension === EXTENSION_MIN || extension === EXTENSION_MAX ? ", within its " + EXTENSION_MIN + " to " + EXTENSION_MAX + " m" : "") + "). It sets the straight legs in and out of a U-turn: "
     + leg + " m each on an AB line (2 × " + extension + " points, the radius ÷ 10 apart); on a curve it counts the curve's own points instead. They lie on the passes, so they change nothing on the ground, but AgOpenGPS makes the next turn soon after you are on a new pass and gives up (the \"too close\" sound) when its lead-in reaches back to the tractor: a pass shorter than the leg plus the turn gets no U-turn, so do not make it longer than you need. The K-turn has no legs"},
   {key: "smoothing", name: "U-Turn → Smoothing", value: SMOOTHING + " (leave it)",
    why: "AgOpenGPS's default. Its tip says 3 to 4 × the radius, but its U-turn never reads this number: it always smooths the turn with 6 points, once"},
   {key: "radius", name: "U-Turn → U-Turn Radius", value: r1(radius) + " m", why: why.join("; ")},
   {key: "distance", name: "U-Turn → Distance from boundary", value: o.distance + " m", why: distWhy},
  );
  if (tram) rows.push({key: "tram", name: "Tram → Tram Width", value: tram.whole ? tram.cm + " cm (every " + tram.passes + " pass" + (tram.passes > 1 ? "es" : "") + ")" : "no match",
   why: tram.whole ? "the sprayer's width; it is " + tram.passes + " × the track spacing " + r2(spacing) + " m, so the tram lines land on passes" : "sprayer width " + tram.width + " ÷ track spacing " + r2(spacing) + " = " + tram.passes + ", not a whole number: the sprayer's wheels would not land on the same tracks every pass"});
  rows.push(
   {key: "style", name: "Main screen → U-turn button (U or K) and skip rows", value: o.label, why: o.text + (kTurnOut ? ". " + kTurnOut : "") + others},
   {key: "headland", name: "Headland → Create and Edit Headland", value: headlandOf(o),
    why: o.label + ": turn depth " + o.depth + " + distance from boundary " + o.distance + (o.low < 0 ? " + " + r1(-o.low) + " m (" + o.lowText + ")" : "") + " = " + o.headland.sum + " m"
     + ", rounded up to whole tool widths (the form's tool widths box), so nothing that is not straight on a pass goes past the headland line"},
   {key: "spacing", name: "Track spacing (not a setting)", value: r2(spacing) + " m", why: "implement width " + i.width + " m − overlap " + i.overlap + " m; AgOpenGPS works it out itself"},
   {key: "rMin", name: "Tightest turn of the machine (not a setting)", value: r1(rMin) + " m", why: rMinWhy},
  );
  if (tyreCheck || stopDeg !== null) {
   const where = i.hitchLength < tyreBack ? "inside the tyres' back edge" : "behind the tyres' back edge";
   const most = Math.max(...options.map(o => o.sweep.firstFoldDeg)), parts = [], value = [];
   if (tyreCheck) {
    value.push(touchDeg === null ? "never touches the tyres" : "touches the tyres at " + touchDeg + "°");
    parts.push("the " + i.drawbarWidth + " m wide drawbar from the hitch " + i.hitchLength + " m behind the rear axle (" + where + ": " + r2(tyreBack) + " m"
     + (tyreBack < i.wheelDiameter / 2 - 1e-9 ? " at the drawbar's " + i.drawbarHeight + " m height, where the " + i.wheelDiameter + " m wheel is shorter than at its axle" : "") + ") and the rear tyres, "
     + i.tyreWidth + " m wide, " + i.trackWidth + " m apart" + (touchDeg === null ? ", never meet" : ", meet when the drawbar folds " + touchDeg + "° against the tractor"));
   }
   if (stopDeg !== null) { value.push("at most " + stopDeg + "°"); parts.push("the drawbar may turn " + stopDeg + "° to each side at most (its stop, or what you typed)"); }
   if (turnSwing > 0) { value.push("swung " + turnSwing + "° in the turn"); parts.push("the implement works " + turnSwing + "° away from its drawbar's line, on the inside of the turn when the turn starts, and is swung across to the outside at once, ready for the next pass, so its axle runs wider and the drawbar folds less"); }
   rows.push({key: "fold", name: "How far the drawbar may fold (not a setting)", value: value.join(", "),
    why: parts.join("; ") + "; the turns here fold it " + Math.round(most) + "° at most" + (limit ? " (" + clearance + "° or more away)" : "")});
  }
  if (front && !harvester) {
   const nose = articulated ? i.overhang : i.wheelbase + i.overhang, at = articulated ? frontLine : axleToTool;
   if (at < nose) problems.push("The front implement's working line is " + r2(at) + " m ahead of the " + (articulated ? "front" : "rear") + " axle, behind the nose (" + r2(nose) + " m): AgOpenGPS's Hitch Length of a front implement is from the pivot, the rear axle: "
    + (articulated ? "" : "the wheelbase + ") + "the front axle to the boom or the cutter bar.");
  }
  if (!follows) problems.push("The drawbar is longer than the hitch's turn radius: the implement cannot follow this turn. Set a bigger radius or a shorter drawbar.");
  if (problems.length) return {problems, rows: [], options: []};   // found only once the turns are worked out: still no suggestions
  return {problems, rows, machine: i.machine, spacing: r2(spacing), rMin: r1(rMin), radius: r1(radius), wide, skip, landing: r1(landing), omega, kturn, kturnBack,
   bodyName, noseReach: r1(noseReach), toolReach: r1(toolReach), reach: r1(reach), margin: r1(margin), distance, axleToTool: r1(axleToTool), toolRadius: r1(toolRadius), halfOut: r1(halfOut),
   extension, leg, options, chosen: o.key, kTurnOut, headlandOf, tram, touchDeg, stopDeg, foldLimit, bodyHalf: r2(bodyHalf), tyreBack: r2(tyreBack)};
 }

 const api = {suggest, omegaDepth, omegaPath, uTurnKind, kTurnBack, kTurnDepth, turnPath, sweep, depthOf, drawbarTouchDeg, steadyFoldDeg, steadyAxleRadius, tyreReach,
  VERSION, RADIUS_FACTOR, RADIUS_FLOOR, MARGIN, SMOOTHING, MAX_HITCH_DEG, FOLD_CLEARANCE_DEG, K_TURN_ARC, EXTENSION_MIN, EXTENSION_MAX, DISTANCE_MIN};
 if (typeof module !== "undefined" && module.exports) module.exports = api; else root.AowSettings = api;
})(typeof window !== "undefined" ? window : globalThis);
