/*
  fake-controller.js
  Shared fake gantry controller for the prototype versions (A and B).

  It speaks the JSON messages the real STM32 controller will:

    app -> controller
      {"type":"home"}
      {"type":"target","x":40,"y":25}             straight move
      {"type":"path","points":[[20,30],[40,25]]}  move through points in order (proposal)
      {"type":"hook","z":30}                      move the hook to a height (proposal)
      {"type":"lift"}  {"type":"lower"}           hold-to-move: repeat every 100 ms while
                                                  held; the hook stops if they stop for 300 ms
      {"type":"stop"}                             ends the current move or homing
      {"type":"items","items":[...]}              objects in the workspace (proposal)
          each: {id, role:"obstacle"|"load", name, poly:[[x,y],...], cx, cy, h, weight}
          "weight" is for this simulation only; the real controller measures weight.

    controller -> app
      {"type":"status","state":"moving","homed":true,"x":12.0,"y":8.5,"z":0,
       "weight":1.2,"fault":null}                 10 times a second
      {"type":"config", ...workspace...}          on connect and when the workspace changes
      {"type":"reject","command":"target","code":"out_of_bounds","message":"..."}

    states: not_homed, homing, ready, moving, fault, estop
    fault codes: overload, stall, limit
    units: cm and kg. x, y from the bottom-left frame corner; z is measured down
    from the top of hook travel (0 = fully raised).

  Simulated hook: lowering the hook onto a load hooks it; lifting then carries it
  (the weight reading appears once it leaves the surface); lowering it until it
  rests sets it down and unhooks it.

  Paths are refused when they cross a corner post, or an object taller than the
  bottom of the hook (or of the load on it) at its current height. A raised hook
  passes over anything shorter.

  Proposals beyond the handover format, for the team to confirm: the "homed" field,
  the "reject", "config", "path", "hook" and "items" messages, and hold-to-move.

  The connection has the same shape as a WebSocket, so the real one is a one-line swap:
    const ws = GantryFake.connect();   // later: new WebSocket("ws://<controller>")

  Test panel: press the backtick key (`) or open the page with #test in the URL.
*/
(function (global) {
  'use strict';

  /* Placeholder values. Change these until the real gantry is measured. */
  var DEFAULTS = {
    width: 100,        // workspace X size, cm
    depth: 60,         // workspace Y size, cm
    post: 6,           // corner post size (square), cm
    zMax: 40,          // hook travel from top (0) to the floor, cm
    speed: 8,          // X-Y speed, cm/s
    zSpeed: 4,         // hook speed, cm/s
    weightLimit: 2.0,  // kg
    clearance: 3       // cm the gantry keeps between a load or the hook and any object
  };
  var STATUS_HZ = 10, HOLD_TIMEOUT_MS = 300, LATENCY_MS = 15, POWER_LOSS_MS = 1800;

  var cfg = Object.assign({}, DEFAULTS);
  var sim = {
    state: 'not_homed', homed: false,
    x: 57.0, y: 33.0, z: 12.0,
    move: null,          // {kind:'path'|'home'|'hook', ...}
    zDir: 0, lastHold: 0,
    items: [],           // from the app
    carried: null,       // {id, h, weight}
    justReleased: false,
    overrideWeight: 0,   // test panel: the next pickup weighs this instead
    fault: null, frozen: false, powerOffUntil: 0,
    armed: null          // 'stall' | 'limit' | 'estop': fires halfway through the next move
  };
  var conns = [], listeners = [];

  function now() { return performance.now(); }
  function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }
  function r1(v) { return Math.round(v * 10) / 10; }
  function r2(v) { return Math.round(v * 100) / 100; }
  function isPowerOff() { return sim.powerOffUntil > 0; }
  function silent() { return sim.frozen || isPowerOff(); }

  /* ---------------- geometry ---------------- */
  function posts() {
    var p = cfg.post, w = cfg.width, d = cfg.depth;
    return [[[0, 0], [p, 0], [p, p], [0, p]], [[w - p, 0], [w, 0], [w, p], [w - p, p]],
      [[w - p, d - p], [w, d - p], [w, d], [w - p, d]], [[0, d - p], [p, d - p], [p, d], [0, d]]];
  }
  // convex polygon (counter-clockwise) contains point, strictly
  function inside(poly, x, y) {
    for (var i = 0; i < poly.length; i++) {
      var a = poly[i], b = poly[(i + 1) % poly.length];
      if ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]) <= 0.001) return false;
    }
    return true;
  }
  // does segment a->b pass through the interior of convex polygon (Cyrus-Beck)
  function segHits(poly, ax, ay, bx, by) {
    var tE = 0, tL = 1, dx = bx - ax, dy = by - ay, e = 0.02;
    for (var i = 0; i < poly.length; i++) {
      var a = poly[i], b = poly[(i + 1) % poly.length];
      var nx = b[1] - a[1], ny = -(b[0] - a[0]);
      var len = Math.hypot(nx, ny) || 1; nx /= len; ny /= len;
      var num = nx * (ax - a[0]) + ny * (ay - a[1]) + e;   // shrink by e: touching is fine
      var den = nx * dx + ny * dy;
      if (Math.abs(den) < 1e-12) { if (num > 0) return false; continue; }
      var t = -num / den;
      if (den < 0) { if (t > tE) tE = t; } else { if (t < tL) tL = t; }
      if (tE >= tL) return false;
    }
    return tL - tE > 1e-6;
  }
  // what the hook would hit moving at its current height: posts, and objects taller than
  // the bottom of the hook (or of the load on it), less a small margin
  function blockers() {
    var list = posts().map(function (p) { return { poly: p, name: 'corner post' }; });
    var bottom = cfg.zMax - sim.z - (sim.carried ? sim.carried.h : 0);
    sim.items.forEach(function (it) {
      if (sim.carried && it.id === sim.carried.id) return;
      if (it.h + 0.5 > bottom) list.push({ poly: it.poly, name: it.name || it.role });
    });
    return list;
  }
  function checkPath(points) {
    var bl = blockers(), px = sim.x, py = sim.y;
    for (var i = 0; i < points.length; i++) {
      var x = points[i][0], y = points[i][1];
      if (!isFinite(x) || !isFinite(y)) return { ok: false, code: 'bad_value', message: 'Points must be numbers' };
      if (x < 0 || y < 0 || x > cfg.width || y > cfg.depth) return { ok: false, code: 'out_of_bounds', message: 'Point outside workspace' };
      for (var j = 0; j < bl.length; j++) {
        var b = bl[j];
        var skip = (i === 0 && inside(b.poly, px, py)) || (i === points.length - 1 && inside(b.poly, x, y));
        if (!skip && segHits(b.poly, px, py, x, y)) return { ok: false, code: 'path_blocked', message: 'Path crosses ' + b.name };
      }
      px = x; py = y;
    }
    return { ok: true };
  }
  // what is under the hook (excluding the carried load), and how low the hook can go
  function surfaceAt(x, y) {
    var best = { h: 0, item: null };
    sim.items.forEach(function (it) {
      if (sim.carried && it.id === sim.carried.id) return;
      if (inside(it.poly, x, y) && it.h > best.h) best = { h: it.h, item: it };
    });
    return best;
  }
  function zLimit() {
    var s = surfaceAt(sim.x, sim.y);
    return clamp(cfg.zMax - s.h - (sim.carried ? sim.carried.h : 0), 0, cfg.zMax);
  }
  function weight() { return (sim.carried && sim.z < zLimit() - 0.05) ? sim.carried.weight : 0; }

  /* ---------------- messages out ---------------- */
  function deliver(conn, msg) {
    var data = JSON.stringify(msg);
    setTimeout(function () { if (conn.readyState === 1 && typeof conn.onmessage === 'function') conn.onmessage({ data: data }); }, LATENCY_MS);
  }
  function broadcast(msg) { conns.forEach(function (c) { deliver(c, msg); }); }
  function configMsg() {
    return { type: 'config', width: cfg.width, depth: cfg.depth, post: cfg.post, zMax: cfg.zMax, speed: cfg.speed,
      zSpeed: cfg.zSpeed, weightLimit: cfg.weightLimit, clearance: cfg.clearance, homeX: cfg.post, homeY: cfg.post };
  }
  function statusMsg() {
    return { type: 'status', state: sim.state, homed: sim.homed, x: r1(sim.x), y: r1(sim.y), z: r1(sim.z),
      weight: r2(weight()), fault: sim.fault ? { code: sim.fault.code, message: sim.fault.message } : null };
  }
  function reject(command, code, message) { broadcast({ type: 'reject', command: command, code: code, message: message }); }

  /* ---------------- commands in ---------------- */
  function isOverload() { return sim.state === 'fault' && sim.fault && sim.fault.code === 'overload'; }
  function handle(raw) {
    if (silent()) return;
    var msg;
    try { msg = JSON.parse(raw); } catch (e) { return; }
    switch (msg && msg.type) {
      case 'home': return cmdHome();
      case 'target': return cmdPath('target', [[Number(msg.x), Number(msg.y)]]);
      case 'path': return cmdPath('path', Array.isArray(msg.points) ? msg.points.map(function (p) { return [Number(p[0]), Number(p[1])]; }) : []);
      case 'hook': return cmdHook(Number(msg.z));
      case 'lift': return cmdHold(-1);
      case 'lower': return cmdHold(1);
      case 'stop': return cmdStop();
      case 'items': return cmdItems(msg.items);
      default: return reject(String(msg && msg.type), 'unknown', 'Unknown command');
    }
  }
  function readyCheck(cmd) {
    if (sim.state === 'estop') { reject(cmd, 'estop', 'E-stop active'); return false; }
    if (!sim.homed) { reject(cmd, 'not_homed', 'Home first'); return false; }
    if (sim.state === 'fault') { reject(cmd, 'fault', 'Clear the fault first'); return false; }
    if (sim.state !== 'ready') { reject(cmd, 'busy', 'Gantry is busy'); return false; }
    return true;
  }
  function cmdHome() {
    if (sim.state === 'estop') return reject('home', 'estop', 'E-stop active');
    if (sim.state === 'homing') return;
    if (sim.state === 'moving') return reject('home', 'busy', 'Gantry is moving');
    if (isOverload()) return reject('home', 'overload', 'Lower the load before homing');
    sim.fault = null; sim.zDir = 0; sim.homed = false; sim.state = 'homing';
    sim.move = { kind: 'home', phase: 'raise', pts: [[cfg.post, cfg.post]], idx: 0, fromX: sim.x, fromY: sim.y };
    notify();
  }
  function cmdPath(cmd, pts) {
    if (!readyCheck(cmd)) return;
    if (!pts.length) return reject(cmd, 'bad_value', 'No points');
    var c = checkPath(pts);
    if (!c.ok) return reject(cmd, c.code, c.message);
    var total = 0, px = sim.x, py = sim.y;
    pts.forEach(function (p) { total += Math.hypot(p[0] - px, p[1] - py); px = p[0]; py = p[1]; });
    sim.move = { kind: 'path', pts: pts, idx: 0, total: total, done: 0 };
    sim.state = 'moving';
    notify();
  }
  function cmdHook(z) {
    if (!readyCheck('hook')) return;
    if (!isFinite(z)) return reject('hook', 'bad_value', 'z must be a number');
    var to = clamp(z, 0, zLimit());
    if (Math.abs(to - sim.z) < 0.05) return;
    sim.move = { kind: 'hook', toZ: to };
    sim.state = 'moving';
    notify();
  }
  function cmdHold(dir) {
    var cmd = dir < 0 ? 'lift' : 'lower';
    if (sim.state === 'estop') return reject(cmd, 'estop', 'E-stop active');
    var overloadLower = isOverload() && dir > 0;
    var manualZ = sim.state === 'moving' && !sim.move;
    if (!overloadLower && !manualZ && !readyCheck(cmd)) return;
    if ((dir < 0 && sim.z <= 0) || (dir > 0 && sim.z >= zLimit())) { sim.zDir = 0; return; }
    sim.zDir = dir; sim.lastHold = now();
    if (!overloadLower) sim.state = 'moving';
  }
  function cmdStop() {
    sim.zDir = 0;
    if (sim.state === 'homing') { sim.move = null; sim.state = 'not_homed'; }
    else if (sim.state === 'moving') { sim.move = null; sim.state = 'ready'; }
    notify();
  }
  function cmdItems(list) {
    if (!Array.isArray(list)) return;
    sim.items = list.filter(function (it) { return it && Array.isArray(it.poly) && it.poly.length >= 3; }).map(function (it) {
      return { id: String(it.id), role: it.role === 'load' ? 'load' : 'obstacle', name: String(it.name || ''),
        poly: it.poly.map(function (p) { return [Number(p[0]), Number(p[1])]; }),
        cx: Number(it.cx), cy: Number(it.cy), h: Math.max(0, Number(it.h) || 0), weight: Math.max(0, Number(it.weight) || 0) };
    });
    if (sim.carried && !sim.items.some(function (it) { return it.id === sim.carried.id; })) sim.carried = null;
    notify();
  }

  /* ---------------- hook contact: pick up and set down ---------------- */
  function moveItem(it, x, y) {
    var dx = x - it.cx, dy = y - it.cy;
    it.poly = it.poly.map(function (p) { return [p[0] + dx, p[1] + dy]; });
    it.cx = x; it.cy = y;
  }
  function onHookLimit() {       // the hook (or its load) just reached the lowest point it can
    if (sim.carried) {
      var it = sim.items.filter(function (i) { return i.id === sim.carried.id; })[0];
      if (it) moveItem(it, sim.x, sim.y);
      sim.carried = null; sim.justReleased = true;
    } else if (!sim.justReleased) {
      var s = surfaceAt(sim.x, sim.y);
      if (s.item && s.item.role === 'load') {
        sim.carried = { id: s.item.id, h: s.item.h, weight: sim.overrideWeight || s.item.weight };
        sim.overrideWeight = 0;
      }
    }
    notify();
  }

  /* ---------------- simulation ---------------- */
  function stepAlong(dt) {        // follow move.pts; returns true when the last point is reached
    var m = sim.move, step = cfg.speed * dt;
    while (step > 0 && m.idx < m.pts.length) {
      var t = m.pts[m.idx], dx = t[0] - sim.x, dy = t[1] - sim.y, d = Math.hypot(dx, dy);
      if (d <= step) { sim.x = t[0]; sim.y = t[1]; step -= d; m.done = (m.done || 0) + d; m.idx++; }
      else { sim.x += dx / d * step; sim.y += dy / d * step; m.done = (m.done || 0) + step; step = 0; }
    }
    return m.idx >= m.pts.length;
  }
  function fire(evt) {
    if (evt === 'stall' || evt === 'limit') {
      sim.move = null; sim.zDir = 0; sim.homed = false; sim.state = 'fault';
      sim.fault = evt === 'stall' ? { code: 'stall', message: 'X-Y motor stall detected' }
        : { code: 'limit', message: 'Limit switch triggered outside homing' };
    } else if (evt === 'estop') {
      sim.move = null; sim.zDir = 0; sim.fault = null; sim.state = 'estop';
    }
    notify();
  }
  function moveZ(toward, dt) {        // returns true when it stops (target or limit)
    var lim = zLimit(), to = Math.min(toward, lim), step = cfg.zSpeed * dt;
    if (Math.abs(to - sim.z) <= step) {
      var down = to > sim.z;
      sim.z = to;
      if (down && to >= lim - 1e-9 && toward >= lim) onHookLimit();
      return true;
    }
    sim.z += (to > sim.z ? 1 : -1) * step;
    if (sim.justReleased && sim.z < lim - 1) sim.justReleased = false;
    return false;
  }

  var lastTick = now();
  function tick() {
    var t = now(), dt = Math.min(0.2, (t - lastTick) / 1000);
    lastTick = t;
    if (isPowerOff()) {
      if (t >= sim.powerOffUntil) {
        sim.powerOffUntil = 0;
        sim.state = 'not_homed'; sim.homed = false; sim.move = null; sim.zDir = 0; sim.fault = null; sim.armed = null;
        broadcast(configMsg()); notify();
      }
      return;
    }
    if (sim.frozen) return;

    if (sim.zDir && t - sim.lastHold > HOLD_TIMEOUT_MS) sim.zDir = 0;
    if (sim.zDir && (sim.state === 'moving' || isOverload()) && !sim.move) {
      if (moveZ(sim.zDir < 0 ? 0 : cfg.zMax, dt)) sim.zDir = 0;
    }

    var m = sim.move;
    if (sim.state === 'homing' && m) {
      if (m.phase === 'raise') { if (moveZ(0, dt)) m.phase = 'travel'; }
      else if (stepAlong(dt)) { sim.homed = true; sim.state = 'ready'; sim.move = null; sim.x = cfg.post; sim.y = cfg.post; }
    } else if (sim.state === 'moving' && m && m.kind === 'path') {
      var done = stepAlong(dt);
      if (sim.armed && m.total > 0 && m.done / m.total >= 0.5) { var e = sim.armed; sim.armed = null; fire(e); }
      else if (done) { sim.move = null; sim.state = 'ready'; }
    } else if (sim.state === 'moving' && m && m.kind === 'hook') {
      if (moveZ(m.toZ, dt)) { sim.move = null; sim.state = 'ready'; }
    }
    if (sim.state === 'moving' && !sim.move && sim.zDir === 0) sim.state = 'ready';

    var w = weight();
    if (w > cfg.weightLimit && sim.state !== 'estop' && !isOverload()) {
      sim.zDir = 0; sim.move = null; sim.state = 'fault';
      sim.fault = { code: 'overload', message: 'Load ' + w.toFixed(1) + ' kg exceeds limit ' + cfg.weightLimit.toFixed(1) + ' kg' };
      notify();
    }
    if (isOverload() && w <= cfg.weightLimit) { sim.fault = null; sim.state = sim.homed ? 'ready' : 'not_homed'; notify(); }
  }
  setInterval(tick, 25);
  setInterval(function () {
    if (!silent()) broadcast(statusMsg());
    listeners.forEach(function (fn) { fn(); });
  }, 1000 / STATUS_HZ);

  /* ---------------- WebSocket-shaped connection ---------------- */
  function connect() {
    var conn = {
      readyState: 0, onopen: null, onmessage: null, onclose: null, onerror: null,
      send: function (data) { if (conn.readyState === 1) setTimeout(function () { handle(String(data)); }, LATENCY_MS); },
      close: function () {
        conn.readyState = 3; conns = conns.filter(function (c) { return c !== conn; });
        if (typeof conn.onclose === 'function') conn.onclose({});
      }
    };
    conns.push(conn);
    setTimeout(function () {
      conn.readyState = 1;
      if (typeof conn.onopen === 'function') conn.onopen({});
      if (!silent()) deliver(conn, configMsg());
    }, 40);
    return conn;
  }

  /* ---------------- test panel actions ---------------- */
  function notify() { listeners.forEach(function (fn) { fn(); }); }
  var test = {
    trigger: function (evt, when) {
      if (silent()) return;
      if (when === 'next') { sim.armed = evt; notify(); return; }
      fire(evt);
    },
    cancelArmed: function () { sim.armed = null; notify(); },
    resetEstop: function (keepPosition) {
      if (sim.state !== 'estop' || silent()) return;
      if (!keepPosition) sim.homed = false;
      sim.state = sim.homed ? 'ready' : 'not_homed'; notify();
    },
    powerLoss: function () { if (!isPowerOff()) { sim.powerOffUntil = now() + POWER_LOSS_MS; sim.zDir = 0; notify(); } },
    setFrozen: function (on) { sim.frozen = !!on; if (!on) lastTick = now(); notify(); },
    setOverride: function (kg) { sim.overrideWeight = Math.max(0, Number(kg) || 0); notify(); },
    applyConfig: function (next) {
      Object.keys(DEFAULTS).forEach(function (k) { if (k in next && isFinite(next[k]) && next[k] > 0) cfg[k] = Number(next[k]); });
      cfg.post = Math.min(cfg.post, cfg.width / 3, cfg.depth / 3);
      sim.x = clamp(sim.x, 0, cfg.width); sim.y = clamp(sim.y, 0, cfg.depth); sim.z = clamp(sim.z, 0, cfg.zMax);
      sim.move = null; sim.zDir = 0;
      if (sim.state !== 'estop') { sim.homed = false; sim.fault = null; sim.state = 'not_homed'; }
      if (!silent()) broadcast(configMsg());
      notify();
    },
    resetConfig: function () { test.applyConfig(DEFAULTS); }
  };

  /* ---------------- hidden test panel ---------------- */
  var PANEL_CSS = [
    '#gf-panel{position:fixed;top:0;right:0;bottom:0;width:340px;max-width:92vw;z-index:2147483000;',
    'background:#22292d;color:#e9ecea;font:13px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;',
    'box-shadow:-8px 0 24px rgba(0,0,0,.25);transform:translateX(105%);transition:transform .18s ease-out;',
    'overflow-y:auto;padding:14px 16px 24px;box-sizing:border-box}',
    '#gf-panel.gf-open{transform:none}#gf-panel *{box-sizing:border-box}',
    '#gf-panel h2{font-size:15px;margin:0;font-weight:650}',
    '#gf-panel h3{font-size:12.5px;font-weight:650;color:#b8c2c6;margin:18px 0 8px;border-top:1px solid #3a4449;padding-top:12px}',
    '#gf-panel .gf-top{display:flex;justify-content:space-between;align-items:center;gap:8px}',
    '#gf-panel .gf-note{color:#a7b1b5;margin:4px 0 0;font-size:12px}',
    '#gf-panel .gf-live{font-variant-numeric:tabular-nums;background:#2c3438;border-radius:6px;padding:8px 10px;line-height:1.6}',
    '#gf-panel .gf-live b{font-weight:600;color:#fff}',
    '#gf-panel .gf-grid{display:grid;grid-template-columns:1fr 1fr;gap:6px}',
    '#gf-panel button{font:inherit;color:#e9ecea;background:#38434a;border:1px solid #56636a;border-radius:6px;padding:7px 8px;cursor:pointer;text-align:left;min-height:34px}',
    '#gf-panel button:hover:not(:disabled){background:#435058}#gf-panel button:disabled{opacity:.45;cursor:not-allowed}',
    '#gf-panel button.gf-danger{border-color:#c0574d}#gf-panel button.gf-on{background:#4a3d1a;border-color:#c9a23a}',
    '#gf-panel button:focus-visible,#gf-panel input:focus-visible{outline:2px solid #8fb8ff;outline-offset:1px}',
    '#gf-panel .gf-full{grid-column:1/-1}',
    '#gf-panel label.gf-radio{display:inline-flex;gap:5px;align-items:center;margin-right:12px;cursor:pointer}',
    '#gf-panel .gf-armed{margin-top:8px;padding:6px 8px;border-radius:6px;background:#4a3d1a;color:#f6dc8c;display:flex;justify-content:space-between;align-items:center;gap:8px}',
    '#gf-panel .gf-fields{display:grid;grid-template-columns:1fr 1fr;gap:8px 10px}',
    '#gf-panel .gf-fields label{display:flex;flex-direction:column;gap:3px;color:#b8c2c6;font-size:12px}',
    '#gf-panel input[type=number]{font:inherit;width:100%;background:#1a2023;color:#fff;border:1px solid #56636a;border-radius:5px;padding:5px 7px}',
    '#gf-panel .gf-row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin-top:6px}'
  ].join('');
  var PANEL_HTML = [
    '<div class="gf-top"><h2>Test panel</h2><button type="button" data-a="hide">Hide</button></div>',
    '<p class="gf-note">For the person running the test. Press the backtick key (`) to show or hide.</p>',
    '<h3>Controller right now</h3><div class="gf-live" data-live></div>',
    '<h3>Events</h3>',
    '<div><label class="gf-radio"><input type="radio" name="gf-when" value="now" checked> Fire now</label>',
    '<label class="gf-radio"><input type="radio" name="gf-when" value="next"> Halfway through next move</label></div>',
    '<div class="gf-grid" style="margin-top:8px">',
    '<button type="button" data-a="stall">Stall fault</button><button type="button" data-a="limit">Unexpected limit hit</button>',
    '<button type="button" class="gf-danger gf-full" data-a="estop">Press E-stop</button>',
    '<button type="button" data-a="reset-keep">Reset E-stop, position kept</button><button type="button" data-a="reset-lost">Reset E-stop, position lost</button>',
    '<button type="button" data-a="power">Power loss (restarts as not homed)</button><button type="button" data-a="freeze">Freeze controller</button>',
    '</div><div data-armed></div>',
    '<h3>Next pickup</h3>',
    '<p class="gf-note" style="margin:0 0 6px">Make the next load the hook picks up secretly heavier than listed (task 3).</p>',
    '<div class="gf-row"><button type="button" data-ov="0">Weight as listed</button><button type="button" data-ov="2.6">2.6 kg, overweight</button></div>',
    '<h3>Workspace</h3><div class="gf-fields">',
    '<label>Width, cm<input type="number" step="1" min="20" data-k="width"></label>',
    '<label>Depth, cm<input type="number" step="1" min="20" data-k="depth"></label>',
    '<label>Corner post, cm<input type="number" step="0.5" min="1" data-k="post"></label>',
    '<label>Hook travel, cm<input type="number" step="1" min="5" data-k="zMax"></label>',
    '<label>Speed, cm/s<input type="number" step="0.5" min="0.5" data-k="speed"></label>',
    '<label>Hook speed, cm/s<input type="number" step="0.5" min="0.5" data-k="zSpeed"></label>',
    '<label>Weight limit, kg<input type="number" step="0.1" min="0.1" data-k="weightLimit"></label>',
    '<label>Clearance, cm<input type="number" step="0.5" min="0.5" data-k="clearance"></label>',
    '</div><div class="gf-row" style="margin-top:10px"><button type="button" data-a="apply">Apply (gantry must re-home)</button><button type="button" data-a="defaults">Defaults</button></div>'
  ].join('');

  function buildPanel() {
    if (document.getElementById('gf-panel')) return;
    var style = document.createElement('style'); style.textContent = PANEL_CSS; document.head.appendChild(style);
    var el = document.createElement('aside');
    el.id = 'gf-panel'; el.setAttribute('aria-label', 'Test panel'); el.setAttribute('aria-hidden', 'true');
    el.innerHTML = PANEL_HTML;
    document.body.appendChild(el);
    var live = el.querySelector('[data-live]'), armedBox = el.querySelector('[data-armed]');
    var inputs = el.querySelectorAll('input[data-k]');
    function fillInputs() { inputs.forEach(function (i) { i.value = cfg[i.getAttribute('data-k')]; }); }
    fillInputs();
    function when() { var r = el.querySelector('input[name=gf-when]:checked'); return r ? r.value : 'now'; }
    function setOpen(open) { el.classList.toggle('gf-open', open); el.setAttribute('aria-hidden', open ? 'false' : 'true'); if (open) fillInputs(); }
    el.addEventListener('click', function (e) {
      var b = e.target.closest('button'); if (!b) return;
      var a = b.getAttribute('data-a'), ov = b.getAttribute('data-ov');
      if (ov !== null) { test.setOverride(ov); return; }
      switch (a) {
        case 'hide': setOpen(false); break;
        case 'stall': case 'limit': case 'estop': test.trigger(a, when()); break;
        case 'reset-keep': test.resetEstop(true); break;
        case 'reset-lost': test.resetEstop(false); break;
        case 'power': test.powerLoss(); break;
        case 'freeze': test.setFrozen(!sim.frozen); break;
        case 'cancel-armed': test.cancelArmed(); break;
        case 'apply':
          var next = {}; inputs.forEach(function (i) { next[i.getAttribute('data-k')] = parseFloat(i.value); });
          test.applyConfig(next); fillInputs(); break;
        case 'defaults': test.resetConfig(); fillInputs(); break;
      }
    });
    function refresh() {
      var off = isPowerOff();
      var carriedName = '';
      if (sim.carried) { var ci = sim.items.filter(function (i) { return i.id === sim.carried.id; })[0]; carriedName = (ci ? ci.name : 'load') + ' (' + sim.carried.weight.toFixed(1) + ' kg)'; }
      live.innerHTML = 'State <b>' + (off ? 'powered off' : sim.state) + '</b>, homed <b>' + (sim.homed ? 'yes' : 'no') + '</b>' +
        (sim.frozen ? ', <b>frozen</b> (no status)' : '') + '<br>Position <b>' + sim.x.toFixed(1) + ', ' + sim.y.toFixed(1) +
        '</b> cm, hook <b>' + sim.z.toFixed(1) + '</b> cm down<br>Weight reading <b>' + weight().toFixed(1) + '</b> kg (limit ' +
        cfg.weightLimit.toFixed(1) + ')<br>On the hook <b>' + (carriedName || 'nothing') + '</b>, objects known <b>' + sim.items.length + '</b>' +
        (sim.fault ? '<br>Fault <b>' + sim.fault.code + '</b>' : '');
      armedBox.innerHTML = sim.armed ? '<div class="gf-armed"><span>Armed: ' + (sim.armed === 'estop' ? 'E-stop' : sim.armed === 'stall' ? 'stall fault' : 'limit hit') +
        ' halfway through the next move</span><button type="button" data-a="cancel-armed">Cancel</button></div>' : '';
      var estop = sim.state === 'estop' && !off;
      el.querySelector('[data-a=reset-keep]').disabled = !estop;
      el.querySelector('[data-a=reset-lost]').disabled = !estop;
      el.querySelector('[data-a=freeze]').textContent = sim.frozen ? 'Unfreeze controller' : 'Freeze controller';
      el.querySelector('[data-a=power]').disabled = off;
      el.querySelector('[data-ov="0"]').classList.toggle('gf-on', !sim.overrideWeight);
      el.querySelector('[data-ov="2.6"]').classList.toggle('gf-on', !!sim.overrideWeight);
    }
    listeners.push(refresh); refresh();
    document.addEventListener('keydown', function (e) {
      if (e.key === '`' && !e.ctrlKey && !e.metaKey && !e.altKey) { e.preventDefault(); setOpen(!el.classList.contains('gf-open')); }
    });
    if (/(^|#|&)test\b/.test(location.hash)) setOpen(true);
  }
  if (typeof document !== 'undefined') {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', buildPanel); else buildPanel();
  }

  global.GantryFake = { connect: connect, DEFAULTS: DEFAULTS, _test: test, _sim: sim, _cfg: cfg };
})(window);
