/* KineChain 6DOF workbench controller.
 * Wires the local KineChain engine (src/robotics.js) to the page. All
 * geometry is computed locally; nothing leaves the browser.
 */
(function () {
  'use strict';
  const K = window.KineChain;
  const $ = id => document.getElementById(id);
  const els = {
    engineBadge: $('engineBadge'), themeToggle: $('themeToggle'), helpToggle: $('helpToggle'),
    helpPanel: $('helpPanel'), robotSelect: $('robotSelect'), presetSelect: $('presetSelect'),
    presetNote: $('presetNote'), jointSliders: $('jointSliders'), homeBtn: $('homeBtn'), randBtn: $('randBtn'),
    tgtX: $('tgtX'), tgtY: $('tgtY'), tgtZ: $('tgtZ'), tgtRoll: $('tgtRoll'), tgtPitch: $('tgtPitch'), tgtYaw: $('tgtYaw'),
    solveIkBtn: $('solveIkBtn'), targetFromPoseBtn: $('targetFromPoseBtn'),
    obsX: $('obsX'), obsY: $('obsY'), obsZ: $('obsZ'), obsR: $('obsR'), obsAddBtn: $('obsAddBtn'),
    obsClearBtn: $('obsClearBtn'), obsList: $('obsList'), wpSelect: $('wpSelect'), planBtn: $('planBtn'),
    playBtn: $('playBtn'), scrubSlider: $('scrubSlider'), scrubOut: $('scrubOut'),
    statPos: $('statPos'), statRpy: $('statRpy'), statManip: $('statManip'), statSigma: $('statSigma'),
    statSing: $('statSing'), statColl: $('statColl'), statRisk: $('statRisk'),
    riskBar: $('riskBar'), riskMeter: $('riskMeter'), riskPill: $('riskPill'), statusLine: $('statusLine'),
    seqMode: $('seqMode'), seqX: $('seqX'), seqY: $('seqY'), seqZ: $('seqZ'), seqDwell: $('seqDwell'),
    seqAddBtn: $('seqAddBtn'), seqAddCurBtn: $('seqAddCurBtn'), seqClearBtn: $('seqClearBtn'),
    seqPlanBtn: $('seqPlanBtn'), seqList: $('seqList'), seqStatus: $('seqStatus'),
    riskStrip: $('riskStrip'), riskStripNote: $('riskStripNote'),
    sideCanvas: $('sideCanvas'), topCanvas: $('topCanvas'), sideReadout: $('sideReadout'), topReadout: $('topReadout'),
    jacHead: $('jacHead'), jacBody: $('jacBody'), urdfOut: $('urdfOut'), urdfStat: $('urdfStat'),
    exportUrdfBtn: $('exportUrdfBtn'), dlUrdfBtn: $('dlUrdfBtn'), dlJsonBtn: $('dlJsonBtn'), dlCsvBtn: $('dlCsvBtn'),
    dlWpJsonBtn: $('dlWpJsonBtn'), dlGcodeBtn: $('dlGcodeBtn'), selfTestBtn: $('selfTestBtn'),
    selfTestOut: $('selfTestOut'), checksumOut: $('checksumOut'),
    errorStatus: $('errorStatus'), footNote: $('footNote'),
    judgeDemoBtn: $('judgeDemoBtn'), judgeDemoStatus: $('judgeDemoStatus'), judgeDemoCard: $('judgeDemoCard'),
    judgeOpening: $('judgeOpening'), judgeZero: $('judgeZero'), judgeIk: $('judgeIk'), judgePlan: $('judgePlan'),
    judgeRisk: $('judgeRisk'), judgeSelfTests: $('judgeSelfTests'), judgeVerdict: $('judgeVerdict')
  };

  const state = {
    robotName: 'PUMA-560',
    robot: K.PUMA_560,
    q: K.zeros(6),
    obstacles: [],
    plan: null,
    playing: false,
    playT: 0,
    lastIk: null,
    urdf: '',
    seq: { wps: [], dirty: false },
    lastSeq: null,
    risk: null
  };

  function fail(msg) {
    els.errorStatus.textContent = String(msg);
    els.errorStatus.hidden = false;
  }
  function clearFail() { els.errorStatus.hidden = true; els.errorStatus.textContent = ''; }
  function fmt(v, d) { return Number.isFinite(v) ? v.toFixed(d === undefined ? 3 : d) : 'n/a'; }
  function fmt3(v, d) { return v.map(x => fmt(x, d === undefined ? 3 : d)).join(', '); }
  function degOfLink(link) { return link.type === 'prismatic'; }
  // Rough outer-reach estimate for view scaling: base offset plus every
  // link's a and d magnitudes plus the tool offset.
  function reachOf(robot) {
    let r = Math.hypot(robot.base.t[0], robot.base.t[1], robot.base.t[2]);
    for (const l of robot.links) r += Math.abs(l.a) + Math.abs(l.d);
    return r + Math.hypot(robot.tool.t[0], robot.tool.t[1], robot.tool.t[2]);
  }

  function themeVars() {
    const s = getComputedStyle(document.documentElement);
    return {
      grid: s.getPropertyValue('--grid'), text: s.getPropertyValue('--muted'),
      link: s.getPropertyValue('--link-a'), linkB: s.getPropertyValue('--link-b'),
      joint: s.getPropertyValue('--joint'), obstacle: s.getPropertyValue('--obstacle'),
      target: s.getPropertyValue('--target'), accent: s.getPropertyValue('--accent'),
      ok: s.getPropertyValue('--ok'), watch: s.getPropertyValue('--risk-watch'),
      warn: s.getPropertyValue('--risk-warn'), crit: s.getPropertyValue('--risk-crit')
    };
  }

  const RISK_COLORS = { safe: 'ok', watch: 'watch', warning: 'warn', critical: 'crit' };
  function riskColor(V, level) { return V[RISK_COLORS[level] || 'ok'] || V.accent; }

  // ---------- URL hash state ----------
  function updateHash() {
    if (typeof location === 'undefined' || !location || typeof location.hash === 'undefined') return;
    const h = K.serializeHashState({
      robot: state.robotName, q: state.q,
      waypoints: state.seq.wps, mode: els.seqMode ? els.seqMode.value : null
    });
    try {
      if (typeof history !== 'undefined' && history && history.replaceState) history.replaceState(null, '', h);
      else location.hash = h;
    } catch (e) { /* hash writes are best effort */ }
  }

  // ---------- joint sliders ----------
  function buildSliders() {
    const host = els.jointSliders;
    host.replaceChildren();
    const n = state.robot.dof;
    for (let i = 0; i < n; i++) {
      const link = state.robot.links[i];
      const row = document.createElement('div');
      row.className = 'control-row';
      const label = document.createElement('label');
      label.setAttribute('for', 'j' + i);
      const isPrism = degOfLink(link);
      label.textContent = 'j' + (i + 1) + ' ' + link.name + (isPrism ? ' (m)' : ' (rad)');
      const out = document.createElement('output');
      out.id = 'j' + i + 'Out';
      out.textContent = fmt(state.q[i]);
      const input = document.createElement('input');
      input.type = 'range';
      input.id = 'j' + i;
      input.min = String(link.lo);
      input.max = String(link.hi);
      input.step = isPrism ? '0.005' : '0.01';
      input.value = String(state.q[i]);
      input.addEventListener('input', () => {
        state.q[i] = Number(input.value);
        out.textContent = fmt(state.q[i]);
        syncPresetSelect();
        state.plan = null;
        render();
        updateHash();
      });
      row.append(label, out, input);
      host.appendChild(row);
    }
  }

  function syncSliders() {
    for (let i = 0; i < state.robot.dof; i++) {
      const input = $('j' + i);
      const out = $('j' + i + 'Out');
      if (input && out) {
        input.value = String(state.q[i]);
        out.textContent = fmt(state.q[i]);
      }
    }
  }

  // ---------- presets ----------
  function buildPresets() {
    const sel = els.presetSelect;
    sel.replaceChildren();
    const opt = (v, t) => { const o = document.createElement('option'); o.value = v; o.textContent = t; return o; };
    sel.appendChild(opt('custom', 'Custom (sliders)'));
    for (const p of K.PRESETS) {
      if (p.robot !== state.robotName) continue;
      sel.appendChild(opt(p.id, p.label));
    }
  }

  // Every robot opens on a bent preset pose. The zero pose is singular on
  // each shipped robot, so it made a misleading first picture.
  const STARTUP_PRESET = { 'PUMA-560': 'ready', 'UR5e': 'ur5-reach', 'SCARA-4': 'scara-park' };

  function startupPose(name, dof) {
    const p = K.getPreset(STARTUP_PRESET[name]);
    if (!p || p.robot !== name) return K.zeros(dof);
    const q = p.q.slice(0, dof);
    while (q.length < dof) q.push(0);
    return q;
  }

  // Name the shipped pose the joint vector equals, or Custom when it matches
  // none. Call it after every pose change that does not come from the preset
  // select, so the control never keeps naming a pose the arm has left.
  function syncPresetSelect() {
    const match = K.PRESETS.find(p => p.robot === state.robotName && p.q.length === state.robot.dof &&
      p.q.every((v, i) => Math.abs(v - state.q[i]) < 1e-9));
    els.presetSelect.value = match ? match.id : 'custom';
    els.presetNote.textContent = match
      ? 'Preset ' + match.label + ' applied to ' + state.robotName + '.'
      : 'Sliders drive the joint vector directly.';
  }

  // ---------- canvas drawing ----------
  function fitCanvas(canvas) {
    const rect = canvas.getBoundingClientRect ? canvas.getBoundingClientRect() : null;
    const attrW = Number(canvas.getAttribute('width')) || canvas.width || 560;
    const attrH = Number(canvas.getAttribute('height')) || canvas.height || 420;
    const cssW = rect && rect.width ? rect.width : attrW;
    const cssH = rect && rect.height ? rect.height : attrH;
    const scale = Math.max(1, Math.min(3, window.devicePixelRatio || 1));
    const pw = Math.max(1, Math.round(cssW * scale));
    const ph = Math.max(1, Math.round(cssH * scale));
    if (canvas.width !== pw || canvas.height !== ph) { canvas.width = pw; canvas.height = ph; }
    const ctx = canvas.getContext('2d');
    if (ctx && ctx.setTransform) ctx.setTransform(scale, 0, 0, scale, 0, 0);
    return { ctx, w: cssW, h: cssH };
  }
  function drawView(canvas, axes) {
    // axes: [indexForX, indexForY] into the 3D world point
    const view = fitCanvas(canvas);
    const ctx = view.ctx;
    const W = view.w, H = view.h;
    const V = themeVars();
    ctx.clearRect(0, 0, W, H);
    const reach = reachOf(state.robot);
    const scale = 0.42 * Math.min(W, H) / Math.max(0.15, reach);
    const cx = W / 2, cy = H * 0.55;
    const P = p => [cx + p[axes[0]] * scale, cy - p[axes[1]] * scale];

    // grid circles at 25%, 50%, 100% reach
    ctx.strokeStyle = V.grid;
    ctx.lineWidth = 1;
    for (const f of [0.25, 0.5, 0.75]) {
      ctx.beginPath();
      ctx.arc(cx, cy, reach * f * scale, 0, Math.PI * 2);
      ctx.stroke();
    }
    // reach envelope ring, colour coded by the live singularity risk level
    ctx.strokeStyle = riskColor(V, state.risk ? state.risk.level : 'safe');
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(cx, cy, reach * scale, 0, Math.PI * 2);
    ctx.stroke();
    ctx.lineWidth = 1;
    // ground line on the side view
    if (axes[1] === 2) {
      ctx.strokeStyle = V.text;
      ctx.beginPath();
      const g = P([-reach, 0, 0]);
      const g2 = P([reach, 0, 0]);
      ctx.moveTo(g[0], g[1]); ctx.lineTo(g2[0], g2[1]);
      ctx.stroke();
    }

    const fk = K.forwardKinematics(state.robot, state.q);
    const frames = fk.frames;

    // obstacles as circles
    for (const ob of state.obstacles) {
      const c = P([ob.x, ob.y, ob.z]);
      ctx.beginPath();
      ctx.fillStyle = V.obstacle;
      ctx.globalAlpha = 0.25;
      ctx.arc(c[0], c[1], ob.radius * scale, 0, Math.PI * 2);
      ctx.fill();
      ctx.globalAlpha = 1;
      ctx.strokeStyle = V.obstacle;
      ctx.beginPath();
      ctx.arc(c[0], c[1], ob.radius * scale, 0, Math.PI * 2);
      ctx.stroke();
    }

    // planned path
    if (state.plan) {
      ctx.strokeStyle = V.target;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      let started = false;
      for (const s of state.plan.sampleRange(64)) {
        const e = K.endPose(state.robot, s.q);
        const p = P(e.t);
        if (!started) { ctx.moveTo(p[0], p[1]); started = true; } else ctx.lineTo(p[0], p[1]);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // links
    ctx.lineWidth = 4;
    ctx.lineCap = 'round';
    for (let i = 0; i < frames.length - 1; i++) {
      const a = P(frames[i].t), b = P(frames[i + 1].t);
      ctx.strokeStyle = i % 2 ? V.linkB : V.link;
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
      ctx.stroke();
    }
    // velocity ellipsoid at the tool point: projected Yoshikawa
    // manipulability, thin where the arm is near a singular direction
    try {
      const ell = K.projectEllipsoid(K.velocityEllipsoid(state.robot, state.q), axes);
      const ec = P(ell.center);
      if (ell.semi[0] > 1e-4 && Number.isFinite(ell.angle)) {
        ctx.strokeStyle = V.accent;
        ctx.lineWidth = 1.4;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.ellipse(ec[0], ec[1], Math.max(1, ell.semi[0] * scale), Math.max(1, ell.semi[1] * scale), -ell.angle, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    } catch (e) { /* ellipsoid is decorative */ }

    // joints
    for (let i = 0; i < frames.length; i++) {
      const p = P(frames[i].t);
      ctx.beginPath();
      ctx.fillStyle = i === frames.length - 1 ? riskColor(V, state.risk ? state.risk.level : 'safe') : V.joint;
      ctx.arc(p[0], p[1], i === frames.length - 1 ? 7 : 5, 0, Math.PI * 2);
      ctx.fill();
      if (i < state.robot.dof) {
        ctx.fillStyle = V.text;
        ctx.font = '11px ui-monospace, monospace';
        ctx.fillText('j' + (i + 1), p[0] + 8, p[1] - 6);
      } else {
        ctx.fillStyle = V.text;
        ctx.font = '11px ui-monospace, monospace';
        ctx.fillText('ee', p[0] + 8, p[1] - 6);
      }
    }

    // target marker
    const tgt = readTarget();
    const tp = P(tgt.t);
    ctx.strokeStyle = V.target;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(tp[0] - 8, tp[1]); ctx.lineTo(tp[0] + 8, tp[1]);
    ctx.moveTo(tp[0], tp[1] - 8); ctx.lineTo(tp[0], tp[1] + 8);
    ctx.stroke();
    return fk;
  }

  // ---------- readouts ----------
  function readTarget() {
    const num = el => { const v = Number(el.value); return Number.isFinite(v) ? v : 0; };
    return {
      R: K.eulerToMat(num(els.tgtRoll), num(els.tgtPitch), num(els.tgtYaw)),
      t: [num(els.tgtX), num(els.tgtY), num(els.tgtZ)]
    };
  }

  function obstacleList() {
    return state.obstacles.map(o => ({ x: o.x, y: o.y, z: o.z, radius: o.radius }));
  }

  function render() {
    clearFail();
    const r = state.robot;
    const fkSide = drawView(els.sideCanvas, [0, 2]);
    const fk = fkSide;
    drawView(els.topCanvas, [0, 1]);
    const ee = K.endPose(r, state.q);
    const rpy = K.matToEuler(ee.R);
    els.statPos.textContent = fmt3(ee.t);
    els.statRpy.textContent = fmt3([rpy.roll, rpy.pitch, rpy.yaw]);
    const man = K.manipulability(r, state.q);
    els.statManip.textContent = fmt(man);
    const svs = K.singularValues(K.jacobian(r, state.q).map(row => row.slice()));
    els.statSigma.textContent = fmt(svs.length ? svs[0] : NaN, 4);
    const sing = K.detectSingularity(r, state.q);
    els.statSing.textContent = sing.singular ? sing.type : 'none';
    const col = K.checkCollisions(r, state.q, obstacleList(), {});
    els.statColl.textContent = col.collided ? String(col.collisions.length) + ' hit' : 'clear';
    // colour coded singularity risk: manipulability + singular values + reach
    const risk = K.singularityRisk(r, state.q, { reach: reachOf(r) });
    state.risk = risk;
    els.statRisk.textContent = risk.level + ' ' + fmt(risk.score, 2);
    els.riskBar.style.width = (Math.max(0, Math.min(1, risk.score)) * 100).toFixed(1) + '%';
    els.riskMeter.setAttribute('aria-valuenow', fmt(Math.max(0, Math.min(1, risk.score)), 3));
    els.riskBar.className = 'risk-bar' + (risk.level === 'safe' ? '' : ' ' + risk.level);
    els.riskPill.textContent = risk.level;
    els.riskPill.className = 'risk-pill ' + risk.level;
    const util = K.limitUtilization(r, state.q);
    const worst = util.indexOf(Math.max.apply(null, util));
    els.statusLine.className = 'status-line' + (sing.singular || col.collided || risk.level === 'warning' || risk.level === 'critical' ? ' warn' : ' ok');
    els.statusLine.textContent =
      (sing.singular ? 'Singular configuration (' + sing.type + '), sigma min ' + fmt(svs[0], 4) + '. ' : 'Pose is regular. ') +
      (risk.level === 'warning' || risk.level === 'critical' ? 'Risk ' + risk.level + ': ' + risk.message.replace(/\.$/, '') + '. ' : '') +
      (col.collided ? 'Obstacle contact on link ' + col.collisions[0].link + '. ' : '') +
      'Highest joint utilisation: j' + (worst + 1) + ' at ' + fmt(util[worst] * 100, 0) + '%.';
    els.sideReadout.textContent = 'frames: ' + fk.frames.map(f => '(' + fmt(f.t[0], 2) + ',' + fmt(f.t[1], 2) + ',' + fmt(f.t[2], 2) + ')').join('  ');
    els.topReadout.textContent = 'reach ' + fmt(reachOf(r), 2) + ' m, dof ' + r.dof;
    drawRiskStrip(state.playT);
    renderJacobian();
  }

  function renderJacobian() {
    const J = K.jacobian(state.robot, state.q);
    els.jacHead.replaceChildren();
    const h0 = document.createElement('th');
    h0.textContent = 'twist';
    els.jacHead.appendChild(h0);
    for (let i = 0; i < state.robot.dof; i++) {
      const th = document.createElement('th');
      th.textContent = 'j' + (i + 1);
      els.jacHead.appendChild(th);
    }
    els.jacBody.replaceChildren();
    const rows = ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'];
    for (let rr = 0; rr < 6; rr++) {
      const tr = document.createElement('tr');
      const td0 = document.createElement('th');
      td0.setAttribute('scope', 'row');
      td0.textContent = rows[rr];
      tr.appendChild(td0);
      for (let c = 0; c < state.robot.dof; c++) {
        const td = document.createElement('td');
        td.textContent = fmt(J[rr][c], 3);
        tr.appendChild(td);
      }
      els.jacBody.appendChild(tr);
    }
  }

  // ---------- actions ----------
  function setRobot(name) {
    state.robotName = name;
    state.robot = K.getRobot(name);
    state.q = startupPose(name, state.robot.dof);
    state.plan = null;
    state.lastIk = null;
    state.lastSeq = null;
    state.playing = false;
    els.playBtn.setAttribute('aria-pressed', 'false');
    els.playBtn.textContent = 'Play';
    buildPresets();
    syncPresetSelect();
    buildSliders();
    refreshUrdf();
    render();
    updateHash();
  }

  function refreshUrdf() {
    try {
      state.urdf = K.exportURDF(state.robot);
      els.urdfOut.value = state.urdf;
      const v = K.validateURDF(state.urdf);
      els.urdfStat.textContent = 'validated: ' + (v.valid ? 'yes' : 'NO') + ', links ' + v.links + ', joints ' + v.joints + ', ' + v.bytes + ' bytes';
    } catch (e) {
      fail('URDF export failed: ' + e.message);
    }
  }

  function download(name, mime, text) {
    const blob = new Blob([text], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = name;
    a.click();
    URL.revokeObjectURL(url);
  }

  function solveIk() {
    try {
      const target = readTarget();
      const solverOptions = {
        maxIter: 400,
        obstacles: obstacleList(),
        obstacleWeight: 2,
        limitMargin: 0
      };
      const direct = K.solveIK(state.robot, state.q, target, solverOptions);
      const result = direct.converged ? direct : K.solveIKMultiStart(state.robot, target, Object.assign({ seeds: 12 }, solverOptions));
      state.lastIk = { target: target, result: result };
      if (result.converged) state.q = result.q.slice();
      render();
      if (result.converged) {
        syncSliders();
        syncPresetSelect();
        els.statusLine.className = 'status-line ok';
        els.statusLine.textContent = 'IK converged in ' + result.iterations + ' iterations, residual ' + fmt(result.error, 6) + '.';
      } else {
        els.statusLine.className = 'status-line warn';
        els.statusLine.textContent = 'IK stalled: residual ' + fmt(result.error, 4) + ' (pos ' + fmt(result.positionError, 4) + ' m, rot ' + fmt(result.rotationError === undefined ? NaN : result.rotationError, 4) + ' rad). Try a nearer target or another seed.';
      }
    } catch (e) {
      fail('IK error: ' + e.message);
    }
  }

  function planPickPlace() {
    try {
      const mode = els.wpSelect.value;
      const home = K.zeros(state.robot.dof);
      const pickPreset = K.getPreset(state.robotName === 'SCARA-4' ? 'scara-pick' : (state.robotName === 'UR5e' ? 'ur5-reach' : 'reach'));
      const placePreset = K.getPreset(state.robotName === 'SCARA-4' ? 'scara-park' : (state.robotName === 'UR5e' ? 'ur5-wrist' : 'folded'));
      const segs = [];
      if (pickPreset) segs.push({ name: 'pick', q: pickPreset.q, duration: 2.2 });
      if (mode === 'home-pick-place' && placePreset) segs.push({ name: 'place', q: placePreset.q, duration: 2.2 });
      const built = K.buildPickPlace(state.robot, segs, { home: home, returnDuration: 2.0 });
      state.plan = built.plan;
      els.scrubSlider.max = String(Math.max(0.01, state.plan.totalTime));
      els.scrubSlider.value = '0';
      els.scrubOut.textContent = '0.00 s';
      state.playT = 0;
      render();
      drawRiskStrip(0);
      els.statusLine.className = 'status-line ok';
      els.statusLine.textContent = 'Planned ' + state.plan.segments.length + ' segments, ' + fmt(state.plan.totalTime, 2) + ' s total.';
    } catch (e) {
      fail('Planning error: ' + e.message);
    }
  }

  function applyPlanTime(t) {
    if (!state.plan) return;
    const s = state.plan.sample(Math.min(Math.max(0, t), state.plan.totalTime));
    state.q = s.q.slice();
    syncSliders();
    syncPresetSelect();
    els.scrubOut.textContent = fmt(t, 2) + ' s';
    render();
    drawRiskStrip(t);
  }

  // ---------- waypoint sequencer ----------
  function renderSeqList() {
    els.seqList.replaceChildren();
    state.seq.wps.forEach((wp, i) => {
      const li = document.createElement('li');
      li.className = 'seq-item';
      const label = document.createElement('span');
      label.className = 'seq-label';
      label.textContent = wp.label + ' (' + fmt(wp.t[0], 2) + ', ' + fmt(wp.t[1], 2) + ', ' + fmt(wp.t[2], 2) + ')' +
        (wp.dwell > 0 ? ' hold ' + fmt(wp.dwell, 1) + 's' : '');
      const actions = document.createElement('span');
      actions.className = 'seq-actions';
      const mkBtn = (text, aria, fn, disabled) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'btn';
        b.textContent = text;
        b.setAttribute('aria-label', aria);
        b.disabled = !!disabled;
        b.addEventListener('click', fn);
        return b;
      };
      actions.appendChild(mkBtn('Up', 'Move ' + wp.label + ' up', () => moveWaypoint(i, -1), i === 0));
      actions.appendChild(mkBtn('Dn', 'Move ' + wp.label + ' down', () => moveWaypoint(i, 1), i === state.seq.wps.length - 1));
      actions.appendChild(mkBtn('Edit', 'Edit ' + wp.label, () => {
        els.seqX.value = fmt(wp.t[0], 3); els.seqY.value = fmt(wp.t[1], 3); els.seqZ.value = fmt(wp.t[2], 3); els.seqDwell.value = fmt(wp.dwell || 0, 1);
        removeWaypoint(i);
      }));
      actions.appendChild(mkBtn('Del', 'Delete ' + wp.label, () => removeWaypoint(i)));
      li.appendChild(label);
      li.appendChild(actions);
      els.seqList.appendChild(li);
    });
  }

  function moveWaypoint(i, dir) {
    const j = i + dir;
    if (j < 0 || j >= state.seq.wps.length) return;
    const w = state.seq.wps.splice(i, 1)[0];
    state.seq.wps.splice(j, 0, w);
    state.seq.dirty = true;
    renderSeqList();
    updateHash();
  }

  function removeWaypoint(i) {
    state.seq.wps.splice(i, 1);
    state.seq.dirty = true;
    renderSeqList();
    updateHash();
  }

  function addWaypoint(t, dwell) {
    if (state.seq.wps.length >= 12) { fail('At most 12 waypoints.'); return; }
    state.seq.wps.push({ t: t.slice(), label: 'W' + (state.seq.wps.length + 1), dwell: Number.isFinite(dwell) ? Math.max(0, Math.min(60, dwell)) : 0 });
    state.seq.dirty = true;
    renderSeqList();
    updateHash();
  }

  // Profile the planned path and paint one colour bar per sample on the
  // risk strip, so singularity risk reads like a timeline heatmap.
  function drawRiskStrip(markerT) {
    const view = fitCanvas(els.riskStrip);
    const ctx = view.ctx;
    const W = view.w, H = view.h;
    if (!ctx) return;
    const V = themeVars();
    ctx.fillStyle = V.grid;
    ctx.fillRect(0, 0, W, H);
    if (!state.plan) return;
    const N = 64;
    const bw = W / N;
    for (let i = 0; i < N; i++) {
      const s = state.plan.sample(state.plan.totalTime * i / N);
      const r = K.singularityRisk(state.robot, s.q, { reach: reachOf(state.robot) });
      ctx.fillStyle = riskColor(V, r.level);
      ctx.fillRect(i * bw, 0, Math.ceil(bw), H);
    }
    if (Number.isFinite(markerT)) {
      ctx.fillStyle = V.text;
      const x = Math.max(0, Math.min(1, markerT / state.plan.totalTime)) * W;
      ctx.fillRect(x - 1, 0, 2, H);
    }
  }

  function planSequence() {
    try {
      if (state.seq.wps.length < 2) { fail('Add at least two waypoints.'); return; }
      const result = K.planWaypointSequence(state.robot, state.seq.wps, {
        mode: els.seqMode.value,
        obstacles: obstacleList(),
        validate: true
      });
      state.lastSeq = result;
      state.plan = result.plan;
      state.seq.dirty = false;
      els.scrubSlider.max = String(Math.max(0.01, state.plan.totalTime));
      els.scrubSlider.value = '0';
      state.playT = 0;
      render();
      drawRiskStrip(0);
      const ikWarn = result.warnings.filter(w => w.kind === 'ik').length;
      const floorWarn = result.warnings.filter(w => w.kind === 'floor').length;
      const colWarn = result.warnings.filter(w => w.kind === 'collision').length;
      const limitWarn = result.warnings.some(w => w.kind === 'joint-limit');
      els.seqStatus.textContent =
        result.plan.segments.length + ' segments over ' + fmt(result.plan.totalTime, 2) + ' s via ' + result.mode + '. ' +
        (result.allSolved ? 'All ' + result.waypoints.length + ' waypoint solves converged. ' :
          ikWarn + ' waypoint solve(s) used best-effort IK. ') +
        (floorWarn ? 'Floor strikes detected (min z ' + fmt(result.floor.minZ, 3) + ' m). ' : 'Floor clear. ') +
        (colWarn ? colWarn + ' obstacle contact(s). ' : '') +
        (limitWarn ? 'Sampled trajectory joint-limit violations detected. ' : 'Sampled trajectory joint positions within limits. ') +
        'Min manipulability ' + fmt(result.minManipulability, 4) + '.';
      els.statusLine.className = 'status-line ' + (ikWarn || floorWarn || colWarn || limitWarn ? 'warn' : 'ok');
      els.statusLine.textContent = els.seqStatus.textContent;
      updateHash();
    } catch (e) {
      fail('Sequencer error: ' + e.message);
    }
  }

  // ---------- exports and self tests ----------
  function bundleMeta() {
    const seq = state.lastSeq;
    return {
      waypoints: state.seq.wps.map(w => w.t),
      labels: state.seq.wps.map(w => w.label),
      dwell: state.seq.wps.map(w => w.dwell),
      solves: seq ? seq.waypoints.map(c => ({ label: c.label, converged: c.converged, positionError: c.positionError })) : null,
      allSolved: seq ? seq.allSolved : null,
      warnings: seq ? seq.warnings : [],
      floor: seq ? seq.floor : null
    };
  }

  function runSelfTestsUI() {
    try {
      const rep = K.runSelfTests(state.robot);
      const lines = ['Self tests on ' + rep.robot + ': ' + rep.passed + '/' + rep.total + ' passed'];
      for (const t of rep.results) {
        lines.push((t.ok ? 'PASS  ' : 'FAIL  ') + t.name + (t.detail ? '  (' + t.detail + ')' : ''));
      }
      els.selfTestOut.textContent = lines.join('\n');
      els.selfTestOut.hidden = false;
      els.statusLine.className = 'status-line ' + (rep.failed ? 'warn' : 'ok');
      els.statusLine.textContent = 'Self tests: ' + rep.passed + '/' + rep.total + ' passed.';
    } catch (e) {
      fail('Self test error: ' + e.message);
    }
  }

  // ---------- 30s judge demo ----------
  // Every stage calls the same functions the controls call and reports what
  // the engine returned. No number in the proof card is stored or expected.
  const JUDGE_BASE_TURN = 0.15;
  const JUDGE_STEP_MS = 3200;
  const JUDGE_SCRUB_MS = 700;
  const JUDGE_SCRUB_STEPS = 4;
  const JUDGE_CELLS = ['judgeOpening', 'judgeZero', 'judgeIk', 'judgePlan', 'judgeRisk', 'judgeSelfTests'];
  let judgeTimers = [];
  let judgeRun = 0;
  let judgeRecord = null;

  function judgeReducedMotion() {
    try { return typeof matchMedia === 'function' && matchMedia('(prefers-reduced-motion: reduce)').matches; }
    catch (e) { return false; }
  }
  function judgeClearTimers() {
    judgeTimers.forEach(id => clearTimeout(id));
    judgeTimers = [];
  }
  function judgeStatus(text) { els.judgeDemoStatus.textContent = text; }
  function judgeCell(id, text) { els[id].textContent = text; }
  function judgeStopPlayback() {
    // The same end state the play loop leaves behind.
    state.playing = false;
    els.playBtn.setAttribute('aria-pressed', 'false');
    els.playBtn.textContent = 'Play';
  }
  function judgeShowPose(q) {
    // The preset menu's own path: set the joint vector, then redraw everything.
    judgeStopPlayback();
    state.q = q.slice(0, state.robot.dof);
    while (state.q.length < state.robot.dof) state.q.push(0);
    state.plan = null;
    syncSliders();
    syncPresetSelect();
    render();
  }
  function judgeRisk(q) {
    return K.singularityRisk(state.robot, q, { reach: reachOf(state.robot) });
  }
  function judgeRiskText(risk) {
    return 'manipulability ' + fmt(risk.manipulability, 4) + ', risk ' + risk.level + ' ' + fmt(risk.score, 2);
  }
  function judgeOpeningQ() { return startupPose(state.robotName, state.robot.dof); }

  function judgeStageOpening() {
    const q = judgeOpeningQ();
    judgeShowPose(q);
    const preset = K.getPreset(STARTUP_PRESET[state.robotName]);
    const sing = K.detectSingularity(state.robot, q);
    const risk = judgeRisk(q);
    const name = preset ? preset.label : 'Opening pose';
    judgeRecord.opening = { singular: sing.singular, level: risk.level };
    judgeCell('judgeOpening', name + ' on ' + state.robotName + ': ' +
      (sing.singular ? 'singular (' + sing.type + ')' : 'regular') + ', ' + judgeRiskText(risk) + '.');
    return 'opening pose ' + name + ', ' + (sing.singular ? 'singular' : 'regular');
  }

  function judgeStageZero() {
    const q = K.zeros(state.robot.dof);
    judgeShowPose(q);
    const sing = K.detectSingularity(state.robot, q);
    const risk = judgeRisk(q);
    const kind = sing.singular ? (sing.type === 'wrist' ? 'Wrist singularity' : 'Boundary singularity') : 'Not flagged singular';
    judgeRecord.zero = { singular: sing.singular, level: risk.level };
    judgeCell('judgeZero', 'Zero pose: ' + kind + ', ' + judgeRiskText(risk) + '.');
    return 'zero pose, ' + kind.toLowerCase();
  }

  function judgeStageIk() {
    const seed = judgeOpeningQ();
    judgeShowPose(seed);
    // A target one small turn of the base joint away from a known pose. Its
    // joint vector stays inside the limits, so the target is reachable.
    const link = state.robot.links[0];
    const turn = seed[0] + JUDGE_BASE_TURN <= link.hi ? JUDGE_BASE_TURN : -JUDGE_BASE_TURN;
    const near = seed.slice();
    near[0] = Math.max(link.lo, Math.min(link.hi, near[0] + turn));
    const pose = K.endPose(state.robot, near);
    const rpy = K.matToEuler(pose.R);
    els.tgtX.value = fmt(pose.t[0], 6); els.tgtY.value = fmt(pose.t[1], 6); els.tgtZ.value = fmt(pose.t[2], 6);
    els.tgtRoll.value = fmt(rpy.roll, 6); els.tgtPitch.value = fmt(rpy.pitch, 6); els.tgtYaw.value = fmt(rpy.yaw, 6);
    state.lastIk = null;
    solveIk();
    const ik = state.lastIk ? state.lastIk.result : null;
    const moved = K.norm(K.vecSub(pose.t, K.endPose(state.robot, seed).t));
    const converged = !!(ik && ik.converged);
    judgeRecord.ik = { converged: converged };
    judgeCell('judgeIk', converged
      ? 'Converged in ' + ik.iterations + ' iterations, residual ' + fmt(ik.error, 6) +
        ', to a target ' + fmt(moved, 3) + ' m from the opening pose.'
      : 'Did not converge to a target ' + fmt(moved, 3) + ' m away: ' +
        (els.errorStatus.hidden ? els.statusLine.textContent : els.errorStatus.textContent));
    return 'inverse kinematics, ' + (converged ? 'converged in ' + ik.iterations + ' iterations' : 'not converged');
  }

  function judgeProfilePath(plan) {
    // The same risk call the risk strip paints, sampled along the whole path.
    const samples = plan.sampleRange(64);
    let peak = null, critical = 0, firstCritical = null, lastCritical = null;
    for (const s of samples) {
      const r = judgeRisk(s.q);
      if (!peak || r.score > peak.score) peak = { score: r.score, level: r.level, t: s.t };
      if (r.level === 'critical') {
        critical += 1;
        if (firstCritical === null) firstCritical = s.t;
        lastCritical = s.t;
      }
    }
    return { samples: samples.length, peak: peak, critical: critical, firstCritical: firstCritical, lastCritical: lastCritical };
  }

  function judgeStagePlan() {
    els.wpSelect.value = 'home-pick-place';
    planPickPlace();
    const plan = state.plan;
    if (!plan || !els.errorStatus.hidden) {
      throw new Error(els.errorStatus.hidden ? 'the planner returned no path' : els.errorStatus.textContent);
    }
    let landing = 0;
    for (const seg of plan.segments) {
      const end = plan.sample(seg.t1).q;
      landing = Math.max(landing, Math.max.apply(null, end.map((v, i) => Math.abs(v - seg.to[i]))));
    }
    const profile = judgeProfilePath(plan);
    judgeRecord.plan = {
      segments: plan.segments.length, landing: landing, profile: profile,
      stopAt: plan.segments.length > 1 ? plan.segments[plan.segments.length - 2].t1 : plan.totalTime
    };
    judgeCell('judgePlan', plan.segments.length + ' segments over ' + fmt(plan.totalTime, 2) +
      ' s, ending on every waypoint to within ' + landing.toExponential(1) + '.');
    judgeCell('judgeRisk', 'Peak risk ' + profile.peak.level + ' ' + fmt(profile.peak.score, 2) + ' at ' +
      fmt(profile.peak.t, 2) + ' s. ' + (profile.critical
        ? profile.critical + ' of ' + profile.samples + ' samples read critical, first at ' + fmt(profile.firstCritical, 2) +
          ' s and last at ' + fmt(profile.lastCritical, 2) + ' s.'
        : 'No sample reads critical.'));
    return 'quintic path planned, ' + plan.segments.length + ' segments';
  }

  function judgeStageScrub(k) {
    const rec = judgeRecord;
    if (!state.plan || !rec.plan) throw new Error('the planned path is no longer loaded');
    // Stop on the last waypoint before the return leg, which is the home pose.
    const t = rec.plan.stopAt * k / JUDGE_SCRUB_STEPS;
    applyPlanTime(t);
    const risk = judgeRisk(state.q);
    if (k === JUDGE_SCRUB_STEPS) {
      judgeCell('judgeRisk', els.judgeRisk.textContent + ' The scrub stops at ' + fmt(t, 2) + ' s, where risk reads ' +
        risk.level + ' ' + fmt(risk.score, 2) + '.');
    }
    return 'scrubbing the path, ' + fmt(t, 2) + ' s of ' + fmt(state.plan.totalTime, 2) + ' s, risk ' + risk.level + ' ' + fmt(risk.score, 2);
  }

  function judgeStageSelfTests() {
    const rep = K.runSelfTests(state.robot);
    judgeRecord.selfTests = { passed: rep.passed, total: rep.total, failed: rep.failed };
    judgeCell('judgeSelfTests', rep.passed + ' of ' + rep.total + ' passed on ' + rep.robot + '.' +
      (rep.failed ? ' Failed: ' + rep.results.filter(t => !t.ok).map(t => t.name).join('; ') + '.' : ''));
    return 'self-tests, ' + rep.passed + ' of ' + rep.total + ' passed';
  }

  function judgeScript() {
    const steps = [
      { ms: JUDGE_STEP_MS, run: judgeStageOpening },
      { ms: JUDGE_STEP_MS, run: judgeStageZero },
      { ms: JUDGE_STEP_MS, run: judgeStageIk },
      { ms: 1400, run: judgeStagePlan }
    ];
    for (let k = 1; k <= JUDGE_SCRUB_STEPS; k += 1) steps.push({ ms: JUDGE_SCRUB_MS, run: () => judgeStageScrub(k) });
    steps.push({ ms: 0, run: judgeStageSelfTests });
    return steps;
  }

  function judgeChecks() {
    const r = judgeRecord;
    return [
      ['the opening pose is not singular', !!r.opening && r.opening.singular === false],
      ['the zero pose is flagged singular and reads critical', !!r.zero && r.zero.singular === true && r.zero.level === 'critical'],
      ['inverse kinematics converges', !!r.ik && r.ik.converged === true],
      ['the planned path lands on every waypoint', !!r.plan && r.plan.landing < 1e-9],
      ['the risk peak is located along the path', !!r.plan && !!r.plan.profile && Number.isFinite(r.plan.profile.peak.score)],
      ['the in-page self-tests pass', !!r.selfTests && r.selfTests.total > 0 && r.selfTests.failed === 0]
    ];
  }

  function judgeAbort(reason) {
    if (!judgeRecord || !judgeRecord.running) return;
    judgeRun += 1;
    judgeClearTimers();
    judgeRecord.running = false;
    els.judgeDemoBtn.textContent = 'Run 30s Judge Demo';
    judgeStatus(reason + ' The card keeps the steps that completed.');
  }

  function judgeFail(index, err) {
    judgeRun += 1;
    judgeClearTimers();
    if (judgeRecord) judgeRecord.running = false;
    els.judgeDemoBtn.textContent = 'Run 30s Judge Demo';
    const reason = 'Demo stopped at step ' + (index + 1) + ': ' + (err && err.message ? err.message : err);
    els.judgeVerdict.textContent = 'REVIEW: ' + reason + '.';
    els.judgeVerdict.className = 'judge-verdict review';
    judgeStatus(reason + ' The card keeps the steps that completed.');
  }

  function judgeFinish(run) {
    const rec = judgeRecord;
    if (!rec || run !== judgeRun) return;
    const checks = judgeChecks();
    const missed = checks.filter(c => !c[1]).map(c => c[0]);
    const pass = checks.length - missed.length;
    judgeRun += 1;
    judgeClearTimers();
    rec.running = false;
    els.judgeVerdict.textContent = (missed.length ? 'REVIEW' : 'PASS') + ' ' + pass + ' of ' + checks.length +
      ' computed checks on ' + state.robotName + '.' + (missed.length ? ' Not met: ' + missed.join('; ') + '.' : '');
    els.judgeVerdict.className = 'judge-verdict ' + (missed.length ? 'review' : 'pass');
    els.judgeDemoBtn.textContent = 'Run 30s Judge Demo';
    updateHash();
    judgeStatus('Proof complete: ' + pass + ' of ' + checks.length + ' checks passed. The path stays loaded for Play or the scrubber.');
  }

  function judgeAdvance(run, pace) {
    const rec = judgeRecord;
    while (rec && run === judgeRun && rec.next < rec.steps.length) {
      const index = rec.next;
      const step = rec.steps[index];
      rec.next += 1;
      let note;
      try { note = step.run(); }
      catch (e) { judgeFail(index, e); return; }
      judgeStatus('Step ' + (index + 1) + ' of ' + rec.steps.length + ': ' + note + '.');
      if (pace) {
        judgeTimers.push(setTimeout(() => judgeAdvance(run, true), step.ms));
        return;
      }
    }
    judgeFinish(run);
  }

  function runJudgeDemo() {
    if (judgeRecord && judgeRecord.running) {
      // A second press skips the remaining pauses and completes the proof.
      judgeClearTimers();
      judgeAdvance(judgeRun, false);
      return;
    }
    judgeRun += 1;
    const run = judgeRun;
    judgeClearTimers();
    judgeRecord = { running: true, next: 0, steps: judgeScript(), opening: null, zero: null, ik: null, plan: null, selfTests: null };
    JUDGE_CELLS.forEach(id => { judgeCell(id, 'Waiting for this step.'); });
    els.judgeVerdict.textContent = 'Measuring: no verdict yet.';
    els.judgeVerdict.className = 'judge-verdict';
    els.judgeDemoCard.hidden = false;
    els.judgeDemoBtn.textContent = 'Skip to the full proof';
    judgeStatus('Running: every step uses the same engine calls as the controls.');
    judgeAdvance(run, !judgeReducedMotion());
  }

  // ---------- wiring ----------
  els.judgeDemoBtn.addEventListener('click', runJudgeDemo);
  els.robotSelect.addEventListener('change', () => {
    judgeAbort('Demo stopped: the robot was changed by hand.');
    setRobot(els.robotSelect.value);
  });
  els.presetSelect.addEventListener('change', () => {
    const p = K.getPreset(els.presetSelect.value);
    if (p && p.robot === state.robotName) {
      state.q = p.q.slice(0, state.robot.dof);
      while (state.q.length < state.robot.dof) state.q.push(0);
      syncSliders();
      state.plan = null;
      render();
    }
    els.presetNote.textContent = p && p.id !== 'custom' ? 'Preset ' + p.label + ' applied to ' + state.robotName + '.' : 'Sliders drive the joint vector directly.';
    updateHash();
  });
  els.homeBtn.addEventListener('click', () => { state.q = K.zeros(state.robot.dof); state.plan = null; syncSliders(); syncPresetSelect(); render(); updateHash(); });
  els.randBtn.addEventListener('click', () => {
    state.q = state.robot.links.map(l => l.lo + Math.random() * (l.hi - l.lo));
    state.plan = null;
    syncSliders();
    syncPresetSelect();
    render();
    updateHash();
  });
  els.solveIkBtn.addEventListener('click', solveIk);
  els.targetFromPoseBtn.addEventListener('click', () => {
    const ee = K.endPose(state.robot, state.q);
    const rpy = K.matToEuler(ee.R);
    els.tgtX.value = fmt(ee.t[0], 6); els.tgtY.value = fmt(ee.t[1], 6); els.tgtZ.value = fmt(ee.t[2], 6);
    els.tgtRoll.value = fmt(rpy.roll, 6); els.tgtPitch.value = fmt(rpy.pitch, 6); els.tgtYaw.value = fmt(rpy.yaw, 6);
    render();
  });
  els.obsAddBtn.addEventListener('click', () => {
    const num = el => { const v = Number(el.value); return Number.isFinite(v) ? v : 0; };
    const radius = Math.max(0.01, num(els.obsR));
    if (state.obstacles.length >= 6) { fail('At most 6 obstacles.'); return; }
    state.obstacles.push({ x: num(els.obsX), y: num(els.obsY), z: num(els.obsZ), radius: radius });
    els.obsList.textContent = state.obstacles.map((o, i) => '#' + (i + 1) + ' (' + fmt(o.x, 2) + ',' + fmt(o.y, 2) + ',' + fmt(o.z, 2) + ') r=' + fmt(o.radius, 2)).join('  ');
    render();
  });
  els.obsClearBtn.addEventListener('click', () => { state.obstacles = []; els.obsList.textContent = ''; render(); });
  els.planBtn.addEventListener('click', planPickPlace);
  els.playBtn.addEventListener('click', () => {
    if (!state.plan) { fail('Plan a trajectory first.'); return; }
    state.playing = !state.playing;
    els.playBtn.setAttribute('aria-pressed', String(state.playing));
    els.playBtn.textContent = state.playing ? 'Pause' : 'Play';
    if (state.playing) tick();
  });
  let lastTick = null;
  function tick(ts) {
    if (!state.playing || !state.plan) { lastTick = null; return; }
    applyPlanTime(state.playT);
    const dt = typeof ts === 'number' && lastTick !== null ? (ts - lastTick) / 1000 : 1 / 60;
    lastTick = typeof ts === 'number' ? ts : null;
    state.playT += Math.min(Math.max(dt, 0), 0.1);
    if (state.playT > state.plan.totalTime) {
      state.playing = false;
      els.playBtn.setAttribute('aria-pressed', 'false');
      els.playBtn.textContent = 'Play';
      return;
    }
    requestAnimationFrame(tick);
  }
  els.scrubSlider.addEventListener('input', () => {
    state.playT = Number(els.scrubSlider.value);
    applyPlanTime(state.playT);
  });
  els.exportUrdfBtn.addEventListener('click', refreshUrdf);
  els.dlUrdfBtn.addEventListener('click', () => download('kinechain-' + state.robotName.toLowerCase() + '.urdf', 'application/xml', state.urdf));
  els.dlJsonBtn.addEventListener('click', () => {
    const payload = {
      robot: state.robotName, q: state.q, endPose: K.endPose(state.robot, state.q),
      obstacles: state.obstacles, ik: state.lastIk, planTime: state.plan ? state.plan.totalTime : null
    };
    download('kinechain-run.json', 'application/json', JSON.stringify(payload, null, 2));
  });
  els.dlCsvBtn.addEventListener('click', () => {
    if (!state.plan) { fail('Plan a trajectory first.'); return; }
    const n = state.robot.dof;
    const head = ['t'].concat(Array.from({ length: n }, (_, i) => 'q' + (i + 1)), Array.from({ length: n }, (_, i) => 'dq' + (i + 1)));
    const lines = [head.join(',')];
    for (const s of state.plan.sampleRange(120)) {
      lines.push([fmt(s.t, 4)].concat(s.q.map(v => fmt(v, 5)), s.dq.map(v => fmt(v, 5))).join(','));
    }
    download('kinechain-trajectory.csv', 'text/csv', lines.join('\n') + '\n');
  });
  // ---------- waypoint sequencer ----------
  const seqNum = el => { const v = Number(el.value); return Number.isFinite(v) ? v : 0; };
  els.seqAddBtn.addEventListener('click', () => {
    addWaypoint([seqNum(els.seqX), seqNum(els.seqY), seqNum(els.seqZ)], seqNum(els.seqDwell));
  });
  els.seqAddCurBtn.addEventListener('click', () => {
    addWaypoint(K.endPose(state.robot, state.q).t);
  });
  els.seqClearBtn.addEventListener('click', () => {
    state.seq.wps = [];
    state.lastSeq = null;
    els.seqStatus.textContent = '';
    renderSeqList();
    updateHash();
  });
  els.seqPlanBtn.addEventListener('click', planSequence);
  els.seqMode.addEventListener('change', () => {
    els.seqStatus.textContent = 'Interpolator set to ' + els.seqMode.value + '. Re-plan to apply.';
    updateHash();
  });
  els.dlWpJsonBtn.addEventListener('click', () => {
    if (!state.plan) { fail('Plan a trajectory first.'); return; }
    try {
      const bundle = K.exportBundle(state.robot, state.plan, bundleMeta());
      download('kinechain-waypoints.json', 'application/json', bundle.json);
      els.checksumOut.textContent = 'sha-256 payload ' + bundle.checksums.payload.slice(0, 32) + '... csv ' + bundle.checksums.csv.slice(0, 16) + '... gcode ' + bundle.checksums.gcode.slice(0, 16) + '...';
    } catch (e) { fail('Bundle export failed: ' + e.message); }
  });
  els.dlGcodeBtn.addEventListener('click', () => {
    if (!state.plan) { fail('Plan a trajectory first.'); return; }
    try {
      const g = K.gcodeSnapshot(state.robot, state.plan);
      download('kinechain-toolpath.gcode', 'text/plain', g);
      els.checksumOut.textContent = 'sha-256 gcode ' + K.sha256Hex(g).slice(0, 32) + '...';
    } catch (e) { fail('G-code export failed: ' + e.message); }
  });
  els.selfTestBtn.addEventListener('click', runSelfTestsUI);
  els.themeToggle.addEventListener('click', () => {
    const dark = document.documentElement.getAttribute('data-theme') !== 'light';
    const next = dark ? 'light' : 'dark';
    document.documentElement.setAttribute('data-theme', next);
    els.themeToggle.setAttribute('aria-pressed', String(next === 'dark'));
    els.themeToggle.textContent = next === 'dark' ? 'Light theme' : 'Dark theme';
    try { localStorage.setItem('kinechain-theme', next); } catch (e) { /* storage may be blocked */ }
    render();
  });
  els.helpToggle.addEventListener('click', () => {
    const open = els.helpPanel.hidden;
    els.helpPanel.hidden = !open;
    els.helpToggle.setAttribute('aria-expanded', String(open));
  });

  if (window.addEventListener) {
    window.addEventListener('resize', () => render());
    window.addEventListener('beforeprint', () => render());
    window.addEventListener('afterprint', () => render());
  }

  // ---------- boot ----------
  function boot() {
    try {
      let saved = 'dark';
      try { saved = localStorage.getItem('kinechain-theme') || 'dark'; } catch (e) { saved = 'dark'; }
      document.documentElement.setAttribute('data-theme', saved);
      els.themeToggle.setAttribute('aria-pressed', String(saved === 'dark'));
      els.themeToggle.textContent = saved === 'dark' ? 'Light theme' : 'Dark theme';
      // Read the hash before setRobot runs: its own updateHash call would
      // overwrite a bookmarked state with the defaults.
      let hashState = null;
      try { hashState = typeof location !== 'undefined' && location && location.hash ? K.parseHashState(location.hash) : null; } catch (e) { hashState = null; }
      setRobot(state.robotName);
      if (hashState) {
        if (hashState.robot && hashState.robot !== state.robotName) {
          els.robotSelect.value = hashState.robot;
          setRobot(hashState.robot);
        }
        if (hashState.q && hashState.q.length === state.robot.dof) {
          state.q = hashState.q.map((v, i) => Math.max(state.robot.links[i].lo, Math.min(state.robot.links[i].hi, v)));
          syncSliders();
        }
        if (hashState.waypoints && hashState.waypoints.length) {
          state.seq.wps = hashState.waypoints.map((t, i) => ({ t: t.slice(0, 3), label: 'W' + (i + 1), dwell: hashState.dwells ? hashState.dwells[i] || 0 : 0 }));
          renderSeqList();
        }
        if (hashState.mode && els.seqMode) els.seqMode.value = hashState.mode;
        syncPresetSelect();
        render();
        // setRobot wrote the default state into the address bar. Write the
        // restored state back, so a reload or a copied link keeps the bookmark.
        updateHash();
      }
      els.engineBadge.textContent = 'engine ready, ' + Object.keys(K.ROBOTS).length + ' robots';
      els.footNote.textContent = 'KineChain engine ' + (K.VERSION || 'local') + ', ' + K.PRESETS.length + ' presets';
    } catch (e) {
      fail('Boot failed: ' + e.message);
      els.engineBadge.textContent = 'engine error';
    }
  }
  boot();
})();
