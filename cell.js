// Cell logic: layout, targets, program planning and code generation. No DOM.
const Cell = ((K) => {
  const D2R = Math.PI / 180;
  // cell layout in robot base frame (metres, z up)
  const L = {
    floor: -0.7,
    conv: { y: -0.45, x0: 0.32, x1: 1.65, w: 0.3, top: -0.25, speed: 0.22 },
    stopX: 0.40,                 // box centre x when it rests at the end stop
    pal: { x: 0.05, y: 0.55, s: 0.42, top: -0.40 },
    box: { s: 0.16, h: 0.12 }
  };
  const RDOWN = K.rot(K.fk([0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, -Math.PI / 2, 0])[7]); // tool pointing down

  const mkTarget = (p, R = RDOWN) => {
    const r = K.ik(K.make(R, p), K.seedFor(p));
    return { p: p.slice(), rv: K.m2rv(R), q: r.q };
  };
  const defaults = () => ({
    targets: {
      Home: mkTarget([0.35, 0.0, 0.15]),
      Pick: mkTarget([L.stopX, L.conv.y, L.conv.top + L.box.h]),
      Place: mkTarget([L.pal.x - 0.09, L.pal.y - 0.09, L.pal.top + L.box.h])
    },
    pat: { nx: 2, ny: 2, nz: 2, dx: 180, dy: 180, dz: 120 },
    prog: [
      { op: 'movej', t: 'Home', dz: 0, v: 100 },
      { op: 'vac', on: false },
      { op: 'loop', c: 8 },
      { op: 'movej', t: 'Pick', dz: 120, v: 100 },
      { op: 'waitdi' },
      { op: 'movel', t: 'Pick', dz: 0, v: 300 },
      { op: 'vac', on: true },
      { op: 'delay', s: 0.2 },
      { op: 'movel', t: 'Pick', dz: 150, v: 600 },
      { op: 'movej', t: 'Place', dz: 150, v: 100 },
      { op: 'movel', t: 'Place', dz: 0, v: 300 },
      { op: 'vac', on: false },
      { op: 'delay', s: 0.2 },
      { op: 'movel', t: 'Place', dz: 150, v: 600 },
      { op: 'endloop' },
      { op: 'movej', t: 'Home', dz: 0, v: 100 }
    ]
  });

  const patCount = pat => pat.nx * pat.ny * pat.nz;
  const patOff = (pat, n) => { // metres, n 0-based
    const i = n % pat.nx, j = Math.floor(n / pat.nx) % pat.ny, k = Math.floor(n / (pat.nx * pat.ny)) % pat.nz;
    return [i * pat.dx / 1000, j * pat.dy / 1000, k * pat.dz / 1000];
  };
  const isPat = name => name === 'Place';
  // world pose of a target (+pattern slot n, +dz mm above)
  const poseOf = (S, name, n, dz) => {
    const t = S.targets[name]; if (!t) return null;
    const o = isPat(name) ? patOff(S.pat, n) : [0, 0, 0];
    const p = [t.p[0] + o[0], t.p[1] + o[1], t.p[2] + o[2] + (dz || 0) / 1000];
    return { p, R: K.rv2m(t.rv), seed: t.q };
  };

  const WMAX = Math.PI;      // rad/s at 100 %
  const ease = s => 0.5 - 0.5 * Math.cos(Math.PI * s);
  // plan a MoveJ or MoveL from joints q0. Returns {ok, qs, dur, msg, minM}
  const plan = (S, ins, q0, n, ov = 1) => {
    const P = poseOf(S, ins.t, n, ins.dz);
    if (!P) return { ok: false, msg: `Target ${ins.t} is not taught` };
    const Tt = K.make(P.R, P.p);
    if (ins.op === 'movej') {
      // seed from the target's taught joints so the arm keeps one configuration
      let r = K.ik(Tt, P.seed);
      if (!r.ok) r = K.ik(Tt, q0);
      if (!r.ok) return { ok: false, msg: `${ins.t}: ${r.why || 'no solution'} (MoveJ)` };
      const dq = Math.max(...r.q.map((v, i) => Math.abs(v - q0[i])));
      const dur = Math.max(0.2, 1.5 * dq / (WMAX * (ins.v / 100) * ov));
      return { ok: true, qs: [q0.slice(), r.q], dur, minM: K.manip(r.q) };
    }
    // MoveL: straight line, orientation slerp, IK sampled along the path
    const F0 = K.fk(q0)[7], p0 = K.pos(F0), qa = K.m2q(K.rot(F0)), qb = K.m2q(P.R);
    const dist = Math.hypot(P.p[0] - p0[0], P.p[1] - p0[1], P.p[2] - p0[2]);
    const dot = Math.min(1, Math.abs(qa.reduce((s, v, i) => s + v * qb[i], 0))), ang = 2 * Math.acos(dot);
    const N = Math.max(2, Math.ceil(dist / 0.004), Math.ceil(ang / 0.03));
    const qs = [q0.slice()]; let q = q0.slice(), minM = K.manip(q0);
    for (let k = 1; k <= N; k++) {
      const s = k / N, p = p0.map((v, i) => v + s * (P.p[i] - v));
      const r = K.ik(K.make(K.q2m(K.slerp(qa, qb, s)), p), q, 60);
      const jump = Math.max(...r.q.map((v, i) => Math.abs(v - q[i])));
      if (!r.ok) return { ok: false, msg: `MoveL to ${ins.t} stops at ${Math.round(s * 100)} %: ${r.why || 'out of reach'}` };
      if (jump > 0.2) return { ok: false, msg: `MoveL to ${ins.t} stops at ${Math.round(s * 100)} %: wrist would flip (singularity)` };
      q = r.q; qs.push(q); minM = Math.min(minM, K.manip(q));
      if (minM < 0.002) return { ok: false, msg: `MoveL to ${ins.t} runs into a singularity at ${Math.round(s * 100)} %` };
    }
    const dur = Math.max(0.2, 1.5 * Math.max(dist / ((ins.v / 1000) * ov), ang / (WMAX * 0.5 * ov)));
    return { ok: true, qs, dur, minM };
  };
  // joint vector at time fraction u of a planned move
  const sample = (m, u) => {
    const s = ease(Math.min(1, u)) * (m.qs.length - 1), i = Math.min(m.qs.length - 2, Math.floor(s)), f = s - i;
    return m.qs[i].map((v, j) => v + f * (m.qs[i + 1][j] - v));
  };

  const label = (S, ins) => {
    switch (ins.op) {
      case 'movej': return [`MoveJ`, `${ins.t}${isPat(ins.t) ? '[n]' : ''}${ins.dz ? ` +${ins.dz} mm` : ''}`, `${ins.v} %`];
      case 'movel': return [`MoveL`, `${ins.t}${isPat(ins.t) ? '[n]' : ''}${ins.dz ? ` +${ins.dz} mm` : ''}`, `${ins.v} mm/s`];
      case 'vac': return ['Vacuum', ins.on ? 'on (pick)' : 'off (release)', 'DO 0'];
      case 'delay': return ['Wait', `${ins.s} s`, ''];
      case 'waitdi': return ['Wait for part', 'photo-eye', 'DI 0'];
      case 'loop': return ['Loop', `${ins.c} times, n = 1…${ins.c}`, ''];
      case 'endloop': return ['End loop', '', ''];
    }
    return [ins.op, '', ''];
  };

  // ---------- code generation ----------
  const f = (v, d = 1) => (Math.abs(v) < 5e-7 ? 0 : v).toFixed(d);
  const speedData = mm => [100, 150, 200, 300, 400, 500, 600, 800, 1000, 1500, 2000].reduce((b, v) => Math.abs(v - mm) < Math.abs(b - mm) ? v : b);
  const used = S => Object.keys(S.targets).filter(n => S.prog.some(i => i.t === n));
  const loopCount = S => (S.prog.find(i => i.op === 'loop') || {}).c || 0;
  const offs = (S, n) => Array.from({ length: n }, (_, i) => patOff(S.pat, i));

  const ur = S => {
    const T = used(S), lc = loopCount(S), o = offs(S, Math.max(lc, 1)), out = [];
    out.push('# URScript - generated by the robot cell simulator', '# Check TCP, payload, I/O numbers and speeds before running on a real robot.', 'def palletize():', '  set_tcp(p[0, 0, ' + f(K.TOOL, 3) + ', 0, 0, 0])');
    T.forEach(n => { const t = S.targets[n]; out.push(`  p${n} = p[${t.p.map(v => f(v, 4)).join(', ')}, ${t.rv.map(v => f(v, 4)).join(', ')}]`); });
    if (lc) ['x', 'y', 'z'].forEach((a, k) => out.push(`  d${a} = [${o.map(v => f(v[k], 3)).join(', ')}]`));
    let ind = '  ';
    const tp = i => {
      const pat = isPat(i.t) && lc, dz = f((i.dz || 0) / 1000, 3);
      if (pat) return `pose_add(p${i.t}, p[dx[n], dy[n], dz[n] + ${dz}, 0, 0, 0])`;
      return i.dz ? `pose_add(p${i.t}, p[0, 0, ${dz}, 0, 0, 0])` : `p${i.t}`;
    };
    S.prog.forEach(i => {
      if (i.op === 'movej') out.push(`${ind}movej(${tp(i)}, a=1.4, v=${f(Math.PI * i.v / 100, 2)})`);
      else if (i.op === 'movel') out.push(`${ind}movel(${tp(i)}, a=1.2, v=${f(i.v / 1000, 3)})`);
      else if (i.op === 'vac') out.push(`${ind}set_digital_out(0, ${i.on ? 'True' : 'False'})`);
      else if (i.op === 'delay') out.push(`${ind}sleep(${i.s})`);
      else if (i.op === 'waitdi') out.push(`${ind}while not get_digital_in(0):`, `${ind}  sync()`, `${ind}end`);
      else if (i.op === 'loop') { out.push(`${ind}n = 0`, `${ind}while n < ${i.c}:`); ind += '  '; }
      else if (i.op === 'endloop') { out.push(`${ind}n = n + 1`); ind = ind.slice(2); out.push(`${ind}end`); }
    });
    out.push('end', 'palletize()');
    return out.join('\n');
  };

  const krl = S => {
    const T = used(S), lc = loopCount(S), o = offs(S, Math.max(lc, 1)), d = [], s = [];
    d.push('; ---------- PALLETIZE.DAT ----------', 'DEFDAT PALLETIZE');
    T.forEach(n => {
      const t = S.targets[n], abc = K.m2abc(K.rv2m(t.rv)).map(v => v / D2R);
      d.push(`  DECL POS x${n}={X ${f(t.p[0] * 1000)},Y ${f(t.p[1] * 1000)},Z ${f(t.p[2] * 1000)},A ${f(abc[0])},B ${f(abc[1])},C ${f(abc[2])}}`);
    });
    if (lc) ['X', 'Y', 'Z'].forEach((a, k) => { d.push(`  DECL REAL D${a}[${lc}]`); o.forEach((v, i) => d.push(`  D${a}[${i + 1}]=${f(v[k] * 1000)}`)); });
    d.push('ENDDAT');
    s.push('; ---------- PALLETIZE.SRC ----------', '; Generated by the robot cell simulator. Set $TOOL/$BASE, I/O numbers and', '; Status/Turn of each point on the real robot before running in T1.', 'DEF PALLETIZE()', '  DECL POS xT', '  DECL INT n', '  BAS(#INITMOV,0)');
    let ind = '  ';
    const tp = i => {
      const pat = isPat(i.t) && lc;
      if (!pat && !i.dz) return `x${i.t}`;
      s.push(`${ind}xT=x${i.t}`);
      if (pat) s.push(`${ind}xT.X=xT.X+DX[n]`, `${ind}xT.Y=xT.Y+DY[n]`);
      const z = pat ? `DZ[n]${i.dz ? '+' + f(i.dz) : ''}` : f(i.dz);
      s.push(`${ind}xT.Z=xT.Z+${z}`);
      return 'xT';
    };
    S.prog.forEach(i => {
      if (i.op === 'movej') { s.push(`${ind}BAS(#VEL_PTP,${i.v})`); const t = tp(i); s.push(`${ind}PTP ${t}`); }
      else if (i.op === 'movel') { s.push(`${ind}$VEL.CP=${f(i.v / 1000, 3)}`); const t = tp(i); s.push(`${ind}LIN ${t}`); }
      else if (i.op === 'vac') s.push(`${ind}$OUT[1]=${i.on ? 'TRUE' : 'FALSE'}`);
      else if (i.op === 'delay') s.push(`${ind}WAIT SEC ${i.s}`);
      else if (i.op === 'waitdi') s.push(`${ind}WAIT FOR $IN[1]`);
      else if (i.op === 'loop') { s.push(`${ind}FOR n=1 TO ${i.c}`); ind += '  '; }
      else if (i.op === 'endloop') { ind = ind.slice(2); s.push(`${ind}ENDFOR`); }
    });
    s.push('END');
    return d.concat([''], s).join('\n');
  };

  const rapid = S => {
    const T = used(S), lc = loopCount(S), o = offs(S, Math.max(lc, 1)), out = [];
    out.push('MODULE Palletize', '  ! Generated by the robot cell simulator. confdata [0,0,0,0] and the tool load', '  ! are placeholders: modify the positions on the real robot before running.',
      `  PERS tooldata tVac:=[TRUE,[[0,0,${f(K.TOOL * 1000, 0)}],[1,0,0,0]],[2,[0,0,60],[1,0,0,0],0,0,0]];`);
    T.forEach(n => { const t = S.targets[n], q = K.m2q(K.rv2m(t.rv)); out.push(`  CONST robtarget p${n}:=[[${t.p.map(v => f(v * 1000)).join(',')}],[${q.map(v => f(v, 5)).join(',')}],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];`); });
    if (lc) ['x', 'y', 'z'].forEach((a, k) => out.push(`  CONST num d${a}{${lc}}:=[${o.map(v => f(v[k] * 1000, 0)).join(',')}];`));
    out.push('  PROC main()');
    let ind = '    ';
    const tp = i => {
      const pat = isPat(i.t) && lc;
      if (pat) return `Offs(p${i.t},dx{i},dy{i},dz{i}${i.dz ? '+' + f(i.dz, 0) : ''})`;
      return i.dz ? `Offs(p${i.t},0,0,${f(i.dz, 0)})` : `p${i.t}`;
    };
    S.prog.forEach(i => {
      const zone = i.dz ? (i.op === 'movej' ? 'z50' : 'z10') : 'fine';
      if (i.op === 'movej') out.push(`${ind}MoveJ ${tp(i)}, v${speedData(20 * i.v)}, ${zone}, tVac;`);
      else if (i.op === 'movel') out.push(`${ind}MoveL ${tp(i)}, v${speedData(i.v)}, ${zone}, tVac;`);
      else if (i.op === 'vac') out.push(`${ind}SetDO doVac, ${i.on ? 1 : 0};`);
      else if (i.op === 'delay') out.push(`${ind}WaitTime ${i.s};`);
      else if (i.op === 'waitdi') out.push(`${ind}WaitDI diPart, 1;`);
      else if (i.op === 'loop') { out.push(`${ind}FOR i FROM 1 TO ${i.c} DO`); ind += '  '; }
      else if (i.op === 'endloop') { ind = ind.slice(2); out.push(`${ind}ENDFOR`); }
    });
    out.push('  ENDPROC', 'ENDMODULE');
    return out.join('\n');
  };

  // structural checks before running
  const check = S => {
    let depth = 0;
    for (const [k, i] of S.prog.entries()) {
      if (i.op === 'loop') { if (depth) return `Line ${k + 1}: loops cannot be nested here`; depth++; }
      if (i.op === 'endloop') { if (!depth) return `Line ${k + 1}: End loop without Loop`; depth--; }
      if ((i.op === 'movej' || i.op === 'movel') && !S.targets[i.t]) return `Line ${k + 1}: target ${i.t} is not taught`;
    }
    return depth ? 'A Loop has no End loop' : '';
  };

  return { L, RDOWN, defaults, mkTarget, patCount, patOff, isPat, poseOf, plan, sample, label, ur, krl, rapid, check };
})(typeof K !== 'undefined' ? K : require('./kin.js'));
if (typeof module !== 'undefined') module.exports = Cell;
