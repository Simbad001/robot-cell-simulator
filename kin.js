// Kinematics core for a 6-axis arm (standard DH). Pure functions, no DOM.
// Matrices are 4x4 row-major arrays of 16 numbers; rotations 3x3 arrays of 9.
const K = (() => {
  const PI = Math.PI;
  // UR5e-class published DH parameters (metres, radians)
  const DH = {
    d: [0.1625, 0, 0, 0.1333, 0.0997, 0.0996],
    a: [0, -0.425, -0.3922, 0, 0, 0],
    al: [PI / 2, 0, 0, PI / 2, -PI / 2, 0]
  };
  const TOOL = 0.16; // vacuum gripper length along flange z (m)
  const LIM = 2 * PI;

  const mul = (A, B) => {
    const C = new Array(16).fill(0);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) {
      let s = 0; for (let k = 0; k < 4; k++) s += A[i * 4 + k] * B[k * 4 + j]; C[i * 4 + j] = s;
    }
    return C;
  };
  const dhA = (th, d, a, al) => {
    const ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(al), sa = Math.sin(al);
    return [ct, -st * ca, st * sa, a * ct, st, ct * ca, -ct * sa, a * st, 0, sa, ca, d, 0, 0, 0, 1];
  };
  const I4 = () => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const toolT = () => { const T = I4(); T[11] = TOOL; return T; };

  // frames[0]=base, frames[i]=after joint i, frames[7]=TCP
  const fk = q => {
    const F = [I4()]; let T = I4();
    for (let i = 0; i < 6; i++) { T = mul(T, dhA(q[i], DH.d[i], DH.a[i], DH.al[i])); F.push(T); }
    F.push(mul(T, toolT()));
    return F;
  };
  const pos = T => [T[3], T[7], T[11]];
  const rot = T => [T[0], T[1], T[2], T[4], T[5], T[6], T[8], T[9], T[10]];
  const make = (R, p) => [R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1];

  const m3 = (A, B) => { const C = []; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C.push(A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j]); return C; };
  const tr3 = A => [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

  // rotation vector <-> matrix
  const rv2m = v => {
    const th = Math.hypot(v[0], v[1], v[2]);
    if (th < 1e-12) return [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const [x, y, z] = v.map(c => c / th), c = Math.cos(th), s = Math.sin(th), C = 1 - c;
    return [c + x * x * C, x * y * C - z * s, x * z * C + y * s, y * x * C + z * s, c + y * y * C, y * z * C - x * s, z * x * C - y * s, z * y * C + x * s, c + z * z * C];
  };
  const m2rv = R => {
    const c = Math.max(-1, Math.min(1, (R[0] + R[4] + R[8] - 1) / 2)), th = Math.acos(c);
    if (th < 1e-9) return [0, 0, 0];
    if (PI - th < 1e-6) { // 180 deg: axis from diagonal
      const x = Math.sqrt(Math.max(0, (R[0] + 1) / 2)), y = Math.sqrt(Math.max(0, (R[4] + 1) / 2)), z = Math.sqrt(Math.max(0, (R[8] + 1) / 2));
      let ax = [x, R[1] >= 0 ? y : -y, R[2] >= 0 ? z : -z];
      if (x < 1e-6) ax = [0, y, R[5] >= 0 ? z : -z];
      return ax.map(a => a * th);
    }
    const k = th / (2 * Math.sin(th));
    return [(R[7] - R[5]) * k, (R[2] - R[6]) * k, (R[3] - R[1]) * k];
  };
  // matrix -> quaternion [w,x,y,z]
  const m2q = R => {
    const t = R[0] + R[4] + R[8]; let w, x, y, z;
    if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s / 4; x = (R[7] - R[5]) / s; y = (R[2] - R[6]) / s; z = (R[3] - R[1]) / s; }
    else if (R[0] > R[4] && R[0] > R[8]) { const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2; w = (R[7] - R[5]) / s; x = s / 4; y = (R[1] + R[3]) / s; z = (R[2] + R[6]) / s; }
    else if (R[4] > R[8]) { const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2; w = (R[2] - R[6]) / s; x = (R[1] + R[3]) / s; y = s / 4; z = (R[5] + R[7]) / s; }
    else { const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2; w = (R[3] - R[1]) / s; x = (R[2] + R[6]) / s; y = (R[5] + R[7]) / s; z = s / 4; }
    if (w < -1e-9 || (Math.abs(w) <= 1e-9 && (x < -1e-9 || (Math.abs(x) <= 1e-9 && y < 0)))) { w = -w; x = -x; y = -y; z = -z; }
    return [w, x, y, z];
  };
  const q2m = ([w, x, y, z]) => [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
  const slerp = (a, b, t) => {
    let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if (d < 0) { b = b.map(v => -v); d = -d; }
    if (d > 0.9995) { const r = a.map((v, i) => v + t * (b[i] - v)); const n = Math.hypot(...r); return r.map(v => v / n); }
    const th = Math.acos(d), s = Math.sin(th), wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
    return a.map((v, i) => wa * v + wb * b[i]);
  };
  // KUKA A,B,C (R = Rz(A) Ry(B) Rx(C)), radians
  const m2abc = R => {
    const B = Math.atan2(-R[6], Math.hypot(R[0], R[3]));
    if (Math.abs(Math.cos(B)) < 1e-9) return [Math.atan2(-R[1], R[4]), B, 0];
    return [Math.atan2(R[3], R[0]), B, Math.atan2(R[7], R[8])];
  };

  // geometric Jacobian at the TCP (6x6, rows vx vy vz wx wy wz)
  const jac = q => {
    const F = fk(q), pe = pos(F[7]), J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let i = 0; i < 6; i++) {
      const T = F[i], z = [T[2], T[6], T[10]], o = pos(T);
      const v = cross(z, [pe[0] - o[0], pe[1] - o[1], pe[2] - o[2]]);
      for (let r = 0; r < 3; r++) { J[r][i] = v[r]; J[r + 3][i] = z[r]; }
    }
    return J;
  };
  // solve A x = b (Gaussian elimination, partial pivot); returns {x, det}
  const solve = (A, b) => {
    const n = A.length, M = A.map((r, i) => [...r, b ? b[i] : 0]); let det = 1;
    for (let c = 0; c < n; c++) {
      let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      if (Math.abs(M[p][c]) < 1e-14) return { x: null, det: 0 };
      if (p !== c) { [M[p], M[c]] = [M[c], M[p]]; det = -det; }
      det *= M[c][c];
      for (let r = c + 1; r < n; r++) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
    }
    const x = new Array(n).fill(0);
    for (let r = n - 1; r >= 0; r--) { let s = M[r][n]; for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k]; x[r] = s / M[r][r]; }
    return { x, det };
  };
  const JJt = J => J.map(ri => J.map(rj => ri.reduce((s, v, k) => s + v * rj[k], 0)));
  // Yoshikawa manipulability sqrt(det(J J^T)) of the full 6x6 Jacobian: ~0 at any singularity (wrist, elbow, shoulder)
  const manip = q => Math.sqrt(Math.max(0, solve(JJt(jac(q))).det));
  // start guess that keeps the elbow-up, tool-down family: base turned toward the point
  const seedFor = p => { const a = Math.atan2(p[1], p[0]) + PI; return [a, -PI / 2, PI / 2, -PI / 2, -PI / 2, a]; }; // a in 0..2pi: no wrap between cell stations

  // pose error: target T relative to current
  const err = (Tc, Tt) => {
    const pc = pos(Tc), pt = pos(Tt), Re = m3(rot(Tt), tr3(rot(Tc)));
    return [pt[0] - pc[0], pt[1] - pc[1], pt[2] - pc[2], ...m2rv(Re)];
  };
  // damped least squares IK, seeded by q0
  const ik = (Tt, q0, iters = 200) => {
    let q = q0.slice();
    for (let it = 0; it < iters; it++) {
      const e = err(fk(q)[7], Tt), ep = Math.hypot(e[0], e[1], e[2]), eo = Math.hypot(e[3], e[4], e[5]);
      if (ep < 1e-5 && eo < 1e-4) return { q, ok: true, it };
      const sc = Math.min(1, 0.1 / Math.max(ep, 1e-9), 0.3 / Math.max(eo, 1e-9)); // limit step size
      const es = e.map(v => v * sc);
      const J = jac(q), lam = 0.02, A = JJt(J);
      for (let i = 0; i < 6; i++) A[i][i] += lam * lam;
      const y = solve(A, es).x; if (!y) return { q, ok: false };
      for (let i = 0; i < 6; i++) { let dq = 0; for (let r = 0; r < 6; r++) dq += J[r][i] * y[r]; q[i] += dq; }
      if (q.some(v => Math.abs(v) > LIM)) return { q, ok: false, why: 'joint limit' };
    }
    return { q, ok: false, why: 'out of reach' };
  };

  return { DH, TOOL, PI, fk, pos, rot, make, mul, m3, tr3, rv2m, m2rv, m2q, q2m, slerp, m2abc, jac, manip, ik, err, seedFor };
})();
if (typeof module !== 'undefined') module.exports = K;
