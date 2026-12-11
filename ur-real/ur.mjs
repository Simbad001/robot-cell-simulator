// Minimal clients for a Universal Robots controller (real robot or URSim):
//   Dashboard server (port 29999)  - power on, brake release, status, stop
//   Secondary client  (port 30002) - send a URScript program to run
//   RTDE              (port 30004) - live data out of the robot, signals into it
// No dependencies: Node's net module only.
import net from 'node:net';
import { execSync } from 'node:child_process';

// URSim runs in Docker inside WSL. Windows does not always forward localhost to WSL,
// so use the WSL machine's own address (it changes after a reboot).
export function defaultHost() {
  try { const ip = execSync('wsl -d Ubuntu-24.04 hostname -I', { encoding: 'utf8', timeout: 15000, stdio: ['ignore', 'pipe', 'ignore'] }).trim().split(/\s+/)[0]; if (/^\d+\.\d+\.\d+\.\d+$/.test(ip)) return ip; } catch { }
  return '127.0.0.1';
}

const once = (sock, ev) => new Promise((res, rej) => { sock.once(ev, res); sock.once('error', rej); });

// ---------- Dashboard: line-based text protocol ----------
export class Dashboard {
  constructor(host, port = 29999) { this.host = host; this.port = port; this.buf = ''; this.waiters = []; }
  async connect() {
    this.s = net.connect(this.port, this.host);
    await once(this.s, 'connect');
    this.s.setEncoding('utf8');
    this.s.on('data', d => {
      this.buf += d; let i;
      while ((i = this.buf.indexOf('\n')) >= 0) { const line = this.buf.slice(0, i).trim(); this.buf = this.buf.slice(i + 1); const w = this.waiters.shift(); if (w) w(line); }
    });
    this.welcome = await new Promise(r => this.waiters.push(r));
    return this.welcome;
  }
  cmd(c) { return new Promise(r => { this.waiters.push(r); this.s.write(c + '\n'); }); }
  close() { this.s?.end(); }
}

// ---------- Secondary client: send a script, the controller runs it ----------
export async function sendScript(host, script, port = 30002) {
  const s = net.connect(port, host);
  await once(s, 'connect');
  s.on('data', () => { }); // the port also streams robot state; ignore it here
  await new Promise(r => s.write(script.endsWith('\n') ? script : script + '\n', r));
  await new Promise(r => setTimeout(r, 200));
  s.end();
}

// ---------- RTDE (protocol version 2) ----------
const T = { VERSION: 86, URCONTROL: 118, TEXT: 77, DATA: 85, OUT_SETUP: 79, IN_SETUP: 73, START: 83, PAUSE: 80 };
const SIZE = { BOOL: 1, UINT8: 1, UINT32: 4, UINT64: 8, INT32: 4, DOUBLE: 8, VECTOR3D: 24, VECTOR6D: 48, VECTOR6INT32: 24, VECTOR6UINT32: 24 };
const read = (b, o, t) => {
  switch (t) {
    case 'BOOL': case 'UINT8': return b.readUInt8(o);
    case 'UINT32': return b.readUInt32BE(o);
    case 'UINT64': return Number(b.readBigUInt64BE(o));
    case 'INT32': return b.readInt32BE(o);
    case 'DOUBLE': return b.readDoubleBE(o);
    case 'VECTOR3D': return [0, 1, 2].map(i => b.readDoubleBE(o + 8 * i));
    case 'VECTOR6D': return [0, 1, 2, 3, 4, 5].map(i => b.readDoubleBE(o + 8 * i));
    case 'VECTOR6INT32': return [0, 1, 2, 3, 4, 5].map(i => b.readInt32BE(o + 4 * i));
    case 'VECTOR6UINT32': return [0, 1, 2, 3, 4, 5].map(i => b.readUInt32BE(o + 4 * i));
  }
  throw new Error('RTDE type ' + t);
};
const write = (t, v) => {
  const b = Buffer.alloc(SIZE[t]);
  if (t === 'BOOL' || t === 'UINT8') b.writeUInt8(v ? (t === 'BOOL' ? 1 : v) : 0);
  else if (t === 'UINT32') b.writeUInt32BE(v); else if (t === 'INT32') b.writeInt32BE(v); else if (t === 'DOUBLE') b.writeDoubleBE(v);
  else throw new Error('RTDE input type ' + t);
  return b;
};

export class RTDE {
  constructor(host, port = 30004) { this.host = host; this.port = port; this.buf = Buffer.alloc(0); this.waiters = {}; this.onData = null; this.onText = null; }
  async connect() {
    this.s = net.connect(this.port, this.host);
    await once(this.s, 'connect');
    this.s.setNoDelay(true);
    this.s.on('data', d => this._recv(d));
    this.s.on('close', () => this.onClose?.());
    this.s.on('error', e => this.onClose?.(e));
  }
  _recv(d) {
    this.buf = Buffer.concat([this.buf, d]);
    while (this.buf.length >= 3) {
      const n = this.buf.readUInt16BE(0); if (this.buf.length < n) break;
      const type = this.buf.readUInt8(2), p = this.buf.subarray(3, n); this.buf = this.buf.subarray(n);
      if (type === T.DATA && this.out && p.readUInt8(0) === this.out.id) this.onData?.(this._parse(p));
      else if (type === T.TEXT) this.onText?.(p.toString('latin1'));
      else { const w = this.waiters[type]; if (w) { delete this.waiters[type]; w(p); } }
    }
  }
  _req(type, payload = Buffer.alloc(0)) {
    const h = Buffer.alloc(3); h.writeUInt16BE(3 + payload.length); h.writeUInt8(type, 2);
    return new Promise((res, rej) => { this.waiters[type] = res; this.s.write(Buffer.concat([h, payload])); setTimeout(() => rej(new Error('RTDE timeout on request ' + type)), 3000); });
  }
  _send(type, payload) { const h = Buffer.alloc(3); h.writeUInt16BE(3 + payload.length); h.writeUInt8(type, 2); this.s.write(Buffer.concat([h, payload])); }
  async version() {
    const v = Buffer.alloc(2); v.writeUInt16BE(2);
    if (!(await this._req(T.VERSION, v)).readUInt8(0)) throw new Error('RTDE protocol 2 not accepted');
    const u = await this._req(T.URCONTROL);
    return [0, 4, 8, 12].map(o => u.readUInt32BE(o)).join('.');
  }
  // outputs: robot -> PC, sent at `hz`
  async setupOutputs(names, hz = 25) {
    const f = Buffer.alloc(8); f.writeDoubleBE(hz);
    const r = await this._req(T.OUT_SETUP, Buffer.concat([f, Buffer.from(names.join(','))]));
    const types = r.subarray(1).toString().split(',');
    const bad = names.filter((n, i) => types[i] === 'NOT_FOUND'); if (bad.length) throw new Error('RTDE outputs not found: ' + bad.join(', '));
    this.out = { id: r.readUInt8(0), names, types };
  }
  // inputs: PC -> robot (registers the robot program reads)
  async setupInputs(names) {
    const r = await this._req(T.IN_SETUP, Buffer.from(names.join(',')));
    const types = r.subarray(1).toString().split(',');
    const bad = names.filter((n, i) => types[i] === 'IN_USE' || types[i] === 'NOT_FOUND'); if (bad.length) throw new Error('RTDE inputs unavailable: ' + bad.join(', '));
    this.inp = { id: r.readUInt8(0), names, types, vals: Object.fromEntries(names.map((n, i) => [n, 0])) };
  }
  async start() { if (!(await this._req(T.START)).readUInt8(0)) throw new Error('RTDE start refused'); }
  _parse(p) {
    const o = {}; let off = 1;
    this.out.names.forEach((n, i) => { const t = this.out.types[i]; o[n] = read(p, off, t); off += SIZE[t]; });
    return o;
  }
  // set one or more inputs; the full input recipe is sent every time
  set(vals) {
    Object.assign(this.inp.vals, vals);
    const parts = [Buffer.from([this.inp.id]), ...this.inp.names.map((n, i) => write(this.inp.types[i], this.inp.vals[n]))];
    this._send(T.DATA, Buffer.concat(parts));
  }
  close() { this.s?.end(); }
}
