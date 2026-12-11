// Cell controller for the UR5e palletizing cell - the job a PLC does in a real cell.
//  1. powers the robot on and releases the brakes (dashboard server)
//  2. uploads palletize.script and starts it
//  3. plays conveyor, photo-eye and vacuum switch over RTDE, logs every box,
//     checks how exactly each box was put down, swaps the pallet when it is full
//
//   node cell-controller.mjs [--host <robot IP, default: the WSL address>] [--pallets 0] [--feed 2.5]
//   --pallets N   stop after N full pallets (0 = run until Ctrl+C)
//   --feed S      seconds the conveyor needs to bring the next box
//   --fault vacuum  test: the vacuum switch never confirms on box 3 (robot must stop with an error)
//   --no-live     don't serve the live 3D view on http://localhost:8765
import fs from 'node:fs';
import { createRequire } from 'node:module';
import { Dashboard, RTDE, sendScript, defaultHost } from './ur.mjs';
import { powerUp } from './probe.mjs';
import { build, BASE_FLIP } from './gen-script.mjs';
import { startLive } from './live.mjs';
const require = createRequire(import.meta.url);
const K = require('../kin.js'), Cell = require('../cell.js');

const arg = (k, d) => { const i = process.argv.indexOf('--' + k); return i > 0 ? process.argv[i + 1] : d; };
const HOST = arg('host', null) || defaultHost(), PALLETS = +arg('pallets', 0), FEED = +arg('feed', 2.5), FAULT = arg('fault', '');
const sleep = ms => new Promise(r => setTimeout(r, ms));
const t0 = Date.now(), ts = () => ((Date.now() - t0) / 1000).toFixed(1).padStart(6) + ' s';
const log = (...a) => console.log(ts(), ...a);
const live = process.argv.includes('--no-live') ? null : startLive(8765, (...a) => log(...a));
let liveN = 0, lastCyc = null;

// expected slot positions (controller base frame, mm) to check placing accuracy
const S = Cell.defaults();
const slotPos = n => {
  const P = Cell.poseOf(S, 'Place', n, 0);
  return [BASE_FLIP * P.p[0] * 1000, BASE_FLIP * P.p[1] * 1000, P.p[2] * 1000];
};
const N = Cell.patCount(S.pat);

const csvPath = new URL('./cycle-log.csv', import.meta.url);
fs.writeFileSync(csvPath, 'time_s,pallet,box,event,x_mm,y_mm,z_mm,error_mm,box_cycle_s\n');
const csv = (...v) => fs.appendFileSync(csvPath, v.join(',') + '\n');

const SAFETY = { 1: 'normal', 2: 'reduced', 3: 'PROTECTIVE STOP', 4: 'recovery', 5: 'SAFEGUARD STOP', 6: 'SYSTEM E-STOP', 7: 'ROBOT E-STOP', 8: 'VIOLATION', 9: 'FAULT' };

const dash = new Dashboard(HOST);
log((await dash.connect()).trim());
await powerUp(dash, (...a) => log(...a));
await dash.cmd('stop');

const r = new RTDE(HOST);
await r.connect();
log('RTDE connected, controller software', await r.version());
await r.setupOutputs(['timestamp', 'actual_q', 'actual_TCP_pose', 'actual_digital_output_bits', 'runtime_state', 'safety_mode',
  'output_bit_register_64', 'output_bit_register_65', 'output_int_register_24'], 50);
await r.setupInputs(['input_bit_register_64', 'input_bit_register_65', 'input_bit_register_66']);
r.onText = m => log('controller message:', m.replace(/[^\x20-\x7e]/g, ' ').trim());
await r.start();
r.set({ input_bit_register_64: 0, input_bit_register_65: 0, input_bit_register_66: 0 });


const script = build(S);
fs.writeFileSync(new URL('./palletize.script', import.meta.url), script);
await sendScript(HOST, script);
log(`palletize.script uploaded (${script.split('\n').length} lines), ${N} boxes per pallet, conveyor feed ${FEED} s`);

// ---- cell state ----
let prev = {}, nextPartAt = Date.now() + 1000, partReady = false, vacTimer = null, swapTimer = null;
let pallet = 1, boxStart = null, placed = 0, errs = [], cycles = [], palletStart = Date.now(), finished = false, started = false, armed = false;

const stopAll = async (why, code = 0) => {
  if (finished) return; finished = true;
  log(why);
  await dash.cmd('stop').catch(() => { });
  r.set({ input_bit_register_64: 0, input_bit_register_65: 0, input_bit_register_66: 0 });
  if (errs.length) {
    const mx = Math.max(...errs), mean = errs.reduce((a, b) => a + b, 0) / errs.length;
    log(`summary: ${placed} boxes placed, placing error mean ${mean.toFixed(3)} mm, worst ${mx.toFixed(3)} mm`);
  }
  if (cycles.length) log(`summary: box cycle mean ${(cycles.reduce((a, b) => a + b, 0) / cycles.length).toFixed(2)} s (${(3600 / (cycles.reduce((a, b) => a + b, 0) / cycles.length)).toFixed(0)} boxes per hour)`);
  log('log written to cycle-log.csv');
  live?.push({ ended: why });
  r.close(); dash.close(); setTimeout(() => { live?.close(); process.exit(code); }, 300);
};
process.on('SIGINT', () => stopAll('Ctrl+C: robot stopped'));

// link supervision both ways: the robot program runs an RTDE watchdog on our inputs (keep-alive
// 10x per second); we stop the robot if its data stops for 1.5 s
let lastData = Date.now();
r.onClose = () => stopAll('RTDE link to the robot closed', 4);
const keepAlive = setInterval(() => {
  if (finished) return clearInterval(keepAlive);
  if (Date.now() - lastData > 1500) return stopAll('no data from the robot for 1.5 s: link lost, robot stopped', 4);
  r.set({});
}, 100);

r.onData = d => {
  if (finished) return;
  lastData = Date.now();
  const now = Date.now(), vac = (d.actual_digital_output_bits & 1) === 1, box = d.output_int_register_24;
  const pos = d.actual_TCP_pose.slice(0, 3).map(v => v * 1000);

  if (d.safety_mode !== 1 && d.safety_mode !== prev.safety_mode) return stopAll(`safety: ${SAFETY[d.safety_mode] || d.safety_mode}`, 2);
  if (d.runtime_state === 2) started = true;
  if (started && d.runtime_state === 1 && prev.runtime_state !== 1) return stopAll('program stopped on the robot (see the PolyScope screen)', 3);
  // Outputs keep their last value when a program stops, so a "pallet full" left over from the
  // previous run would look like a new one. Act on edges only once the new program has reset them.
  if (!armed) { armed = started && !d.output_bit_register_64 && !d.output_bit_register_65; prev = { ...d, vac }; if (!armed) return; }

  // conveyor + photo-eye
  if (!partReady && now >= nextPartAt) { partReady = true; r.set({ input_bit_register_64: 1 }); }
  // robot says part taken -> photo-eye clears, next box is on its way
  if (d.output_bit_register_64 && !prev.output_bit_register_64) {
    partReady = false; nextPartAt = now + FEED * 1000; r.set({ input_bit_register_64: 0 });
    log(`box ${box}: picked`);
  }
  // vacuum switch follows the valve after 120 ms
  if (vac !== prev.vac) {
    clearTimeout(vacTimer);
    const broken = FAULT === 'vacuum' && box === 3 && vac;
    if (broken) log('box 3: test fault - vacuum switch stays off');
    else vacTimer = setTimeout(() => r.set({ input_bit_register_65: vac ? 1 : 0 }), vac ? 120 : 30);
    if (!vac && prev.vac !== undefined) { // released: how exactly did the box go down?
      const e = slotPos(box - 1), err = Math.hypot(pos[0] - e[0], pos[1] - e[1], pos[2] - e[2]);
      const cyc = boxStart ? (now - boxStart) / 1000 : null; boxStart = now; if (cyc && placed) { cycles.push(cyc); lastCyc = cyc; }
      placed++; errs.push(err);
      log(`box ${box}: placed in slot ${box} at ${pos.map(v => v.toFixed(1)).join(', ')} mm, ${err.toFixed(3)} mm from target${cyc && placed > 1 ? `, ${cyc.toFixed(2)} s since last box` : ''}`);
      csv(((now - t0) / 1000).toFixed(2), pallet, box, 'placed', ...pos.map(v => v.toFixed(2)), err.toFixed(4), cyc && placed > 1 ? cyc.toFixed(3) : '');
    }
  }
  // pallet full -> swap after 3 s, as an operator or a pallet conveyor would
  if (d.output_bit_register_65 && !prev.output_bit_register_65) {
    log(`pallet ${pallet} full: ${N} boxes in ${((now - palletStart) / 1000).toFixed(1)} s`);
    csv(((now - t0) / 1000).toFixed(2), pallet, '', 'pallet_full', '', '', '', '', ((now - palletStart) / 1000).toFixed(2));
    if (PALLETS && pallet >= PALLETS) return stopAll(`${PALLETS} pallet(s) done`);
    swapTimer = setTimeout(() => { r.set({ input_bit_register_66: 1 }); log('empty pallet in place'); }, 3000);
  }
  if (!d.output_bit_register_65 && prev.output_bit_register_65) { r.set({ input_bit_register_66: 0 }); pallet++; palletStart = now; }

  if (live && (liveN++ % 2 === 0)) live.push({ q: d.actual_q, vac, box, full: d.output_bit_register_65, rs: d.runtime_state, sm: d.safety_mode, placed, pallet, cyc: lastCyc, ready: partReady });
  prev = { ...d, vac };
};
