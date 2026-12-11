// Check our kinematic model against the real UR controller:
// power on, move to a few joint poses, compare the controller's TCP pose with our forward kinematics.
import { Dashboard, RTDE, sendScript, defaultHost } from './ur.mjs';
import { createRequire } from 'node:module';
const require = createRequire(import.meta.url);
const K = require('../kin.js');
const HOST = (process.argv[2] && !process.argv[2].startsWith('-')) ? process.argv[2] : defaultHost();
const sleep = ms => new Promise(r => setTimeout(r, ms));
const D = Math.PI / 180;

export async function powerUp(dash, log = console.log) {
  const mode = async () => (await dash.cmd('robotmode')).replace('Robotmode: ', '');
  await dash.cmd('close popup');
  // a protective stop (e.g. the RTDE watchdog fired because the last controller died) must be
  // cleared first; the controller only allows that 5 s after the stop
  const safety = (await dash.cmd('safetystatus')).replace('Safetystatus: ', '');
  if (safety === 'PROTECTIVE_STOP') {
    log('safety: protective stop from the last run, unlocking');
    let res = '';
    for (let i = 0; i < 8 && !/releasing/i.test(res); i++) { res = await dash.cmd('unlock protective stop'); if (!/releasing/i.test(res)) await sleep(1000); }
    log(res); await dash.cmd('close safety popup'); await sleep(500);
  } else if (safety !== 'NORMAL') throw new Error('safety status ' + safety + ': clear it on the PolyScope screen first');
  let m = await mode(); log('robot mode:', m);
  for (let i = 0; i < 60 && ['NO_CONTROLLER', 'DISCONNECTED', 'BOOTING', 'CONFIRM_SAFETY'].includes(m); i++) { await sleep(1000); m = await mode(); }
  if (m === 'POWER_OFF') { log(await dash.cmd('power on')); for (let i = 0; i < 30 && (m = await mode()) !== 'IDLE'; i++) await sleep(500); }
  if (m === 'IDLE') { log(await dash.cmd('brake release')); for (let i = 0; i < 30 && (m = await mode()) !== 'RUNNING'; i++) await sleep(500); }
  log('robot mode:', m);
  if (m !== 'RUNNING') throw new Error('robot did not reach RUNNING');
}

if (import.meta.url === `file:///${process.argv[1].replace(/\\/g, '/')}` || process.argv[1].endsWith('probe.mjs')) {
  const dash = new Dashboard(HOST); console.log(await dash.connect());
  await powerUp(dash);
  const r = new RTDE(HOST); await r.connect(); console.log('controller', await r.version());
  await r.setupOutputs(['actual_q', 'actual_TCP_pose', 'runtime_state'], 10);
  let last; r.onData = d => last = d; await r.start();
  const poses = [[0, -90, 90, -90, -90, 0], [158, -109, 132, -113, -90, 158], [30, -60, 80, -110, -70, 40]].map(v => v.map(x => x * D));
  for (const q of poses) {
    await sendScript(HOST, `def probe():\n  set_tcp(p[0,0,0,0,0,0])\n  movej([${q.join(',')}], a=2, v=2)\nend\n`);
    await sleep(500); for (let i = 0; i < 100 && last.runtime_state !== 1; i++) await sleep(100);
    await sleep(300);
    const ours = K.pos(K.fk(last.actual_q)[6]), Rm = K.rot(K.fk(last.actual_q)[6]), theirs = last.actual_TCP_pose;
    const R2 = K.rv2m(theirs.slice(3));
    console.log('q°   ', last.actual_q.map(v => (v / D).toFixed(2)).join(', '));
    console.log(' ours (DH frame)  ', ours.map(v => (v * 1000).toFixed(2)).join(', '), ' mm');
    console.log(' controller       ', theirs.slice(0, 3).map(v => (v * 1000).toFixed(2)).join(', '), ' mm');
    console.log(' ours z-axis', [Rm[2], Rm[5], Rm[8]].map(v => v.toFixed(3)).join(','), ' controller z-axis', [R2[2], R2[5], R2[8]].map(v => v.toFixed(3)).join(','));
  }
  r.close(); dash.close(); process.exit(0);
}
