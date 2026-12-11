// Live view: serves the 3D simulator page on http://localhost:8765 and streams the real
// controller's state to it (Server-Sent Events on /live). The page then mirrors the robot.
import http from 'node:http';
import fs from 'node:fs';

const FILES = { '/': 'index.html', '/index.html': 'index.html', '/kin.js': 'kin.js', '/cell.js': 'cell.js' };
const TYPES = { html: 'text/html; charset=utf-8', js: 'text/javascript; charset=utf-8' };

export function startLive(port = 8765, onLog = console.log) {
  const clients = new Set();
  let last = null;
  const server = http.createServer((req, res) => {
    const path = req.url.split('?')[0];
    if (path === '/live') {
      res.writeHead(200, { 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache', Connection: 'keep-alive' });
      res.write('retry: 2000\n\n');
      if (last) res.write(`data: ${last}\n\n`);
      clients.add(res); req.on('close', () => clients.delete(res));
      return;
    }
    const f = FILES[path];
    if (!f) { res.writeHead(404); res.end('not found'); return; }
    fs.readFile(new URL('../' + f, import.meta.url), (err, buf) => {
      if (err) { res.writeHead(500); res.end(); return; }
      res.writeHead(200, { 'Content-Type': TYPES[f.split('.').pop()], 'Cache-Control': 'no-store' }); res.end(buf);
    });
  });
  server.on('error', e => onLog(`live view not started: ${e.code === 'EADDRINUSE' ? `port ${port} is in use` : e.message}`));
  server.listen(port, '127.0.0.1', () => onLog(`live 3D view: http://localhost:${port}/`));
  return {
    push(obj) { last = JSON.stringify(obj); for (const c of clients) c.write(`data: ${last}\n\n`); },
    close() { for (const c of clients) c.end(); server.close(); }
  };
}
