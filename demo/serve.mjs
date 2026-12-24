// SPDX-License-Identifier: GPL-3.0-or-later
// Serves the demo page on this computer only. Usage: node serve.mjs [--no-open]
import http from 'node:http';
import { readFile } from 'node:fs/promises';
import { spawn } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

// The browser remembers the USB permission per address, so the port stays fixed.
const PORT = 8137, HOME = `http://localhost:${PORT}/`;
const root = path.join(path.dirname(fileURLToPath(import.meta.url)), 'web');
const types = {
  '.html': 'text/html; charset=utf-8', '.css': 'text/css', '.js': 'text/javascript',
  '.svg': 'image/svg+xml', '.glb': 'model/gltf-binary', '.woff2': 'font/woff2',
};

function open() {
  if (process.argv.includes('--no-open')) return;
  if (process.platform === 'win32') spawn('cmd', ['/c', 'start', '', 'msedge', HOME], { stdio: 'ignore' });
  else console.log('Open it in Chrome or Edge.');
}

http.createServer(async (req, res) => {
  try {
    const p = decodeURIComponent(new URL(req.url, HOME).pathname);
    const file = path.join(root, p === '/' ? 'index.html' : p);
    if (!file.startsWith(root + path.sep)) throw new Error('outside');
    const body = await readFile(file);
    res.writeHead(200, {
      'Content-Type': types[path.extname(file)] ?? 'application/octet-stream',
      'Content-Length': body.length, 'Cache-Control': 'no-cache',
    });
    res.end(body);
  } catch {
    res.writeHead(404).end('Not found');
  }
}).on('error', (e) => {
  if (e.code !== 'EADDRINUSE') throw e;
  console.log(`Already running: ${HOME}`);
  open();
}).listen(PORT, 'localhost', () => {
  console.log(`Hyperion demo: ${HOME}  (close this window to stop it)`);
  open();
});
