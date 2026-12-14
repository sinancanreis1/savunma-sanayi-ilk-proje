import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const projectRoot = path.resolve(__dirname, '..');
const publicDir = path.resolve(__dirname, 'public');
const publicPrefix = publicDir.endsWith(path.sep) ? publicDir : publicDir + path.sep;

const PORT = Number(process.env.PORT || 8090);
const MAX_BODY_BYTES = 4096;
const MAX_SSE_CLIENTS = 16;
const ENGINE_EXE = path.join(projectRoot, 'build', process.platform === 'win32' ? 'vetronics_engine.exe' : 'vetronics_engine');

if (!fs.existsSync(ENGINE_EXE)) {
  console.error(`[ERROR] Vetronics engine binary not found at: ${ENGINE_EXE}`);
  process.exit(1);
}

const ALLOWED_HOSTS = new Set([`127.0.0.1:${PORT}`, `localhost:${PORT}`]);
const ALLOWED_ORIGINS = new Set([`http://127.0.0.1:${PORT}`, `http://localhost:${PORT}`]);

const STATIC_FILES = new Map([
  ['/', 'index.html'],
  ['/index.html', 'index.html'],
  ['/style.css', 'style.css'],
  ['/app.js', 'app.js']
]);

// Strict allowlist for Vetronics C11/C++20 bridge commands
const CMD_PATTERNS = [
  /^(PAUSE|RESUME|RESET)$/,
  /^(THROTTLE|BRAKE) \d{1,3}(\.\d+)?$/,
  /^GRADE -?\d{1,2}(\.\d+)?$/,
  /^FAULT (COOLING|OIL|TCU_CAN|ALT|FIRE) [01]$/,
  /^UDS ([0-9A-Fa-f]{2})( [0-9A-Fa-f]{2}){0,31}$/
];

function isCommandAllowed(cmd) {
  if (typeof cmd !== 'string' || cmd.length === 0 || cmd.length > 128) return false;
  return CMD_PATTERNS.some((re) => re.test(cmd));
}

function securityHeaders(extra = {}) {
  return {
    'X-Content-Type-Options': 'nosniff',
    'X-Frame-Options': 'DENY',
    'Referrer-Policy': 'no-referrer',
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'",
    ...extra
  };
}

let engineProc = null;
let latestFrame = null;
let firstFrameLogged = false;
const sseClients = new Set();

function startEngine() {
  engineProc = spawn(ENGINE_EXE, ['--bridge'], {
    cwd: projectRoot,
    stdio: ['pipe', 'pipe', 'pipe']
  });

  engineProc.on('error', (err) => {
    console.error(`[ENGINE SPAWN ERROR] ${err.message}`);
  });

  let buffer = '';
  engineProc.stdout.on('data', (chunk) => {
    buffer += chunk.toString('utf8');
    let nl;
    while ((nl = buffer.indexOf('\n')) !== -1) {
      const line = buffer.slice(0, nl).trim();
      buffer = buffer.slice(nl + 1);
      if (!line) continue;
      latestFrame = line;
      if (!firstFrameLogged) {
        firstFrameLogged = true;
        console.log('[VetronicsSim-J1939] C11/C++20 ECU CAN Bus akışı başladı (50 Hz motor / 25 Hz HUD).');
      }
      const payload = `data: ${line}\n\n`;
      for (const res of sseClients) res.write(payload);
    }
  });

  engineProc.stderr.on('data', (chunk) => {
    console.error(`[ENGINE STDERR] ${chunk.toString('utf8').trim()}`);
  });

  engineProc.on('exit', (code, signal) => {
    console.log(`[ENGINE] exited (code=${code}, signal=${signal})`);
    engineProc = null;
  });
}

function sendCommand(cmdLine) {
  if (!engineProc || engineProc.killed) startEngine();
  if (engineProc && engineProc.stdin.writable) {
    engineProc.stdin.write(`${cmdLine}\n`);
    return true;
  }
  return false;
}

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8'
};

const server = http.createServer((req, res) => {
  const host = String(req.headers.host || '');
  if (!ALLOWED_HOSTS.has(host)) {
    res.writeHead(403, securityHeaders({ 'Content-Type': 'application/json' }));
    res.end(JSON.stringify({ ok: false, error: 'Forbidden host' }));
    return;
  }

  const origin = req.headers.origin;
  if (origin && !ALLOWED_ORIGINS.has(origin)) {
    res.writeHead(403, securityHeaders({ 'Content-Type': 'application/json' }));
    res.end(JSON.stringify({ ok: false, error: 'Cross-origin request blocked' }));
    return;
  }

  const urlPath = (req.url || '/').split('?')[0];

  if (req.method === 'GET' && urlPath === '/api/stream') {
    if (sseClients.size >= MAX_SSE_CLIENTS) {
      res.writeHead(503, securityHeaders({ 'Content-Type': 'application/json' }));
      res.end(JSON.stringify({ ok: false, error: 'Too many SSE clients' }));
      return;
    }
    res.writeHead(200, securityHeaders({
      'Content-Type': 'text/event-stream',
      'Cache-Control': 'no-cache',
      'Connection': 'keep-alive'
    }));
    sseClients.add(res);
    if (latestFrame) res.write(`data: ${latestFrame}\n\n`);
    req.on('close', () => sseClients.delete(res));
    return;
  }

  if (req.method === 'GET' && urlPath === '/api/state') {
    res.writeHead(200, securityHeaders({ 'Content-Type': 'application/json; charset=utf-8' }));
    res.end(latestFrame || '{}');
    return;
  }

  if (req.method === 'POST' && urlPath === '/api/command') {
    if (req.headers['x-requested-with'] !== 'fetch') {
      res.writeHead(403, securityHeaders({ 'Content-Type': 'application/json' }));
      res.end(JSON.stringify({ ok: false, error: 'Missing CSRF protection header' }));
      return;
    }

    let body = '';
    let bodyBytes = 0;
    let aborted = false;

    req.on('data', (chunk) => {
      bodyBytes += chunk.length;
      if (bodyBytes > MAX_BODY_BYTES) {
        aborted = true;
        res.writeHead(413, securityHeaders({ 'Content-Type': 'application/json' }));
        res.end(JSON.stringify({ ok: false, error: 'Payload too large' }));
        req.destroy();
        return;
      }
      body += chunk.toString('utf8');
    });

    req.on('end', () => {
      if (aborted) return;
      try {
        const parsed = JSON.parse(body || '{}');
        const cmd = String(parsed.cmd || '').trim();
        if (!isCommandAllowed(cmd)) {
          res.writeHead(400, securityHeaders({ 'Content-Type': 'application/json' }));
          res.end(JSON.stringify({ ok: false, error: 'Command rejected by allowlist' }));
          return;
        }
        const ok = sendCommand(cmd);
        res.writeHead(200, securityHeaders({ 'Content-Type': 'application/json' }));
        res.end(JSON.stringify({ ok }));
      } catch {
        res.writeHead(400, securityHeaders({ 'Content-Type': 'application/json' }));
        res.end(JSON.stringify({ ok: false, error: 'Malformed JSON' }));
      }
    });
    return;
  }

  const mappedFile = STATIC_FILES.get(urlPath);
  if (req.method !== 'GET' || !mappedFile) {
    res.writeHead(404, securityHeaders({ 'Content-Type': 'text/plain; charset=utf-8' }));
    res.end('Not Found');
    return;
  }

  const fullPath = path.resolve(publicDir, mappedFile);
  if (!fullPath.startsWith(publicPrefix) || !fs.existsSync(fullPath) || !fs.statSync(fullPath).isFile()) {
    res.writeHead(404, securityHeaders({ 'Content-Type': 'text/plain; charset=utf-8' }));
    res.end('Not Found');
    return;
  }

  const ext = path.extname(fullPath);
  res.writeHead(200, securityHeaders({ 'Content-Type': MIME_TYPES[ext] || 'application/octet-stream' }));
  fs.createReadStream(fullPath).pipe(res);
});

server.on('error', (err) => {
  console.error(`[SERVER ERROR] ${err.code || ''} ${err.message}`);
});

startEngine();

server.listen(PORT, '127.0.0.1', () => {
  console.log(`[VetronicsSim-J1939] Zırhlı Araç Vetronics HUD: http://127.0.0.1:${PORT}`);
  console.log('[VetronicsSim-J1939] Pencereyi açık tutun ve tarayıcıdan yukarıdaki adresi açın. (Çıkış: Ctrl+C)');
});

const keepAlive = setInterval(() => {}, 60000);

process.on('SIGINT', () => {
  clearInterval(keepAlive);
  if (engineProc) engineProc.kill();
  server.close(() => process.exit(0));
  setTimeout(() => process.exit(0), 300);
});
