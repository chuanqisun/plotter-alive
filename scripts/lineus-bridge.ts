#!/usr/bin/env npx tsx
// Local WebSocket-to-TCP bridge for physical Line-us (Firmware 1.x–3.x)
// - Auto-discovers the Line-us dynamic IP on the active Wi-Fi subnet via TCP :1337 + `hello` banner check
//   (or uses an explicit --host=<ip> if provided).
// - Re-scans automatically if the cached IP stops responding (e.g. after a DHCP lease change).
// - Listens on ws://localhost:1339 by default so it can run alongside the local emulator (ws://localhost:1338).
//
// Usage:
//   npm run bridge
//   npx tsx scripts/lineus-bridge.ts --host=192.168.41.163 --tcp-port=1337 --ws-port=1339

import net from 'node:net';
import { WebSocketServer, WebSocket } from 'ws';
import { discoverLineUsDevices, probeLineUs } from './lineus-discover.ts';

export interface BridgeOptions {
  /** Explicit IP/host, or 'auto' to auto-discover on the local subnet. */
  targetHost: string;
  targetPort: number;
  wsPort: number;
  quiet?: boolean;
}

function parseArgs(argv: string[]): BridgeOptions {
  const args: Record<string, string> = {};
  for (const a of argv.slice(2)) {
    const m = a.match(/^--([^=]+)(?:=(.*))?$/);
    if (m) args[m[1]] = m[2] ?? 'true';
  }
  return {
    targetHost: args.host ?? process.env.LINEUS_HOST ?? 'auto',
    targetPort: Number(args['tcp-port'] ?? process.env.LINEUS_TCP_PORT ?? 1337),
    wsPort: Number(args['ws-port'] ?? process.env.LINEUS_WS_PORT ?? 1339),
    quiet: args.quiet === 'true',
  };
}

export function startBridge(opts: BridgeOptions): WebSocketServer {
  const log = (msg: string) => {
    if (!opts.quiet) console.log(`[lineus-bridge] ${msg}`);
  };

  let resolvedHost: string | null = opts.targetHost === 'auto' ? null : opts.targetHost;
  let scanningPromise: Promise<string | null> | null = null;

  async function resolveTargetHost(forceRescan = false): Promise<string> {
    if (opts.targetHost !== 'auto') return opts.targetHost;

    // Fast path: verify cached IP before running a full subnet scan
    if (!forceRescan && resolvedHost) {
      const ok = await probeLineUs(resolvedHost, opts.targetPort, 600, 1200);
      if (ok) return resolvedHost;
      log(`Cached Line-us at ${resolvedHost}:${opts.targetPort} did not respond — rescanning subnet...`);
      resolvedHost = null;
    }

    if (!scanningPromise) {
      scanningPromise = (async () => {
        const devices = await discoverLineUsDevices(opts.targetPort, log);
        if (devices.length === 0) return null;
        const picked = devices[0];
        log(
          `Discovered Line-us at ${picked.host}:${picked.port} ` +
            `(NAME=${picked.hello.name}, VERSION="${picked.hello.version}", SERIAL=${picked.hello.serial})`,
        );
        resolvedHost = picked.host;
        return picked.host;
      })().finally(() => {
        scanningPromise = null;
      });
    }

    const host = await scanningPromise;
    if (!host) {
      throw new Error(`No Line-us found on TCP port ${opts.targetPort}. Check Wi-Fi and power.`);
    }
    return host;
  }

  const wss = new WebSocketServer({ port: opts.wsPort });

  wss.on('listening', () => {
    const mode = opts.targetHost === 'auto' ? 'auto-discover' : `${opts.targetHost}:${opts.targetPort}`;
    log(`Listening on ws://localhost:${opts.wsPort} -> tcp://${mode}`);
    if (opts.targetHost === 'auto') {
      void resolveTargetHost(true).catch((err) => {
        log(`Initial scan: ${(err as Error).message} (will retry on client connect)`);
      });
    }
  });

  wss.on('connection', (ws: WebSocket, req) => {
    const clientAddr = req.socket.remoteAddress ?? 'unknown';
    log(`WS client connected (${clientAddr})`);

    let tcp: net.Socket | null = null;
    let tcpConnected = false;
    let tcpBuffer = '';
    let wsClosed = false;
    const pendingToTcp: string[] = [];

    ws.on('message', (data) => {
      const cmd = data.toString('utf8').replace(/[\r\n\0]+/g, '').trim();
      if (!cmd) return;
      log(`WS -> TCP: ${cmd}`);
      if (tcp && tcpConnected && !tcp.destroyed) {
        tcp.write(`${cmd}\r\n\0`);
      } else {
        pendingToTcp.push(cmd);
      }
    });

    ws.on('close', () => {
      wsClosed = true;
      log('WS client disconnected');
      if (tcp && !tcp.destroyed) tcp.destroy();
    });

    ws.on('error', (err) => {
      wsClosed = true;
      log(`WS error: ${err.message}`);
      if (tcp && !tcp.destroyed) tcp.destroy();
    });

    void resolveTargetHost(false)
      .then((host) => {
        if (wsClosed) return;
        log(`Opening TCP ${host}:${opts.targetPort}...`);
        const sock = net.createConnection({ host, port: opts.targetPort });
        sock.setNoDelay(true);
        tcp = sock;

        sock.on('connect', () => {
          tcpConnected = true;
          log(`TCP connected to ${host}:${opts.targetPort}`);
          while (pendingToTcp.length > 0) {
            const line = pendingToTcp.shift()!;
            sock.write(`${line}\r\n\0`);
          }
        });

        sock.on('data', (chunk: Buffer) => {
          tcpBuffer += chunk.toString('utf8');
          let nulIdx = tcpBuffer.indexOf('\0');
          while (nulIdx !== -1) {
            const frame = tcpBuffer.slice(0, nulIdx).replace(/[\r\n]+/g, '').trim();
            tcpBuffer = tcpBuffer.slice(nulIdx + 1);
            if (frame.length > 0 && ws.readyState === WebSocket.OPEN) {
              log(`TCP -> WS: ${frame}`);
              ws.send(frame);
            }
            nulIdx = tcpBuffer.indexOf('\0');
          }
        });

        sock.on('error', (err) => {
          log(`TCP error (${host}:${opts.targetPort}): ${err.message}`);
          if (opts.targetHost === 'auto') resolvedHost = null;
          if (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING) {
            ws.close(1011, `TCP error: ${err.message}`);
          }
        });

        sock.on('close', () => {
          log('TCP connection closed');
          if (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING) {
            ws.close(1000, 'TCP closed');
          }
        });
      })
      .catch((err) => {
        log(`Discovery failed: ${(err as Error).message}`);
        if (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING) {
          ws.close(1011, (err as Error).message.slice(0, 120));
        }
      });
  });

  wss.on('error', (err) => {
    console.error(`[lineus-bridge] WS server error: ${err.message}`);
  });

  return wss;
}

const isMain =
  process.argv[1]?.endsWith('lineus-bridge.ts') ||
  process.argv[1]?.endsWith('lineus-bridge.js');

if (isMain) {
  const opts = parseArgs(process.argv);
  const wss = startBridge(opts);

  const shutdown = () => {
    console.log('\n[lineus-bridge] Shutting down...');
    wss.close(() => process.exit(0));
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);
}
