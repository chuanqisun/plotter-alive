// Standalone Line-us Firmware 3.2.0 Network Emulator (WebSocket + Raw TCP)
// Speaks the exact Line-us wire protocol so browser WebSocket clients and native TCP tools
// can be tested against realistic network RTT, jitter, DTIM beacon spikes, and 1-deep motion
// synchronization before connecting to a physical Line-us.
//
// Usage:
//   npm run emulator
//   npx tsx emulator/lineus-emulator.ts --profile=shared --ws-port=1338 --tcp-port=1337

import net from 'node:net';
import { pathToFileURL } from 'node:url';
import { WebSocketServer, type WebSocket } from 'ws';
import {
  HOME_MM,
  HARDWARE_PROFILES,
  parseGCode,
  sampleNetworkOneWay,
  unitsToMm,
  validateMoveSafety,
  type HardwareProfile,
  type NetworkProfileId,
} from '../src/robotics/index.ts';

export interface EmulatorOptions {
  wsPort?: number;
  tcpPort?: number;
  profile?: NetworkProfileId;
  drawSpeedMmS?: number;
  penLiftMs?: number;
  quiet?: boolean;
}

interface PendingClientMove {
  xMm: number;
  yMm: number;
  z: number;
  replyFn: (msg: string) => void;
}

export class LineUsEmulatorServer {
  private wss: WebSocketServer | null = null;
  private tcpServer: net.Server | null = null;
  private profile: HardwareProfile;
  private drawSpeedMmS: number;
  private penLiftMs: number;
  private quiet: boolean;

  // Emulated physical arm state (machine mm)
  public xMm: number = HOME_MM.x;
  public yMm: number = HOME_MM.y;
  public z: number = 1000;

  // Exact Line-us 1-deep command queue: 1 active move + at most 1 queued move
  private activeTimer: ReturnType<typeof setTimeout> | null = null;
  private activeMove: PendingClientMove | null = null;
  private queuedMove: PendingClientMove | null = null;
  public commandsProcessed = 0;

  constructor(private readonly opts: EmulatorOptions = {}) {
    const pid = opts.profile ?? 'dedicated';
    this.profile = { ...HARDWARE_PROFILES[pid] };
    this.drawSpeedMmS = opts.drawSpeedMmS ?? 45;
    this.penLiftMs = opts.penLiftMs ?? 200;
    this.quiet = opts.quiet ?? false;
  }

  setProfile(profileId: NetworkProfileId): void {
    this.profile = { ...HARDWARE_PROFILES[profileId] };
  }

  get wsPort(): number {
    const addr = this.wss?.address();
    return typeof addr === 'object' && addr ? addr.port : 0;
  }

  get tcpPort(): number {
    const addr = this.tcpServer?.address();
    return typeof addr === 'object' && addr ? addr.port : 0;
  }

  private log(msg: string): void {
    if (!this.quiet) console.log(`[line-us-emu] ${msg}`);
  }

  private helloBanner(): string {
    return 'hello VERSION:"3.2.0-emu" NAME:line-us-emu SERIAL:001337';
  }

  async start(): Promise<{ wsPort: number; tcpPort: number }> {
    const wsPort = this.opts.wsPort ?? 1338;
    const tcpPort = this.opts.tcpPort ?? 1337;

    // 1. WebSocket Server (matches Firmware >= 3.0.0 ws://line-us.local)
    this.wss = new WebSocketServer({ port: wsPort, host: '0.0.0.0' });
    await new Promise<void>((resolve, reject) => {
      this.wss!.once('listening', () => resolve());
      this.wss!.once('error', reject);
    });

    this.wss.on('connection', (ws: WebSocket) => {
      this.log('WS client connected');
      const netIn = sampleNetworkOneWay(this.profile);
      setTimeout(() => {
        if (ws.readyState === ws.OPEN) ws.send(this.helloBanner());
      }, netIn.oneWayMs);

      ws.on('message', (data) => {
        const raw = data.toString('utf8');
        const arrival = sampleNetworkOneWay(this.profile);
        setTimeout(() => {
          this.handleCommand(raw, (reply) => {
            const ret = sampleNetworkOneWay(this.profile);
            setTimeout(() => {
              if (ws.readyState === ws.OPEN) ws.send(reply);
            }, ret.oneWayMs);
          });
        }, arrival.oneWayMs);
      });

      ws.on('close', () => this.log('WS client disconnected'));
    });

    // 2. Raw TCP Server (matches original TCP port 1337 with \r\n\0 terminators)
    this.tcpServer = net.createServer((socket) => {
      socket.setNoDelay(!this.profile.nagleEnabled);
      this.log('TCP client connected');
      socket.write(`${this.helloBanner()}\r\n\0`);

      let buf = '';
      socket.on('data', (chunk) => {
        buf += chunk.toString('utf8');
        const parts = buf.split(/[\r\n\0]+/);
        buf = parts.pop() ?? '';
        for (const line of parts) {
          if (!line.trim()) continue;
          const arrival = sampleNetworkOneWay(this.profile);
          setTimeout(() => {
            this.handleCommand(line, (reply) => {
              const ret = sampleNetworkOneWay(this.profile);
              setTimeout(() => {
                if (!socket.destroyed) socket.write(`${reply}\r\n\0`);
              }, ret.oneWayMs);
            });
          }, arrival.oneWayMs);
        }
      });

      socket.on('close', () => this.log('TCP client disconnected'));
    });

    await new Promise<void>((resolve, reject) => {
      this.tcpServer!.once('listening', () => resolve());
      this.tcpServer!.once('error', reject);
      this.tcpServer!.listen(tcpPort, '0.0.0.0');
    });

    this.log(
      `Ready | WS ws://localhost:${this.wsPort} | TCP 127.0.0.1:${this.tcpPort} | profile=${this.profile.id}`,
    );
    return { wsPort: this.wsPort, tcpPort: this.tcpPort };
  }

  private handleCommand(raw: string, replyFn: (msg: string) => void): void {
    const cmd = parseGCode(raw);
    this.commandsProcessed++;

    if (cmd.code === 'G01' || cmd.code === 'G28') {
      const targetXUnits = cmd.x ?? Math.round(this.xMm * 20);
      const targetYUnits = cmd.y ?? Math.round(this.yMm * 20);
      const safety = validateMoveSafety(targetXUnits, targetYUnits);
      const xMm = unitsToMm(targetXUnits);
      const yMm = unitsToMm(targetYUnits);
      // Real Line-us lifts pen if target is outside reachable arc
      const z = safety.safe ? (cmd.z ?? this.z) : 1000;

      const entry: PendingClientMove = { xMm, yMm, z, replyFn };
      if (!this.activeMove) {
        this.startMove(entry);
      } else {
        // Line-us buffers 1 pending move; reply is withheld until active completes
        if (this.queuedMove) {
          this.queuedMove.replyFn('error QUEUE_OVERFLOW');
        }
        this.queuedMove = entry;
      }
      return;
    }

    if (cmd.code === 'M114') {
      replyFn(`ok X:${Math.round(this.xMm * 20)} Y:${Math.round(this.yMm * 20)} Z:${this.z}`);
      return;
    }

    if (cmd.code === 'G94') {
      if (cmd.s !== undefined) {
        // Map G94 S (1..30, default 5) to proportional simulated draw speed
        this.drawSpeedMmS = Math.max(12, Math.min(180, cmd.s * 11));
      }
      replyFn(`ok X:${Math.round(this.xMm * 20)} Y:${Math.round(this.yMm * 20)} Z:${this.z}`);
      return;
    }

    if (cmd.code === 'G31' || cmd.code === 'M291' || cmd.code === 'M550' || cmd.code === 'M374') {
      replyFn('ok');
      return;
    }

    replyFn(`error UNKNOWN_COMMAND RAW:"${cmd.raw}"`);
  }

  private startMove(move: PendingClientMove): void {
    this.activeMove = move;
    const distMm = Math.hypot(move.xMm - this.xMm, move.yMm - this.yMm);
    const zDelta = Math.abs(move.z - this.z);
    const speed = move.z > 500 && this.z > 500 ? this.drawSpeedMmS * 1.4 : this.drawSpeedMmS;
    const xyMs = (distMm / Math.max(5, speed)) * 1000;
    const zMs = (zDelta / 1000) * this.penLiftMs;
    const durationMs = Math.max(2, Math.round(Math.max(xyMs, zMs)));

    this.activeTimer = setTimeout(() => {
      this.xMm = move.xMm;
      this.yMm = move.yMm;
      this.z = move.z;
      this.activeMove = null;
      this.activeTimer = null;
      move.replyFn(`ok X:${Math.round(this.xMm * 20)} Y:${Math.round(this.yMm * 20)} Z:${this.z}`);
      if (this.queuedMove) {
        const next = this.queuedMove;
        this.queuedMove = null;
        this.startMove(next);
      }
    }, durationMs);
  }

  async stop(): Promise<void> {
    if (this.activeTimer) clearTimeout(this.activeTimer);
    this.activeTimer = null;
    this.activeMove = null;
    this.queuedMove = null;

    if (this.wss) {
      for (const client of this.wss.clients) client.terminate();
      await new Promise<void>((resolve) => this.wss!.close(() => resolve()));
      this.wss = null;
    }
    if (this.tcpServer) {
      await new Promise<void>((resolve) => this.tcpServer!.close(() => resolve()));
      this.tcpServer = null;
    }
  }
}

// CLI entrypoint when invoked directly (`npm run emulator`)
const isDirectRun =
  process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href;

if (isDirectRun) {
  const args = Object.fromEntries(
    process.argv.slice(2).map((a) => {
      const [k, v] = a.replace(/^--/, '').split('=');
      return [k, v ?? 'true'];
    }),
  );
  const profile = (args.profile as NetworkProfileId) || 'shared';
  const wsPort = args['ws-port'] ? Number(args['ws-port']) : 1338;
  const tcpPort = args['tcp-port'] ? Number(args['tcp-port']) : 1337;
  const server = new LineUsEmulatorServer({ wsPort, tcpPort, profile });
  server.start().catch((err) => {
    console.error(err);
    process.exit(1);
  });
}
