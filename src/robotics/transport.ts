// Unified Line-us Transport Abstraction:
// - EmulatedLineUsTransport: Drives the in-browser LineUsHardwareTwin directly.
// - WebSocketLineUsTransport: Speaks real Line-us Firmware 3.x WebSocket protocol
//   (ws://line-us.local OR local Node.js emulator ws://localhost:1338) with
//   1-move pipelining, hello handshake parsing, command timeout watchdog, and RTT telemetry.

import { parseHello, parseReply, type HelloInfo } from './protocol.ts';

export type TransportState =
  | 'DISCONNECTED'
  | 'CONNECTING'
  | 'CONNECTED'
  | 'ERROR';

export interface CommandReceipt {
  command: string;
  reply: string;
  ok: boolean;
  rttMs: number;
}

export interface TransportTelemetry {
  state: TransportState;
  endpoint: string;
  hello: HelloInfo | null;
  inFlight: number;
  sentCount: number;
  ackCount: number;
  errorCount: number;
  lastRttMs: number;
  rttHistory: number[];
}

export interface LineUsTransport {
  readonly state: TransportState;
  readonly hello: HelloInfo | null;
  readonly inFlight: number;
  connect(): Promise<HelloInfo>;
  disconnect(): void;
  send(gcode: string): Promise<CommandReceipt>;
  getTelemetry(): TransportTelemetry;
  onLog?(cb: (dir: 'TX' | 'RX' | 'SYS', msg: string) => void): void;
}

interface PendingCommand {
  command: string;
  sentAt: number;
  resolve: (r: CommandReceipt) => void;
  reject: (e: Error) => void;
  timer: ReturnType<typeof setTimeout>;
}

/**
 * Real Line-us WebSocket Client (compatible with both physical ws://line-us.local
 * and the local Node.js LineUsEmulatorServer at ws://localhost:1338).
 * Accepts an optional WebSocket constructor so Node/Vitest can inject `ws`.
 */
export class WebSocketLineUsTransport implements LineUsTransport {
  public state: TransportState = 'DISCONNECTED';
  public hello: HelloInfo | null = null;

  private ws: WebSocket | null = null;
  private pending: PendingCommand[] = [];
  private sentCount = 0;
  private ackCount = 0;
  private errorCount = 0;
  private lastRttMs = 0;
  private rttHistory: number[] = [];
  private logCb: ((dir: 'TX' | 'RX' | 'SYS', msg: string) => void) | null = null;

  constructor(
    public readonly endpoint: string,
    private readonly options: {
      commandTimeoutMs?: number;
      WebSocketImpl?: typeof WebSocket;
    } = {},
  ) {}

  get inFlight(): number {
    return this.pending.length;
  }

  onLog(cb: (dir: 'TX' | 'RX' | 'SYS', msg: string) => void): void {
    this.logCb = cb;
  }

  private log(dir: 'TX' | 'RX' | 'SYS', msg: string): void {
    this.logCb?.(dir, msg);
  }

  connect(): Promise<HelloInfo> {
    if (this.ws) this.disconnect();
    this.state = 'CONNECTING';
    this.hello = null;
    const WS = this.options.WebSocketImpl ?? globalThis.WebSocket;
    const timeoutMs = this.options.commandTimeoutMs ?? 5000;

    return new Promise((resolve, reject) => {
      let settled = false;
      const ws = new WS(this.endpoint);
      this.ws = ws;
      this.log('SYS', `Connecting to ${this.endpoint}...`);

      const connectTimer = setTimeout(() => {
        if (!settled) {
          settled = true;
          this.state = 'ERROR';
          ws.close();
          reject(new Error(`Connection/hello timeout after ${timeoutMs}ms (${this.endpoint})`));
        }
      }, timeoutMs);

      ws.onopen = () => {
        this.log('SYS', 'WebSocket open — awaiting Line-us hello banner...');
      };

      ws.onmessage = (ev: MessageEvent) => {
        const text = typeof ev.data === 'string' ? ev.data : String(ev.data);
        const cleaned = text.replace(/[\r\n\0]+/g, '').trim();
        this.log('RX', cleaned);

        // Initial greeting banner
        if (!this.hello) {
          const parsedHello = parseHello(cleaned);
          if (parsedHello) {
            this.hello = parsedHello;
            this.state = 'CONNECTED';
            if (!settled) {
              settled = true;
              clearTimeout(connectTimer);
              resolve(parsedHello);
            }
            return;
          }
        }

        // Standard command reply (FIFO matching Line-us synchronous protocol)
        const item = this.pending.shift();
        if (!item) return;
        clearTimeout(item.timer);

        const rttMs = performance.now() - item.sentAt;
        this.lastRttMs = rttMs;
        this.rttHistory.push(rttMs);
        if (this.rttHistory.length > 120) this.rttHistory.shift();

        const rep = parseReply(cleaned);
        if (rep.kind === 'ok') {
          this.ackCount++;
          item.resolve({ command: item.command, reply: cleaned, ok: true, rttMs });
        } else {
          this.errorCount++;
          item.resolve({ command: item.command, reply: cleaned, ok: false, rttMs });
        }
      };

      ws.onerror = () => {
        this.log('SYS', 'WebSocket transport error');
        if (!settled) {
          settled = true;
          clearTimeout(connectTimer);
          this.state = 'ERROR';
          reject(new Error(`WebSocket connection failed (${this.endpoint})`));
        }
      };

      ws.onclose = () => {
        this.log('SYS', 'WebSocket closed');
        this.state = 'DISCONNECTED';
        this.ws = null;
        while (this.pending.length > 0) {
          const p = this.pending.shift()!;
          clearTimeout(p.timer);
          p.reject(new Error('WebSocket closed while command in flight'));
        }
      };
    });
  }

  disconnect(): void {
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    this.state = 'DISCONNECTED';
    this.hello = null;
  }

  send(gcode: string): Promise<CommandReceipt> {
    if (!this.ws || this.state !== 'CONNECTED') {
      return Promise.reject(new Error('Line-us WebSocket is not connected'));
    }
    const timeoutMs = this.options.commandTimeoutMs ?? 5000;
    const trimmed = gcode.trim();

    return new Promise((resolve, reject) => {
      const sentAt = performance.now();
      const timer = setTimeout(() => {
        const idx = this.pending.findIndex((p) => p.sentAt === sentAt && p.command === trimmed);
        if (idx >= 0) this.pending.splice(idx, 1);
        this.errorCount++;
        reject(new Error(`Timeout waiting for ok on "${trimmed}" (${timeoutMs}ms)`));
      }, timeoutMs);

      this.pending.push({ command: trimmed, sentAt, resolve, reject, timer });
      this.sentCount++;
      this.log('TX', trimmed);
      this.ws!.send(trimmed);
    });
  }

  getTelemetry(): TransportTelemetry {
    return {
      state: this.state,
      endpoint: this.endpoint,
      hello: this.hello,
      inFlight: this.pending.length,
      sentCount: this.sentCount,
      ackCount: this.ackCount,
      errorCount: this.errorCount,
      lastRttMs: this.lastRttMs,
      rttHistory: [...this.rttHistory],
    };
  }
}
