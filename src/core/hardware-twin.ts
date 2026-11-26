// Realistic Line-us Hardware Twin:
// - UVC Camera Capture Delay Ring Buffer (exposure + MJPG USB + OS transfer + jitter)
// - ESP8266 Wi-Fi TCP Network Chaos Model (RTT, log-normal jitter, Nagle 40ms, DTIM 80-120ms spikes, drops)
// - Line-us Firmware 1-deep command buffer (activeMove + 1 queuedMove, 'ok' emitted on move completion)
// - 50 Hz RC Micro-Servo Plant (20ms PWM latch, loaded slew limit, mechanical tau lag, gear backlash deadband)

import {
  HOME_MM,
  forwardKinematics,
  machineToPaper,
  solveIK,
  unitsToMm,
} from './kinematics.ts';
import { parseGCode } from './protocol.ts';

export type NetworkProfileId = 'dedicated' | 'shared' | 'nagle' | 'lossy' | 'ideal';

export interface HardwareProfile {
  id: NetworkProfileId;
  label: string;
  camFps: number;
  camDelayMs: number;
  camJitterMs: number;
  baseRttMs: number;
  jitterMs: number;
  nagleEnabled: boolean;
  dtimSpikeProb: number;
  packetDropProb: number;
  realisticServos: boolean;
  backlashDeg: number;
}

export const HARDWARE_PROFILES: Record<NetworkProfileId, HardwareProfile> = {
  dedicated: {
    id: 'dedicated',
    label: 'Dedicated 2.4GHz AP (TCP_NODELAY, 4±3ms RTT, 60fps Cam 16ms)',
    camFps: 60,
    camDelayMs: 16,
    camJitterMs: 4,
    baseRttMs: 4,
    jitterMs: 3,
    nagleEnabled: false,
    dtimSpikeProb: 0.0,
    packetDropProb: 0.0,
    realisticServos: true,
    backlashDeg: 0.8,
  },
  shared: {
    id: 'shared',
    label: 'Shared Wi-Fi + ESP8266 DTIM Spikes (14±8ms + 3% 90ms spikes, 30fps UVC)',
    camFps: 30,
    camDelayMs: 35,
    camJitterMs: 8,
    baseRttMs: 14,
    jitterMs: 8,
    nagleEnabled: false,
    dtimSpikeProb: 0.03,
    packetDropProb: 0.002,
    realisticServos: true,
    backlashDeg: 1.0,
  },
  nagle: {
    id: 'nagle',
    label: 'Unoptimized Nagle ON (+40ms stalls + DTIM, 30fps UVC 50ms)',
    camFps: 30,
    camDelayMs: 50,
    camJitterMs: 12,
    baseRttMs: 16,
    jitterMs: 10,
    nagleEnabled: true,
    dtimSpikeProb: 0.04,
    packetDropProb: 0.005,
    realisticServos: true,
    backlashDeg: 1.2,
  },
  lossy: {
    id: 'lossy',
    label: 'Congested Exhibition Wi-Fi (25±15ms + 8% DTIM + 2% TCP Retransmit)',
    camFps: 30,
    camDelayMs: 40,
    camJitterMs: 10,
    baseRttMs: 25,
    jitterMs: 15,
    nagleEnabled: false,
    dtimSpikeProb: 0.08,
    packetDropProb: 0.02,
    realisticServos: true,
    backlashDeg: 1.4,
  },
  ideal: {
    id: 'ideal',
    label: 'Ideal Zero-Latency Reference (0ms Cam, 0ms RTT, Ideal Servos)',
    camFps: 60,
    camDelayMs: 0,
    camJitterMs: 0,
    baseRttMs: 0,
    jitterMs: 0,
    nagleEnabled: false,
    dtimSpikeProb: 0.0,
    packetDropProb: 0.0,
    realisticServos: false,
    backlashDeg: 0.0,
  },
};

export interface InkStroke {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
}

export interface NetworkSample {
  oneWayMs: number;
  spiked: boolean;
  retransmitted: boolean;
}

function randn(rng: () => number = Math.random): number {
  let u = 0;
  let v = 0;
  while (u === 0) u = rng();
  while (v === 0) v = rng();
  return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
}

/** Sample realistic one-way Wi-Fi TCP delay including Nagle, DTIM beacon sleep, and TCP retransmit. */
export function sampleNetworkOneWay(
  profile: HardwareProfile,
  rng: () => number = Math.random,
): NetworkSample {
  if (profile.baseRttMs <= 0 && !profile.nagleEnabled && profile.dtimSpikeProb <= 0) {
    return { oneWayMs: 0, spiked: false, retransmitted: false };
  }
  let ms = profile.baseRttMs * 0.5 + Math.abs(randn(rng)) * profile.jitterMs * 0.4;
  let spiked = false;
  let retransmitted = false;

  if (profile.nagleEnabled) {
    ms += 20; // ~40ms round-trip delayed-ACK / Nagle timer
  }
  if (profile.dtimSpikeProb > 0 && rng() < profile.dtimSpikeProb) {
    ms += 38 + rng() * 24; // 76-124ms round-trip ESP8266 DTIM wake spike
    spiked = true;
  }
  if (profile.packetDropProb > 0 && rng() < profile.packetDropProb) {
    ms += 95 + rng() * 60; // TCP fast/RTO retransmission penalty
    retransmitted = true;
  }
  return { oneWayMs: ms, spiked, retransmitted };
}

export interface CapturedFrame {
  capturedAt: number;
  readyAt: number;
  rgba: Uint8ClampedArray;
}

/** Timestamped UVC Camera Delay Queue with stale-frame dropping (mirrors low-latency V4L2/UVC). */
export class CameraDelayQueue {
  private queue: CapturedFrame[] = [];
  private lastCaptureMs = -1e9;
  public lastDeliveredLatencyMs = 0;

  reset(): void {
    this.queue.length = 0;
    this.lastCaptureMs = -1e9;
    this.lastDeliveredLatencyMs = 0;
  }

  shouldCapture(nowMs: number, cameraFps: number): boolean {
    const interval = 1000 / Math.max(10, cameraFps);
    if (nowMs - this.lastCaptureMs >= interval) {
      this.lastCaptureMs = nowMs;
      return true;
    }
    return false;
  }

  enqueue(nowMs: number, rgba: Uint8ClampedArray, baseDelayMs: number, jitterMs: number): void {
    const delay = Math.max(0, baseDelayMs + randn() * jitterMs * 0.5);
    this.queue.push({ capturedAt: nowMs, readyAt: nowMs + delay, rgba });
    if (this.queue.length > 6) this.queue.shift();
  }

  popLatestReady(nowMs: number): CapturedFrame | null {
    let latest: CapturedFrame | null = null;
    while (this.queue.length > 0 && this.queue[0].readyAt <= nowMs) {
      latest = this.queue.shift() ?? null;
    }
    if (latest) {
      this.lastDeliveredLatencyMs = nowMs - latest.capturedAt;
    }
    return latest;
  }
}

interface WirePacket {
  sentAt: number;
  deliverAt: number;
  spiked: boolean;
  retransmitted: boolean;
  rawCmd: string;
}

interface WireAck {
  deliverAt: number;
  rttMs: number;
  spiked: boolean;
  retransmitted: boolean;
  reply: string;
}

interface ActiveMove {
  x0: number;
  y0: number;
  z0: number;
  x1: number;
  y1: number;
  z1: number;
  elapsedMs: number;
  durationMs: number;
  sentAt: number;
  spiked: boolean;
  retransmitted: boolean;
}

interface QueuedEntry {
  x: number;
  y: number;
  z: number;
  sentAt: number;
  spiked: boolean;
  retransmitted: boolean;
}

export interface TwinStepConfig {
  isRunning: boolean;
  profile: HardwareProfile;
  drawSpeedMmS: number;
  penLiftMs: number;
}

/**
 * Full-fidelity Line-us Firmware + Network Chaos + 50 Hz RC Micro-Servo Mechanical Plant.
 */
export class LineUsHardwareTwin {
  public cmdX: number = HOME_MM.x;
  public cmdY: number = HOME_MM.y;
  public cmdZ: number = 1000;

  public pwmT1 = 0;
  public pwmT2 = 0;
  private pwmAccumMs = 0;

  public servoT1 = 0;
  public servoT2 = 0;
  public outT1 = 0;
  public outT2 = 0;

  public physX: number = HOME_MM.x;
  public physY: number = HOME_MM.y;
  public physZ: number = 1000;
  public elbowX = 0;
  public elbowY = 0;

  private wireToDevice: WirePacket[] = [];
  private wireToHost: WireAck[] = [];
  private activeMove: ActiveMove | null = null;
  private queuedMove: QueuedEntry | null = null;

  public inFlightCount = 0;
  public lastRttMs = 0;
  public lastSpike = false;
  public lastRetransmit = false;
  public servoErrMm = 0;
  public gcodeSent = 0;
  public gcodeAcked = 0;
  public stallMsTotal = 0;
  public dtimSpikesTotal = 0;
  public retransmitsTotal = 0;

  private onAckCallback: ((ack: WireAck) => void) | null = null;

  constructor(private readonly rng: () => number = Math.random) {
    this.reset();
  }

  onAck(cb: (ack: WireAck) => void): void {
    this.onAckCallback = cb;
  }

  reset(): void {
    const homeIK = solveIK(HOME_MM.x, HOME_MM.y);
    this.cmdX = HOME_MM.x;
    this.cmdY = HOME_MM.y;
    this.cmdZ = 1000;
    this.pwmT1 = homeIK.t1;
    this.pwmT2 = homeIK.t2;
    this.pwmAccumMs = 0;
    this.servoT1 = homeIK.t1;
    this.servoT2 = homeIK.t2;
    this.outT1 = homeIK.t1;
    this.outT2 = homeIK.t2;

    const fk = forwardKinematics(this.outT1, this.outT2);
    this.physX = fk.x;
    this.physY = fk.y;
    this.elbowX = fk.elbowX;
    this.elbowY = fk.elbowY;
    this.physZ = 1000;

    this.wireToDevice = [];
    this.wireToHost = [];
    this.activeMove = null;
    this.queuedMove = null;
    this.inFlightCount = 0;
    this.lastRttMs = 0;
    this.lastSpike = false;
    this.lastRetransmit = false;
    this.servoErrMm = 0;
    this.gcodeSent = 0;
    this.gcodeAcked = 0;
    this.stallMsTotal = 0;
    this.dtimSpikesTotal = 0;
    this.retransmitsTotal = 0;
  }

  canSend(pipelineDepth = 2): boolean {
    return this.inFlightCount < pipelineDepth;
  }

  sendRawGCode(nowMs: number, rawCmd: string, profile: HardwareProfile): void {
    const net = sampleNetworkOneWay(profile, this.rng);
    if (net.spiked) this.dtimSpikesTotal++;
    if (net.retransmitted) this.retransmitsTotal++;
    this.wireToDevice.push({
      sentAt: nowMs,
      deliverAt: nowMs + net.oneWayMs,
      spiked: net.spiked,
      retransmitted: net.retransmitted,
      rawCmd,
    });
    this.inFlightCount++;
    this.gcodeSent++;
  }

  step(nowMs: number, dtMs: number, cfg: TwinStepConfig): InkStroke[] {
    const strokes: InkStroke[] = [];

    // 1. Deliver host -> Line-us packets
    while (this.wireToDevice.length > 0 && this.wireToDevice[0].deliverAt <= nowMs) {
      const pkt = this.wireToDevice.shift()!;
      this._acceptPacket(pkt, nowMs, cfg);
    }

    // 2. Deliver Line-us -> host acks
    while (this.wireToHost.length > 0 && this.wireToHost[0].deliverAt <= nowMs) {
      const ack = this.wireToHost.shift()!;
      this.inFlightCount = Math.max(0, this.inFlightCount - 1);
      this.gcodeAcked++;
      this.lastRttMs = Math.max(0, ack.rttMs);
      this.lastSpike = ack.spiked;
      this.lastRetransmit = ack.retransmitted;
      this.onAckCallback?.(ack);
    }

    // 3. Advance firmware linear motion interpolator
    if (this.activeMove) {
      this.activeMove.elapsedMs += dtMs;
      const t = Math.min(1, this.activeMove.elapsedMs / Math.max(1, this.activeMove.durationMs));
      this.cmdX = this.activeMove.x0 + (this.activeMove.x1 - this.activeMove.x0) * t;
      this.cmdY = this.activeMove.y0 + (this.activeMove.y1 - this.activeMove.y0) * t;
      this.cmdZ = this.activeMove.z0 + (this.activeMove.z1 - this.activeMove.z0) * t;

      if (t >= 1) {
        const done = this.activeMove;
        this.activeMove = null;
        const net = sampleNetworkOneWay(cfg.profile, this.rng);
        if (net.spiked) this.dtimSpikesTotal++;
        if (net.retransmitted) this.retransmitsTotal++;
        this.wireToHost.push({
          deliverAt: nowMs + net.oneWayMs,
          rttMs: nowMs + net.oneWayMs - done.sentAt - done.durationMs,
          spiked: done.spiked || net.spiked,
          retransmitted: done.retransmitted || net.retransmitted,
          reply: 'ok',
        });
        if (this.queuedMove) {
          this._startMove(this.queuedMove, cfg);
          this.queuedMove = null;
        }
      }
    } else if (this.queuedMove) {
      this._startMove(this.queuedMove, cfg);
      this.queuedMove = null;
    } else if (cfg.isRunning) {
      this.stallMsTotal += dtMs;
    }

    // 4. 50 Hz RC Servo PWM Latch (20ms discrete control period)
    this.pwmAccumMs += dtMs;
    if (this.pwmAccumMs >= 20.0 || !cfg.profile.realisticServos) {
      this.pwmAccumMs %= 20.0;
      const ik = solveIK(this.cmdX, this.cmdY);
      this.pwmT1 = ik.t1;
      this.pwmT2 = ik.t2;
    }

    // 5. Mechanical RC Servo Plant (slew rate + 1st-order tau lag + gear backlash deadband)
    const prevPhysX = this.physX;
    const prevPhysY = this.physY;
    const prevZ = this.physZ;

    if (cfg.profile.realisticServos) {
      const dtSec = dtMs / 1000;
      const maxSlewRadS = (300 * Math.PI) / 180;
      const tauSec = 0.014;
      const alpha = Math.min(1, dtSec / (tauSec + dtSec));

      const stepAngle = (cur: number, target: number): number => {
        let delta = (target - cur) * alpha;
        const maxStep = maxSlewRadS * dtSec;
        if (delta > maxStep) delta = maxStep;
        if (delta < -maxStep) delta = -maxStep;
        return cur + delta;
      };

      this.servoT1 = stepAngle(this.servoT1, this.pwmT1);
      this.servoT2 = stepAngle(this.servoT2, this.pwmT2);

      const halfDeadbandRad = ((cfg.profile.backlashDeg * 0.5) * Math.PI) / 180;
      const applyBacklash = (outAng: number, shaftAng: number): number => {
        if (shaftAng > outAng + halfDeadbandRad) return shaftAng - halfDeadbandRad;
        if (shaftAng < outAng - halfDeadbandRad) return shaftAng + halfDeadbandRad;
        return outAng;
      };

      this.outT1 = applyBacklash(this.outT1, this.servoT1);
      this.outT2 = applyBacklash(this.outT2, this.servoT2);
    } else {
      const ik = solveIK(this.cmdX, this.cmdY);
      this.servoT1 = this.outT1 = ik.t1;
      this.servoT2 = this.outT2 = ik.t2;
    }

    const fk = forwardKinematics(this.outT1, this.outT2);
    this.physX = fk.x;
    this.physY = fk.y;
    this.elbowX = fk.elbowX;
    this.elbowY = fk.elbowY;
    this.physZ = this.cmdZ;

    this.servoErrMm = Math.hypot(this.physX - this.cmdX, this.physY - this.cmdY);

    if (this.physZ < 150 && prevZ < 150) {
      const p1 = machineToPaper(prevPhysX, prevPhysY);
      const p2 = machineToPaper(this.physX, this.physY);
      if (Math.hypot(p2.x - p1.x, p2.y - p1.y) > 0.02) {
        strokes.push({ x1: p1.x, y1: p1.y, x2: p2.x, y2: p2.y });
      }
    }

    return strokes;
  }

  private _acceptPacket(pkt: WirePacket, nowMs: number, cfg: TwinStepConfig): void {
    const parsed = parseGCode(pkt.rawCmd);
    if (parsed.code === 'G01' || parsed.code === 'G28') {
      const x = parsed.x !== undefined ? unitsToMm(parsed.x) : this.cmdX;
      const y = parsed.y !== undefined ? unitsToMm(parsed.y) : this.cmdY;
      const z = parsed.z !== undefined ? parsed.z : this.cmdZ;
      const entry: QueuedEntry = {
        x,
        y,
        z,
        sentAt: pkt.sentAt,
        spiked: pkt.spiked,
        retransmitted: pkt.retransmitted,
      };
      if (!this.activeMove) {
        this._startMove(entry, cfg);
      } else {
        this.queuedMove = entry;
      }
    } else if (parsed.code === 'M550' || parsed.code === 'M374') {
      const net = sampleNetworkOneWay(cfg.profile, this.rng);
      this.wireToHost.push({
        deliverAt: nowMs + net.oneWayMs,
        rttMs: nowMs + net.oneWayMs - pkt.sentAt,
        spiked: pkt.spiked || net.spiked,
        retransmitted: pkt.retransmitted || net.retransmitted,
        reply: 'ok',
      });
    } else {
      const net = sampleNetworkOneWay(cfg.profile, this.rng);
      this.wireToHost.push({
        deliverAt: nowMs + net.oneWayMs,
        rttMs: nowMs + net.oneWayMs - pkt.sentAt,
        spiked: pkt.spiked || net.spiked,
        retransmitted: pkt.retransmitted || net.retransmitted,
        reply: 'error UNKNOWN_GCODE',
      });
    }
  }

  private _startMove(entry: QueuedEntry, cfg: TwinStepConfig): void {
    const distMm = Math.hypot(entry.x - this.cmdX, entry.y - this.cmdY);
    const zDelta = Math.abs(entry.z - this.cmdZ);
    const speed = entry.z > 500 && this.cmdZ > 500 ? cfg.drawSpeedMmS * 1.4 : cfg.drawSpeedMmS;
    const xyMs = (distMm / Math.max(5, speed)) * 1000;
    const zMs = (zDelta / 1000) * cfg.penLiftMs;
    this.activeMove = {
      x0: this.cmdX,
      y0: this.cmdY,
      z0: this.cmdZ,
      x1: entry.x,
      y1: entry.y,
      z1: entry.z,
      elapsedMs: 0,
      durationMs: Math.max(4, xyMs, zMs),
      sentAt: entry.sentAt,
      spiked: entry.spiked,
      retransmitted: entry.retransmitted,
    };
  }
}
