import { describe, expect, it } from 'vitest';
import {
  CameraDelayQueue,
  HARDWARE_PROFILES,
  LineUsHardwareTwin,
  sampleNetworkOneWay,
} from '../src/core/hardware-twin.ts';
import { formatG01Mm } from '../src/core/protocol.ts';

describe('Hardware Twin: Servo Backlash, 1-Deep Queue & Network Chaos', () => {
  it('reproduces directional gear backlash hysteresis when reversing direction', () => {
    const twin = new LineUsHardwareTwin(() => 0.5);
    const profile = { ...HARDWARE_PROFILES.dedicated, baseRttMs: 0, jitterMs: 0, backlashDeg: 1.6 };
    const cfg = { isRunning: true, profile, drawSpeedMmS: 60, penLiftMs: 100 };

    // Move to (60, 0) pen down, settle, then reverse slightly to (58, 0)
    twin.sendRawGCode(0, formatG01Mm(60, 0, 0), profile);
    for (let t = 0; t <= 1200; t += 10) twin.step(t, 10, cfg);
    const xAfterForward = twin.physX;

    // Tiny reversal should exhibit mechanical deadband lag compared to commanded target
    twin.sendRawGCode(1210, formatG01Mm(59.2, 0, 0), profile);
    for (let t = 1210; t <= 1450; t += 10) twin.step(t, 10, cfg);

    expect(Math.abs(twin.physX - 59.2)).toBeGreaterThan(0.15);
    expect(Math.abs(xAfterForward - 60)).toBeGreaterThan(0.1);
  });

  it('produces zero steady-state tracking error in ideal profile', () => {
    const twin = new LineUsHardwareTwin(() => 0.5);
    const profile = HARDWARE_PROFILES.ideal;
    const cfg = { isRunning: true, profile, drawSpeedMmS: 60, penLiftMs: 100 };

    twin.sendRawGCode(0, formatG01Mm(62, 10, 0), profile);
    for (let t = 0; t <= 1200; t += 10) twin.step(t, 10, cfg);
    expect(twin.physX).toBeCloseTo(62, 3);
    expect(twin.physY).toBeCloseTo(10, 3);
    expect(twin.gcodeAcked).toBe(1);
  });

  it('models Nagle 40ms RTT penalty and ESP8266 DTIM spikes statistically', () => {
    let spikes = 0;
    let totalNagle = 0;
    let totalDedicated = 0;
    const N = 400;
    for (let i = 0; i < N; i++) {
      const d = sampleNetworkOneWay(HARDWARE_PROFILES.dedicated);
      const n = sampleNetworkOneWay(HARDWARE_PROFILES.nagle);
      const l = sampleNetworkOneWay(HARDWARE_PROFILES.lossy);
      totalDedicated += d.oneWayMs * 2;
      totalNagle += n.oneWayMs * 2;
      if (l.spiked) spikes++;
    }
    expect(totalNagle / N).toBeGreaterThan(totalDedicated / N + 35);
    expect(spikes).toBeGreaterThan(5);
  });

  it('drops stale UVC frames and delivers only newest ready frame', () => {
    const q = new CameraDelayQueue();
    const f1 = new Uint8ClampedArray([1]);
    const f2 = new Uint8ClampedArray([2]);
    q.enqueue(0, f1, 20, 0);
    q.enqueue(10, f2, 20, 0);
    expect(q.popLatestReady(15)).toBeNull();
    // At t=35 both frames are ready; queue must discard stale f1 and return f2
    const got = q.popLatestReady(35);
    expect(got).not.toBeNull();
    expect(got!.rgba[0]).toBe(2);
    expect(q.lastDeliveredLatencyMs).toBe(25);
  });
});
