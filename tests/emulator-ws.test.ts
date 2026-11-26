import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import WebSocket from 'ws';
import { LineUsEmulatorServer } from '../emulator/lineus-emulator.ts';
import { WebSocketLineUsTransport } from '../src/robotics/index.ts';
import { formatG01Mm, formatG28 } from '../src/robotics/index.ts';

describe('End-to-End Line-us WebSocket Emulator & Transport', () => {
  let server: LineUsEmulatorServer;
  let wsPort = 0;

  beforeAll(async () => {
    server = new LineUsEmulatorServer({
      wsPort: 0,
      tcpPort: 0,
      profile: 'dedicated',
      drawSpeedMmS: 200, // accelerated for fast CI tests
      penLiftMs: 25,
      quiet: true,
    });
    const ports = await server.start();
    wsPort = ports.wsPort;
  });

  afterAll(async () => {
    await server.stop();
  });

  it('completes hello handshake, pipelined G01 moves, G28 home, and error handling over real WebSocket', async () => {
    const client = new WebSocketLineUsTransport(`ws://127.0.0.1:${wsPort}`, {
      commandTimeoutMs: 3000,
      WebSocketImpl: WebSocket as unknown as typeof globalThis.WebSocket,
    });

    const hello = await client.connect();
    expect(hello.name).toBe('line-us-emu');
    expect(hello.version).toContain('3.2.0');
    expect(client.state).toBe('CONNECTED');

    // Pipeline 2 moves simultaneously (matching Line-us 1-deep command buffer)
    const p1 = client.send(formatG01Mm(50, 0, 1000));
    const p2 = client.send(formatG01Mm(55, 0, 0));
    expect(client.inFlight).toBe(2);

    const [r1, r2] = await Promise.all([p1, p2]);
    expect(r1.ok).toBe(true);
    expect(r2.ok).toBe(true);
    expect(r1.rttMs).toBeGreaterThan(0);

    // Unknown G-code returns clean error reply instead of hanging
    const bad = await client.send('G999 INVALID');
    expect(bad.ok).toBe(false);
    expect(bad.reply).toContain('error');

    const home = await client.send(formatG28());
    expect(home.ok).toBe(true);

    const tel = client.getTelemetry();
    expect(tel.sentCount).toBe(4);
    expect(tel.ackCount).toBe(3);
    expect(tel.errorCount).toBe(1);

    client.disconnect();
    expect(client.state).toBe('DISCONNECTED');
  });
});
