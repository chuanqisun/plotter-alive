#!/usr/bin/env npx tsx
// Robust Line-us LAN discovery:
// 1. Enumerates active wireless IPv4 subnets (falling back to any non-internal IPv4 subnet).
// 2. Concurrent TCP port-1337 scan (inspired by ref/scan/net/port-scan.js).
// 3. Verifies each open port by reading and parsing the Line-us `hello` banner.

import { access } from 'node:fs/promises';
import net from 'node:net';
import os from 'node:os';
import { parseHello, type HelloInfo } from '../src/robotics/protocol.ts';

const MAX_HOSTS = 4096;
const CONNECT_TIMEOUT_MS = 400;
const BANNER_TIMEOUT_MS = 1500;
const CONCURRENCY = 64;

export interface SubnetRange {
  iface: string;
  address: string;
  first: number;
  last: number;
  wireless: boolean;
}

export interface DiscoveredLineUs {
  host: string;
  port: number;
  hello: HelloInfo;
}

async function pathExists(p: string): Promise<boolean> {
  try {
    await access(p);
    return true;
  } catch {
    return false;
  }
}

async function isWirelessInterface(name: string): Promise<boolean> {
  return (
    (await pathExists(`/sys/class/net/${name}/wireless`)) ||
    (await pathExists(`/sys/class/net/${name}/phy80211`))
  );
}

export function ipToInt(ip: string): number {
  return ip.split('.').reduce((acc, part) => ((acc << 8) | Number(part)) >>> 0, 0);
}

export function intToIp(value: number): string {
  return [(value >>> 24) & 255, (value >>> 16) & 255, (value >>> 8) & 255, value & 255].join('.');
}

export async function getCandidateSubnets(): Promise<SubnetRange[]> {
  const interfaces = os.networkInterfaces();
  const wireless: SubnetRange[] = [];
  const other: SubnetRange[] = [];

  for (const [iface, addrs] of Object.entries(interfaces)) {
    const isWifi = await isWirelessInterface(iface);
    for (const addr of addrs ?? []) {
      if (addr.family !== 'IPv4' || addr.internal || !addr.netmask) continue;
      // Skip Docker/bridge virtual subnets when scanning LAN
      if (iface.startsWith('docker') || iface.startsWith('br-') || iface.startsWith('veth')) continue;

      const ip = ipToInt(addr.address);
      const mask = ipToInt(addr.netmask);
      const first = ((ip & mask) + 1) >>> 0;
      const last = ((ip | (~mask >>> 0)) - 1) >>> 0;
      const count = last >= first ? last - first + 1 : 0;
      if (count <= 0 || count > MAX_HOSTS) continue;

      const entry: SubnetRange = { iface, address: addr.address, first, last, wireless: isWifi };
      if (isWifi) wireless.push(entry);
      else other.push(entry);
    }
  }

  // Prefer wireless interfaces first (matching Line-us Wi-Fi); fall back to wired/other if none.
  return wireless.length > 0 ? wireless : other;
}

/**
 * Connects to host:port and verifies it responds with a valid Line-us `hello` banner.
 * Returns null if port is closed, times out, or does not speak the Line-us protocol.
 */
export function probeLineUs(
  host: string,
  port = 1337,
  connectTimeoutMs = CONNECT_TIMEOUT_MS,
  bannerTimeoutMs = BANNER_TIMEOUT_MS,
): Promise<DiscoveredLineUs | null> {
  return new Promise((resolve) => {
    const socket = net.createConnection({ host, port });
    let settled = false;
    let connected = false;
    let buf = '';

    const finish = (result: DiscoveredLineUs | null) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      socket.destroy();
      resolve(result);
    };

    let timer = setTimeout(() => finish(null), connectTimeoutMs);

    socket.once('connect', () => {
      connected = true;
      clearTimeout(timer);
      timer = setTimeout(() => finish(null), bannerTimeoutMs);
    });

    socket.on('data', (chunk: Buffer) => {
      buf += chunk.toString('utf8');
      if (buf.includes('\0') || buf.includes('\n')) {
        const cleaned = buf.replace(/[\r\n\0]+/g, ' ').trim();
        const hello = parseHello(cleaned);
        finish(hello ? { host, port, hello } : null);
      } else if (buf.length > 512) {
        finish(null);
      }
    });

    socket.once('error', () => finish(null));
    socket.once('close', () => {
      if (!settled && connected && buf.length > 0) {
        const hello = parseHello(buf.replace(/[\r\n\0]+/g, ' ').trim());
        finish(hello ? { host, port, hello } : null);
      } else {
        finish(null);
      }
    });
  });
}

export async function discoverLineUsDevices(
  port = 1337,
  log?: (msg: string) => void,
): Promise<DiscoveredLineUs[]> {
  const subnets = await getCandidateSubnets();
  if (subnets.length === 0) {
    throw new Error('No scannable IPv4 network interfaces found (<= 4096 hosts).');
  }

  const hosts: string[] = [];
  for (const s of subnets) {
    const count = s.last - s.first + 1;
    log?.(`Scanning ${s.iface} (${s.address}, ${count} hosts) on TCP port ${port}...`);
    for (let v = s.first; v <= s.last; v++) {
      const ip = intToIp(v);
      if (ip !== s.address) hosts.push(ip);
    }
  }

  const found: DiscoveredLineUs[] = [];
  let cursor = 0;

  async function worker(): Promise<void> {
    while (cursor < hosts.length) {
      const host = hosts[cursor++];
      const match = await probeLineUs(host, port);
      if (match) found.push(match);
    }
  }

  await Promise.all(
    Array.from({ length: Math.min(CONCURRENCY, hosts.length) }, () => worker()),
  );

  return found;
}

const isMain =
  process.argv[1]?.endsWith('lineus-discover.ts') ||
  process.argv[1]?.endsWith('lineus-discover.js');

if (isMain) {
  const port = Number(process.env.LINEUS_TCP_PORT ?? 1337);
  const t0 = performance.now();
  discoverLineUsDevices(port, (m) => console.log(`[discover] ${m}`))
    .then((devices) => {
      const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
      if (devices.length === 0) {
        console.log(`[discover] No Line-us devices found in ${elapsed}s.`);
        process.exit(1);
      }
      for (const d of devices) {
        console.log(
          `[discover] FOUND ${d.host}:${d.port} | NAME=${d.hello.name} VERSION="${d.hello.version}" SERIAL=${d.hello.serial}`,
        );
      }
      console.log(`[discover] Done in ${elapsed}s.`);
    })
    .catch((err) => {
      console.error(`[discover] Error: ${(err as Error).message}`);
      process.exit(1);
    });
}
