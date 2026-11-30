import { defineConfig, type Plugin } from 'vite';
import { resolve } from 'node:path';
import { discoverLineUsDevices } from './scripts/lineus-discover.ts';

function lineUsDiscoveryPlugin(): Plugin {
  return {
    name: 'lineus-discovery-api',
    configureServer(server) {
      server.middlewares.use('/api/discover-lineus', async (_req, res) => {
        res.setHeader('Content-Type', 'application/json');
        try {
          const found = await discoverLineUsDevices(1337);
          const devices = found.map((d) => ({
            host: d.host,
            wsUrl: `ws://${d.host}`,
            name: d.hello.name,
            version: d.hello.version,
            serial: d.hello.serial,
          }));
          res.end(JSON.stringify({ devices }));
        } catch (err) {
          res.statusCode = 500;
          res.end(JSON.stringify({ devices: [], error: (err as Error).message }));
        }
      });
    },
  };
}

export default defineConfig({
  plugins: [lineUsDiscoveryPlugin()],
  server: {
    host: '0.0.0.0',
    port: 5173,
    headers: {
      'Cross-Origin-Opener-Policy': 'same-origin',
      'Cross-Origin-Embedder-Policy': 'require-corp',
    },
  },
  preview: {
    host: '0.0.0.0',
    port: 4173,
    headers: {
      'Cross-Origin-Opener-Policy': 'same-origin',
      'Cross-Origin-Embedder-Policy': 'require-corp',
    },
  },
  build: {
    target: 'es2022',
    rollupOptions: {
      input: {
        index: resolve(__dirname, 'index.html'),
        studio: resolve(__dirname, 'studio.html'),
        growth: resolve(__dirname, 'growth.html'),
        projection: resolve(__dirname, 'projection.html'),
        intrinsics: resolve(__dirname, 'intrinsics.html'),
        cvUtility: resolve(__dirname, 'cv-utility.html'),
        robotics: resolve(__dirname, 'robotics.html'),
      },
    },
  },
});
