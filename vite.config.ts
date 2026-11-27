import { defineConfig } from 'vite';
import { resolve } from 'node:path';

export default defineConfig({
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
