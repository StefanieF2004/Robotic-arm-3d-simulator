import { defineConfig } from 'vite';
export default defineConfig({
  base: './',                                   // build-от работи и од подпапка (STL се вчитуваат релативно: models/*.stl)
  server: { proxy: { '/api': 'http://localhost:3001', '/ws': { target: 'ws://localhost:3001', ws: true } } }
});
