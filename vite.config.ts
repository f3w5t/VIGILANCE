
import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  base: './',
  plugins: [react()],
  server: {
    port: 5173,
    strictPort: true,
    host: '0.0.0.0',
    watch: {
      // Archives copied beside the source tree can be locked by Explorer/AV on Windows.
      // Keep HMR for source and public assets while excluding non-source artifacts.
      ignored: ['**/*.rar', '**/*.zip', '**/*.7z', '**/*.tar', '**/*.gz'],
    },
    allowedHosts: ['8214-217-52-221-197.ngrok-free.app'],
  },
  preview: {
    port: 4173,
    strictPort: true,
  },
  build: {
    rollupOptions: {
      output: {
        manualChunks(id) {
          if (id.includes('/node_modules/three/examples/jsm/loaders/GLTFLoader.js')) return 'gltf-loader';
          if (id.includes('/node_modules/three/')) return 'three';
          if (id.includes('/node_modules/react/') || id.includes('/node_modules/react-dom/')) return 'react-vendor';
        },
      },
    },
  },
});
