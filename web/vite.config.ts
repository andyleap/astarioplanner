import { defineConfig } from "vite";

// `npm run dev` proxies /ws and /plan-snapshot.json to a running astarioplanner on :8724.
export default defineConfig({
  base: "./",
  server: {
    port: 5173,
    proxy: {
      "/ws": { target: "ws://localhost:8724", ws: true },
      "/plan-snapshot.json": { target: "http://localhost:8724" },
    },
  },
  build: { outDir: "dist", emptyOutDir: true, chunkSizeWarningLimit: 1500 },
});
