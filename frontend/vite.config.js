import { defineConfig } from "vite";

const target = process.env.VITE_PROXY_TARGET || "http://127.0.0.1:8088";

export default defineConfig({
  server: { proxy: { "/api": { target }, "/ws": { target, ws: true } } },
});
