import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";
import tailwindcss from "@tailwindcss/vite";

const server = process.env.CALIB_LIGHT_SERVER_URL ?? "http://127.0.0.1:3030";

export default defineConfig({
  plugins: [react(), tailwindcss()],
  clearScreen: false,
  server: {
    port: 5173,
    proxy: {
      "/api": {
        target: server,
        changeOrigin: true,
      },
    },
  },
  build: {
    target: "es2021",
    sourcemap: true,
  },
});
