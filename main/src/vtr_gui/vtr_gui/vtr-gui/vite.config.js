import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// `npm run build` writes the console to build/, which setup.py installs and robot_bridge serves at /.
export default defineConfig({
  plugins: [react()],
  build: { outDir: "build" },
});
