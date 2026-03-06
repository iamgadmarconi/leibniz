import { bodyColors as appBodyColors } from "../../app/constants.js";

function hexToColorInt(hex) {
  if (typeof hex !== "string") return 0x888888;
  const normalized = hex.startsWith("#") ? hex.slice(1) : hex;
  const parsed = Number.parseInt(normalized, 16);
  return Number.isFinite(parsed) ? parsed : 0x888888;
}

export const sceneBodyColors = Object.fromEntries(
  Object.entries(appBodyColors).map(([name, value]) => [name, hexToColorInt(value)]),
);

export const orbitColors = sceneBodyColors;
