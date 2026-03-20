export const DEFAULT_PLOT_LAYOUT = {
  paper_bgcolor: "#1a1d27",
  plot_bgcolor: "#1a1d27",
  font: { color: "#e0e0e6", size: 11 },
  margin: { l: 50, r: 20, t: 10, b: 40 },
  dragmode: "zoom",
  xaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
  yaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
};

export const DEFAULT_PLOT_CONFIG = { responsive: true, displayModeBar: false, scrollZoom: true };

/** Shared plot spacecraft `<select>` value: draw all trajectories on the ground-track map. */
export const PLOT_SC_SELECT_ALL = "all";
export const DEFAULT_BASE_STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz"];

export const GROUND_TRACK_TEXTURES = {
  sun: "assets/sun/sun.jpg",
  mercury: "assets/mercury/mercury.jpg",
  venus: "assets/venus/venus_surface.jpg",
  earth: "assets/earth/earth_daymap.jpg",
  moon: "assets/earth/satellites/moon.jpg",
  mars: "assets/mars/mars.jpg",
  jupiter: "assets/jupiter/jupiter.jpg",
  saturn: "assets/saturn/saturn.jpg",
  uranus: "assets/uranus/uranus.jpg",
  neptune: "assets/neptune/neptune.jpg",
  pluto: "assets/pluto/pluto.jpg",
};

export const GROUND_TRACK_NIGHT_TEXTURES = {
  earth: "assets/earth/earth_nightmap.jpg",
};

/** Equirectangular 2:1 canvas for Earth day/night blend (higher = sharper map, more CPU/RAM). */
export const BACKDROP_BLEND_WIDTH = 2048;
export const BACKDROP_BLEND_HEIGHT = 1024;
export const TWILIGHT_HALF_BAND_DEG = 8;

export const BODY_RADIUS_KM = {
  sun: 696340,
  mercury: 2439.7,
  venus: 6051.8,
  earth: 6371,
  moon: 1737.4,
  mars: 3389.5,
  jupiter: 69911,
  saturn: 58232,
  uranus: 25362,
  neptune: 24622,
  pluto: 1188.3,
};
