export const bodyColors = {
  sun: "#FDB813",
  mercury: "#8C7E6C",
  venus: "#E8CDA0",
  earth: "#2B65EC",
  moon: "#C0C0C0",
  mars: "#C1440E",
};

export const bodyMuFallback = {
  sun: 132712440041.94,
  mercury: 22031.868551,
  venus: 324858.592,
  earth: 398600.435507,
  moon: 4902.800066,
  mars: 42828.375816,
};

export const CR3BP_SYSTEMS = [
  { id: "earth_moon", label: "Earth-Moon", primary: "earth", secondary: "moon" },
  { id: "sun_earth", label: "Sun-Earth", primary: "sun", secondary: "earth" },
  { id: "sun_mars", label: "Sun-Mars", primary: "sun", secondary: "mars" },
  { id: "sun_venus", label: "Sun-Venus", primary: "sun", secondary: "venus" },
  { id: "sun_mercury", label: "Sun-Mercury", primary: "sun", secondary: "mercury" },
];

export const presets = {
  leo: {
    body: "earth",
    stateType: "keplerian",
    coe: { a: 6778, e: 0, i: 28.5, raan: 0, aop: 0, ta: 0 },
    y0: "6778, 0, 0, 0, 7.669, 0",
    t0: "0",
    tf: "5400",
    npts: "2000",
  },
  geo: {
    body: "earth",
    stateType: "keplerian",
    coe: { a: 42164, e: 0, i: 0, raan: 0, aop: 0, ta: 0 },
    y0: "42164, 0, 0, 0, 3.075, 0",
    t0: "0",
    tf: "86400",
    npts: "2000",
  },
  lunar: {
    body: "earth",
    stateType: "keplerian",
    coe: { a: 200000, e: 0.966, i: 28.5, raan: 0, aop: 0, ta: 0 },
    y0: "6778, 0, 0, 0, 10.8, 0",
    t0: "0",
    tf: "864000",
    npts: "4000",
  },
  mars: {
    body: "sun",
    stateType: "keplerian",
    coe: { a: 187e6, e: 0.2, i: 0, raan: 0, aop: 0, ta: 0 },
    y0: "1.496e8, 0, 0, 0, 32.73, 0",
    t0: "0",
    tf: "22000000",
    npts: "4000",
  },
};
