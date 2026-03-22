import { BufferAttribute, BufferGeometry, SRGBColorSpace, TextureLoader } from "three";

// Face indices: 0=+X, 1=-X, 2=+Y, 3=-Y, 4=+Z, 5=-Z
// Standard OpenGL cubemap convention. direction = n + t*u + b*v
// Constraint: tangent × bitangent = normal (outward) for correct triangle winding.
const FACE_AXES = [
  { t: [0, 0, -1], b: [0, 1, 0], n: [1, 0, 0] },   // +X: (1, v, -u)
  { t: [0, 0, 1], b: [0, 1, 0], n: [-1, 0, 0] },    // -X: (-1, v, u)
  { t: [1, 0, 0], b: [0, 0, -1], n: [0, 1, 0] },    // +Y: (u, 1, -v)
  { t: [1, 0, 0], b: [0, 0, 1], n: [0, -1, 0] },    // -Y: (u, -1, v)
  { t: [1, 0, 0], b: [0, 1, 0], n: [0, 0, 1] },     // +Z: (u, v, 1)
  { t: [-1, 0, 0], b: [0, 1, 0], n: [0, 0, -1] },   // -Z: (-u, v, -1)
];

/**
 * Map cube face UV coordinates to a unit sphere point.
 * u, v in [-1, 1] across the face.
 */
export function cubeFaceToSphere(face, u, v) {
  const { t, b, n } = FACE_AXES[face];
  const x = n[0] + t[0] * u + b[0] * v;
  const y = n[1] + t[1] * u + b[1] * v;
  const z = n[2] + t[2] * u + b[2] * v;
  const len = Math.sqrt(x * x + y * y + z * z);
  return [x / len, y / len, z / len];
}

/**
 * Compute the center direction (unit vector) for a tile.
 */
export function tileCenterDirection(face, level, col, row) {
  const tilesPerSide = 1 << level;
  const u = ((col + 0.5) / tilesPerSide) * 2 - 1;
  const v = ((row + 0.5) / tilesPerSide) * 2 - 1;
  return cubeFaceToSphere(face, u, v);
}

/**
 * Approximate angular radius of a tile (half-angle in radians).
 */
export function tileAngularRadius(level) {
  const tilesPerSide = 1 << level;
  // Each tile covers 2/tilesPerSide in UV space on a cube face
  // Approximate the angular extent as atan of half the tile's UV extent
  return Math.atan(1 / tilesPerSide);
}

const SKIRT_DEPTH = 0.002; // fraction of radius to extend skirt inward

/**
 * Create a BufferGeometry for a single tile patch on the sphere.
 * Includes a skirt around the edges to hide seams at LOD boundaries.
 */
export function createTilePatchGeometry(face, level, col, row, radius, segments = 32) {
  const tilesPerSide = 1 << level;
  const u0 = (col / tilesPerSide) * 2 - 1;
  const u1 = ((col + 1) / tilesPerSide) * 2 - 1;
  const v0 = (row / tilesPerSide) * 2 - 1;
  const v1 = ((row + 1) / tilesPerSide) * 2 - 1;

  const seg = segments;
  const segPlus = seg + 1;
  // Main grid + skirt ring around the edge
  const mainVertCount = segPlus * segPlus;
  const skirtVertCount = (seg * 4) * 2; // 4 edges, 2 verts per edge segment (top + bottom)
  const totalVerts = mainVertCount + skirtVertCount;

  const positions = new Float32Array(totalVerts * 3);
  const normals = new Float32Array(totalVerts * 3);
  const uvs = new Float32Array(totalVerts * 2);

  // Main grid
  for (let j = 0; j <= seg; j++) {
    const tv = j / seg;
    const v = v0 + (v1 - v0) * tv;
    for (let i = 0; i <= seg; i++) {
      const tu = i / seg;
      const u = u0 + (u1 - u0) * tu;
      const [nx, ny, nz] = cubeFaceToSphere(face, u, v);
      const idx = j * segPlus + i;
      positions[idx * 3] = nx * radius;
      positions[idx * 3 + 1] = ny * radius;
      positions[idx * 3 + 2] = nz * radius;
      normals[idx * 3] = nx;
      normals[idx * 3 + 1] = ny;
      normals[idx * 3 + 2] = nz;
      uvs[idx * 2] = tu;
      uvs[idx * 2 + 1] = 1 - tv; // match Three.js SphereGeometry convention (flipY=true: v=0 is image bottom)
    }
  }

  // Main grid triangles
  const mainTriCount = seg * seg * 2;
  const skirtTriCount = seg * 4 * 2;
  const indices = new Uint32Array((mainTriCount + skirtTriCount) * 3);
  let triIdx = 0;

  for (let j = 0; j < seg; j++) {
    for (let i = 0; i < seg; i++) {
      const a = j * segPlus + i;
      const b = a + 1;
      const c = a + segPlus;
      const d = c + 1;
      indices[triIdx++] = a;
      indices[triIdx++] = b;
      indices[triIdx++] = c;
      indices[triIdx++] = b;
      indices[triIdx++] = d;
      indices[triIdx++] = c;
    }
  }

  // Skirt: for each edge, duplicate the edge vertices pushed inward
  const skirtRadius = radius * (1 - SKIRT_DEPTH);
  let skirtVert = mainVertCount;

  function addSkirtEdge(edgeIndices) {
    for (let k = 0; k < edgeIndices.length - 1; k++) {
      const topA = edgeIndices[k];
      const topB = edgeIndices[k + 1];
      const botA = skirtVert;
      const botB = skirtVert + 1;

      // Bottom vertex A
      const nxA = normals[topA * 3];
      const nyA = normals[topA * 3 + 1];
      const nzA = normals[topA * 3 + 2];
      positions[botA * 3] = nxA * skirtRadius;
      positions[botA * 3 + 1] = nyA * skirtRadius;
      positions[botA * 3 + 2] = nzA * skirtRadius;
      normals[botA * 3] = nxA;
      normals[botA * 3 + 1] = nyA;
      normals[botA * 3 + 2] = nzA;
      uvs[botA * 2] = uvs[topA * 2];
      uvs[botA * 2 + 1] = uvs[topA * 2 + 1];

      // Bottom vertex B
      const nxB = normals[topB * 3];
      const nyB = normals[topB * 3 + 1];
      const nzB = normals[topB * 3 + 2];
      positions[botB * 3] = nxB * skirtRadius;
      positions[botB * 3 + 1] = nyB * skirtRadius;
      positions[botB * 3 + 2] = nzB * skirtRadius;
      normals[botB * 3] = nxB;
      normals[botB * 3 + 1] = nyB;
      normals[botB * 3 + 2] = nzB;
      uvs[botB * 2] = uvs[topB * 2];
      uvs[botB * 2 + 1] = uvs[topB * 2 + 1];

      // Two triangles for the skirt quad
      indices[triIdx++] = topA;
      indices[triIdx++] = topB;
      indices[triIdx++] = botA;
      indices[triIdx++] = topB;
      indices[triIdx++] = botB;
      indices[triIdx++] = botA;

      skirtVert += 2;
    }
  }

  // Bottom edge: row=0, i varies
  const bottomEdge = [];
  for (let i = 0; i <= seg; i++) bottomEdge.push(i);
  addSkirtEdge(bottomEdge);

  // Top edge: row=seg, i varies
  const topEdge = [];
  for (let i = 0; i <= seg; i++) topEdge.push(seg * segPlus + i);
  addSkirtEdge(topEdge);

  // Left edge: col=0, j varies
  const leftEdge = [];
  for (let j = 0; j <= seg; j++) leftEdge.push(j * segPlus);
  addSkirtEdge(leftEdge);

  // Right edge: col=seg, j varies
  const rightEdge = [];
  for (let j = 0; j <= seg; j++) rightEdge.push(j * segPlus + seg);
  addSkirtEdge(rightEdge);

  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setAttribute("normal", new BufferAttribute(normals, 3));
  geometry.setAttribute("uv", new BufferAttribute(uvs, 2));
  geometry.setIndex(new BufferAttribute(indices.slice(0, triIdx), 1));

  return geometry;
}

// --------------- Tile Texture Manager ---------------

const TILE_BASE_PATH = "assets/earth/tiles";
const MAX_CONCURRENT_LOADS = 4;
const MAX_CACHED_TEXTURES = 128;

const textureLoader = new TextureLoader();

export class TileTextureManager {
  constructor({
    prefix = "",
    extension = "jpg",
    colorSpace = SRGBColorSpace,
    maxCached = MAX_CACHED_TEXTURES,
  } = {}) {
    this.prefix = prefix;
    this.extension = extension;
    this.colorSpace = colorSpace;
    this.maxCached = maxCached;
    /** @type {Map<string, Texture>} */
    this.cache = new Map();
    /** @type {Map<string, Promise<Texture|null>>} */
    this.pending = new Map();
    /** @type {string[]} LRU order — most recently used at the end */
    this.lruOrder = [];
    this.activeLoads = 0;
    /** @type {Array<() => void>} */
    this.queue = [];
    this.available = null; // null = unknown, true/false after probe
    this.fallbackTexture = null;
  }

  /** Check if the tile directory exists by probing for face 0 level 0. */
  async probe() {
    if (this.available !== null) return this.available;
    try {
      const resp = await fetch(this.tilePath(0, 0, 0, 0), { method: "HEAD" });
      this.available = resp.ok;
    } catch {
      this.available = false;
    }
    return this.available;
  }

  setFallbackTexture(texture) {
    this.fallbackTexture = texture;
  }

  tileKey(face, level, col, row) {
    return `${face}_${level}_${col}_${row}`;
  }

  tilePath(face, level, col, row) {
    return `${TILE_BASE_PATH}/${this.prefix}${face}_${level}_${col}_${row}.${this.extension}`;
  }

  /** Get a cached texture or null. Marks it as recently used. */
  get(face, level, col, row) {
    const key = this.tileKey(face, level, col, row);
    const tex = this.cache.get(key);
    if (tex) {
      this._touchLru(key);
      return tex;
    }
    return null;
  }

  /** Request a tile texture. Returns immediately with cached or null, starts async load. */
  request(face, level, col, row) {
    const key = this.tileKey(face, level, col, row);
    if (this.cache.has(key)) {
      this._touchLru(key);
      return this.cache.get(key);
    }
    if (!this.pending.has(key)) {
      this._enqueueLoad(face, level, col, row, key);
    }
    return null;
  }

  /** Get the best available texture for a tile (walks up to parent). */
  getWithFallback(face, level, col, row) {
    let l = level;
    let c = col;
    let r = row;
    while (l >= 0) {
      const tex = this.get(face, l, c, r);
      if (tex) return { texture: tex, level: l, col: c, row: r };
      l--;
      c = c >> 1;
      r = r >> 1;
    }
    return this.fallbackTexture ? { texture: this.fallbackTexture, level: -1, col: 0, row: 0 } : null;
  }

  _enqueueLoad(face, level, col, row, key) {
    const load = () => {
      this.activeLoads++;
      const path = this.tilePath(face, level, col, row);
      const promise = new Promise((resolve) => {
        textureLoader.load(
          path,
          (tex) => {
            tex.colorSpace = this.colorSpace;
            this.cache.set(key, tex);
            this._touchLru(key);
            this._evictIfNeeded();
            resolve(tex);
          },
          undefined,
          () => resolve(null),
        );
      }).finally(() => {
        this.activeLoads--;
        this.pending.delete(key);
        this._drainQueue();
      });
      this.pending.set(key, promise);
    };

    if (this.activeLoads < MAX_CONCURRENT_LOADS) {
      load();
    } else {
      this.queue.push(load);
    }
  }

  _drainQueue() {
    while (this.activeLoads < MAX_CONCURRENT_LOADS && this.queue.length > 0) {
      const next = this.queue.shift();
      next();
    }
  }

  _touchLru(key) {
    const idx = this.lruOrder.indexOf(key);
    if (idx !== -1) this.lruOrder.splice(idx, 1);
    this.lruOrder.push(key);
  }

  _evictIfNeeded() {
    while (this.cache.size > this.maxCached && this.lruOrder.length > 0) {
      const oldKey = this.lruOrder.shift();
      const tex = this.cache.get(oldKey);
      if (tex) {
        tex.dispose();
        this.cache.delete(oldKey);
      }
    }
  }

  dispose() {
    for (const tex of this.cache.values()) {
      tex.dispose();
    }
    this.cache.clear();
    this.pending.clear();
    this.lruOrder.length = 0;
    this.queue.length = 0;
  }
}
