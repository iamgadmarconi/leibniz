import { Color, Frustum, Group, Matrix4, Mesh, MeshPhongMaterial, NoColorSpace, Sphere, Vector2, Vector3 } from "three";
import {
  tileCenterDirection,
  tileAngularRadius,
  createTilePatchGeometry,
  TileTextureManager,
} from "./earth-tiles.js";

const MAX_LEVEL = 4;
const SPLIT_THRESHOLD = 0.5;   // radians — split when tile subtends more than this
const MERGE_THRESHOLD = 0.2;   // hysteresis — merge when tile subtends less than this
const TILE_SEGMENTS = 32;
const NUM_FACES = 6;

const _tileCenter = new Vector3();
const _localTileCenter = new Vector3();
const _camLocal = new Vector3();
const _inverseWorld = new Matrix4();
const _frustum = new Frustum();
const _projScreenMatrix = new Matrix4();
const _sphere = new Sphere();
const _normalScale = new Vector2(0.85, 0.85);

class QuadtreeNode {
  constructor(face, level, col, row) {
    this.face = face;
    this.level = level;
    this.col = col;
    this.row = row;
    this.children = null;
    this.mesh = null;
    this.geometry = null;
    this.material = null;
    this.visible = false;
    this.textureLoaded = false;
    this.normalLoaded = false;
    this.centerDir = tileCenterDirection(face, level, col, row);
    this.angularRadius = tileAngularRadius(level);
  }

  dispose() {
    if (this.geometry) {
      this.geometry.dispose();
      this.geometry = null;
    }
    if (this.material) {
      this.material.dispose();
      this.material = null;
    }
    if (this.mesh && this.mesh.parent) {
      this.mesh.parent.remove(this.mesh);
    }
    this.mesh = null;
    this.textureLoaded = false;
    this.normalLoaded = false;
    if (this.children) {
      for (const child of this.children) child.dispose();
      this.children = null;
    }
  }
}

export class EarthLOD {
  constructor(sceneRadius) {
    this.sceneRadius = sceneRadius;
    this.group = new Group();
    this.group.name = "earth-lod";
    this.textureManager = new TileTextureManager();
    this.normalManager = new TileTextureManager({
      prefix: "n_",
      extension: "png",
      colorSpace: NoColorSpace,
      maxCached: 96,
    });
    this.roots = [];
    this.enabled = false;
    this.normalsEnabled = false;
    this.fallbackMesh = null;
    this._probed = false;
    this._level0Ready = false;

    for (let face = 0; face < NUM_FACES; face++) {
      this.roots.push(new QuadtreeNode(face, 0, 0, 0));
    }
  }

  setMaterialTemplate() {
    // No longer used — tile materials are created fresh without equirect maps
  }

  setFallback(mesh) {
    this.fallbackMesh = mesh;
    if (mesh) this.group.add(mesh);
  }

  setFallbackTexture() {
    // No longer used — tiles don't fall back to equirectangular daymap
  }

  getGroup() {
    return this.group;
  }

  update(camera, earthWorldMatrix) {
    if (!this._probed) {
      this._probed = true;
      this.textureManager.probe().then((available) => {
        this.enabled = available;
        if (available) {
          for (let f = 0; f < NUM_FACES; f++) {
            this.textureManager.request(f, 0, 0, 0);
          }
        }
      });
      this.normalManager.probe().then((available) => {
        this.normalsEnabled = available;
        if (available) {
          for (let f = 0; f < NUM_FACES; f++) {
            this.normalManager.request(f, 0, 0, 0);
          }
        }
      });
      return;
    }

    if (!this.enabled) return;

    // Don't hide fallback until all level-0 tiles are loaded
    if (!this._level0Ready) {
      let allLoaded = true;
      for (let f = 0; f < NUM_FACES; f++) {
        if (!this.textureManager.get(f, 0, 0, 0)) {
          allLoaded = false;
          break;
        }
      }
      if (allLoaded) {
        this._level0Ready = true;
        if (this.fallbackMesh) this.fallbackMesh.visible = false;
      } else {
        return; // Keep showing fallback sphere until tiles are ready
      }
    }

    _inverseWorld.copy(earthWorldMatrix).invert();
    _camLocal.copy(camera.position).applyMatrix4(_inverseWorld);

    _projScreenMatrix.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    _frustum.setFromProjectionMatrix(_projScreenMatrix);

    for (const root of this.roots) {
      this._updateNode(root, earthWorldMatrix);
    }
  }

  _updateNode(node, earthWorldMatrix) {
    _localTileCenter.set(
      node.centerDir[0] * this.sceneRadius,
      node.centerDir[1] * this.sceneRadius,
      node.centerDir[2] * this.sceneRadius,
    );

    // Frustum cull in world space
    _tileCenter.copy(_localTileCenter).applyMatrix4(earthWorldMatrix);
    const boundRadius = Math.sin(node.angularRadius) * this.sceneRadius;
    _sphere.set(_tileCenter, boundRadius);

    if (!_frustum.intersectsSphere(_sphere)) {
      this._hideSubtree(node);
      return;
    }

    // Distance in local space
    const dist = _camLocal.distanceTo(_localTileCenter);
    const screenSize = dist > 0 ? boundRadius / dist : 999;

    if (screenSize > SPLIT_THRESHOLD && node.level < MAX_LEVEL) {
      this._ensureChildren(node);
      // Pre-request all children textures (color + normal)
      for (const child of node.children) {
        this.textureManager.request(child.face, child.level, child.col, child.row);
        if (this.normalsEnabled) this.normalManager.request(child.face, child.level, child.col, child.row);
      }
      // Only hide parent once ALL children have their textures ready
      const allChildrenReady = node.children.every(
        (c) => this.textureManager.get(c.face, c.level, c.col, c.row) != null,
      );
      if (allChildrenReady) {
        this._hideNodeMesh(node);
        for (const child of node.children) {
          this._updateNode(child, earthWorldMatrix);
        }
      } else {
        // Keep parent visible as stand-in while children load
        this._showNode(node);
      }
    } else if (node.children && screenSize < MERGE_THRESHOLD) {
      this._disposeChildren(node);
      this._showNode(node);
    } else if (node.children) {
      // Already split — check if children are still all ready
      const allChildrenReady = node.children.every(
        (c) => this.textureManager.get(c.face, c.level, c.col, c.row) != null,
      );
      if (allChildrenReady) {
        this._hideNodeMesh(node);
        for (const child of node.children) {
          this._updateNode(child, earthWorldMatrix);
        }
      } else {
        this._showNode(node);
      }
    } else {
      this._showNode(node);
    }
  }

  _ensureChildren(node) {
    if (node.children) return;
    const nextLevel = node.level + 1;
    const c0 = node.col * 2;
    const r0 = node.row * 2;
    node.children = [
      new QuadtreeNode(node.face, nextLevel, c0, r0),
      new QuadtreeNode(node.face, nextLevel, c0 + 1, r0),
      new QuadtreeNode(node.face, nextLevel, c0, r0 + 1),
      new QuadtreeNode(node.face, nextLevel, c0 + 1, r0 + 1),
    ];
  }

  _disposeChildren(node) {
    if (!node.children) return;
    for (const child of node.children) {
      this._hideSubtree(child);
      child.dispose();
    }
    node.children = null;
  }

  _showNode(node) {
    // Request tile texture (starts async load if not cached)
    const tex = this.textureManager.request(node.face, node.level, node.col, node.row);

    if (!node.mesh) {
      this._createNodeMesh(node);
    }

    // Apply normal map if available (non-blocking — tiles show without normals while loading)
    if (this.normalsEnabled) {
      const normalTex = this.normalManager.request(node.face, node.level, node.col, node.row);
      if (normalTex && !node.normalLoaded) {
        node.material.normalMap = normalTex;
        node.material.normalScale = _normalScale;
        node.material.needsUpdate = true;
        node.normalLoaded = true;
      }
    }

    if (tex) {
      // Tile texture is available
      if (!node.textureLoaded || node.material.map !== tex) {
        node.material.map = tex;
        node.material.needsUpdate = true;
        node.textureLoaded = true;
      }
      if (!node.visible) {
        node.mesh.visible = true;
        node.visible = true;
      }
    } else if (!node.textureLoaded) {
      // Texture not loaded yet — try parent tile texture
      const fb = this.textureManager.getWithFallback(node.face, node.level, node.col, node.row);
      if (fb && fb.level >= 0) {
        // Use parent tile texture with adjusted UVs would be complex;
        // instead just show the parent tile (the parent node is still showing)
        // Keep this node hidden until its own texture loads
        if (node.visible) {
          node.mesh.visible = false;
          node.visible = false;
        }
      } else {
        // No parent tile either — keep hidden
        if (node.visible) {
          node.mesh.visible = false;
          node.visible = false;
        }
      }
    }
  }

  _hideNodeMesh(node) {
    if (node.mesh && node.visible) {
      node.mesh.visible = false;
      node.visible = false;
    }
  }

  _hideSubtree(node) {
    this._hideNodeMesh(node);
    if (node.children) {
      for (const child of node.children) this._hideSubtree(child);
    }
  }

  _createNodeMesh(node) {
    if (node.mesh) return;

    const geometry = createTilePatchGeometry(
      node.face, node.level, node.col, node.row,
      this.sceneRadius, TILE_SEGMENTS,
    );
    node.geometry = geometry;

    // Fresh material — no equirectangular maps inherited
    const material = new MeshPhongMaterial({
      shininess: 18,
      specular: new Color(0x5a6672),
    });

    node.material = material;
    node.mesh = new Mesh(geometry, material);
    node.mesh.visible = false;
    node.visible = false;
    node.textureLoaded = false;
    node.normalLoaded = false;
    this.group.add(node.mesh);
  }

  dispose() {
    for (const root of this.roots) {
      this._hideSubtree(root);
      root.dispose();
    }
    this.textureManager.dispose();
    this.normalManager.dispose();
    if (this.group.parent) {
      this.group.parent.remove(this.group);
    }
  }
}
