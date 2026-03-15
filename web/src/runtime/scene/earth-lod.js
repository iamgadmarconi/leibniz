import * as THREE from "three";
import {
  cubeFaceToSphere,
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

const _tileCenter = new THREE.Vector3();
const _camLocal = new THREE.Vector3();
const _inverseWorld = new THREE.Matrix4();
const _frustum = new THREE.Frustum();
const _projScreenMatrix = new THREE.Matrix4();
const _sphere = new THREE.Sphere();

class QuadtreeNode {
  constructor(face, level, col, row) {
    this.face = face;
    this.level = level;
    this.col = col;
    this.row = row;
    this.children = null;    // [4] or null
    this.mesh = null;        // THREE.Mesh
    this.geometry = null;    // THREE.BufferGeometry
    this.material = null;    // THREE.Material
    this.visible = false;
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
    this.mesh = null;
    if (this.children) {
      for (const child of this.children) child.dispose();
      this.children = null;
    }
  }
}

export class EarthLOD {
  constructor(sceneRadius) {
    this.sceneRadius = sceneRadius;
    this.group = new THREE.Group();
    this.group.name = "earth-lod";
    this.textureManager = new TileTextureManager();
    this.roots = [];
    this.enabled = false;
    this.fallbackMesh = null;
    this.materialTemplate = null;
    this._probed = false;

    for (let face = 0; face < NUM_FACES; face++) {
      this.roots.push(new QuadtreeNode(face, 0, 0, 0));
    }
  }

  /**
   * Set the material template used for tile meshes (cloned per tile).
   * Should be a MeshPhongMaterial matching Earth's surface appearance.
   */
  setMaterialTemplate(material) {
    this.materialTemplate = material;
  }

  /**
   * Set the fallback mesh (standard single-texture sphere) used when tiles are unavailable.
   */
  setFallback(mesh) {
    this.fallbackMesh = mesh;
    if (mesh) this.group.add(mesh);
  }

  /**
   * Set the fallback texture for the tile manager (existing earth daymap).
   */
  setFallbackTexture(texture) {
    this.textureManager.setFallbackTexture(texture);
  }

  getGroup() {
    return this.group;
  }

  /**
   * Per-frame update. Probes for tile availability on first call.
   * @param {THREE.PerspectiveCamera} camera
   * @param {THREE.Matrix4} earthWorldMatrix — the Earth mesh's matrixWorld
   */
  update(camera, earthWorldMatrix) {
    if (!this._probed) {
      this._probed = true;
      this.textureManager.probe().then((available) => {
        this.enabled = available;
        if (available && this.fallbackMesh) {
          this.fallbackMesh.visible = false;
        }
      });
      return;
    }

    if (!this.enabled) return;

    // Compute camera position in Earth's local space
    _inverseWorld.copy(earthWorldMatrix).invert();
    _camLocal.copy(camera.position).applyMatrix4(_inverseWorld);

    // Build frustum in world space
    _projScreenMatrix.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    _frustum.setFromProjectionMatrix(_projScreenMatrix);

    for (const root of this.roots) {
      this._updateNode(root, earthWorldMatrix);
    }
  }

  _updateNode(node, earthWorldMatrix) {
    // Frustum cull: compute tile's bounding sphere in world space
    _tileCenter.set(
      node.centerDir[0] * this.sceneRadius,
      node.centerDir[1] * this.sceneRadius,
      node.centerDir[2] * this.sceneRadius,
    );
    _tileCenter.applyMatrix4(earthWorldMatrix);
    const boundRadius = Math.sin(node.angularRadius) * this.sceneRadius;
    _sphere.set(_tileCenter, boundRadius);

    if (!_frustum.intersectsSphere(_sphere)) {
      this._hideSubtree(node);
      return;
    }

    // Compute screen-space angular size
    const dist = _camLocal.distanceTo(
      new THREE.Vector3(
        node.centerDir[0] * this.sceneRadius,
        node.centerDir[1] * this.sceneRadius,
        node.centerDir[2] * this.sceneRadius,
      ),
    );
    const screenSize = dist > 0 ? boundRadius / dist : 999;

    if (screenSize > SPLIT_THRESHOLD && node.level < MAX_LEVEL) {
      // Split
      this._ensureChildren(node);
      this._hideNodeMesh(node);
      for (const child of node.children) {
        this._updateNode(child, earthWorldMatrix);
      }
    } else if (node.children && screenSize < MERGE_THRESHOLD) {
      // Merge
      this._disposeChildren(node);
      this._showNode(node);
    } else if (node.children) {
      // Already split but not merging — keep children
      this._hideNodeMesh(node);
      for (const child of node.children) {
        this._updateNode(child, earthWorldMatrix);
      }
    } else {
      // Leaf — show this node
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
    if (!node.mesh) {
      this._createNodeMesh(node);
    }
    if (node.mesh && !node.visible) {
      node.mesh.visible = true;
      node.visible = true;
    }
    // Request tile texture
    const tex = this.textureManager.request(node.face, node.level, node.col, node.row);
    if (tex && node.material && node.material.map !== tex) {
      node.material.map = tex;
      node.material.needsUpdate = true;
    } else if (!tex && node.material) {
      // Use fallback from parent
      const fb = this.textureManager.getWithFallback(node.face, node.level, node.col, node.row);
      if (fb && node.material.map !== fb.texture) {
        node.material.map = fb.texture;
        node.material.needsUpdate = true;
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

    let material;
    if (this.materialTemplate) {
      material = this.materialTemplate.clone();
    } else {
      material = new THREE.MeshPhongMaterial({
        shininess: 18,
        specular: new THREE.Color(0x5a6672),
      });
    }

    // Try to get tile texture, fall back to parent or daymap
    const tex = this.textureManager.get(node.face, node.level, node.col, node.row);
    if (tex) {
      material.map = tex;
    } else {
      const fb = this.textureManager.getWithFallback(node.face, node.level, node.col, node.row);
      if (fb) material.map = fb.texture;
    }

    node.material = material;
    node.mesh = new THREE.Mesh(geometry, material);
    node.mesh.visible = false;
    node.visible = false;
    this.group.add(node.mesh);
  }

  dispose() {
    for (const root of this.roots) {
      this._hideSubtree(root);
      root.dispose();
    }
    this.textureManager.dispose();
    if (this.group.parent) {
      this.group.parent.remove(this.group);
    }
  }
}
