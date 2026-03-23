/**
 * Earth-specific rendering: LOD tile setup, Phong material, bump/specular maps.
 * Extracted from bodies.js to isolate the heaviest single-body rendering path.
 */
import { Color, Mesh, MeshPhongMaterial, NoColorSpace, Vector2 } from "three";
import { EarthLOD } from "./earth-lod.js";

/**
 * Create the earth-specific MeshPhongMaterial (shininess + specular).
 * @param {Texture} texture - The base surface texture (or procedural fallback).
 * @returns {MeshPhongMaterial}
 */
export function createEarthSurfaceMaterial(texture) {
  return new MeshPhongMaterial({
    map: texture,
    shininess: 18,
    specular: new Color(0x5a6672),
  });
}

/**
 * Set up Earth's LOD tile system on the mesh group.
 * @param {Group} mesh - The body group to add the LOD into.
 * @param {number} sceneRadius - Earth's radius in scene units.
 * @param {Material} surfaceMaterial - Fallback surface material.
 * @param {SphereGeometry} sharedSphereGeometry - Shared sphere geometry.
 */
export function setupEarthLOD(mesh, sceneRadius, surfaceMaterial, sharedSphereGeometry) {
  const earthLod = new EarthLOD(sceneRadius);
  const fallbackSphere = new Mesh(sharedSphereGeometry, surfaceMaterial);
  fallbackSphere.scale.setScalar(sceneRadius);
  earthLod.setFallback(fallbackSphere);
  mesh.add(earthLod.getGroup());
  mesh.userData.earthLOD = earthLod;
}

/**
 * Load earth-specific normal/bump and specular detail textures onto the surface material.
 * @param {MeshPhongMaterial} surfaceMaterial
 * @param {MeshPhongMaterial|null} placeholderMaterial
 * @param {function} loadSurfaceDetailTexture - Texture loader from bodies.js.
 *
 * Equirect normal/specular apply to the fallback sphere material only. Earth LOD tiles
 * receive per-tile normal maps (n_* files) via a separate TileTextureManager in EarthLOD.
 */
const _earthNormalScale = new Vector2(1, 1);

export function loadEarthDetailTextures(surfaceMaterial, placeholderMaterial, loadSurfaceDetailTexture) {
  loadSurfaceDetailTexture(
    "earth",
    "normalTexture",
    (tex) => {
      surfaceMaterial.normalMap = tex;
      surfaceMaterial.normalScale = _earthNormalScale;
      surfaceMaterial.needsUpdate = true;
      if (placeholderMaterial?.isMeshPhongMaterial) {
        placeholderMaterial.normalMap = tex;
        placeholderMaterial.normalScale = _earthNormalScale;
        placeholderMaterial.needsUpdate = true;
      }
    },
    { colorSpace: NoColorSpace },
  );

  loadSurfaceDetailTexture("earth", "specularTexture", (tex) => {
    surfaceMaterial.specularMap = tex;
    surfaceMaterial.needsUpdate = true;
    if (placeholderMaterial?.isMeshPhongMaterial) {
      placeholderMaterial.specularMap = tex;
      placeholderMaterial.needsUpdate = true;
    }
  });
}

/** Equirect normal on MeshStandardMaterial (Moon, etc.). LDEM-derived maps pair with moon.jpg. */
const _moonNormalScale = new Vector2(1, 1);

/**
 * @param {import("three").MeshStandardMaterial} surfaceMaterial
 * @param {function} loadSurfaceDetailTexture - from bodies.js
 */
export function loadMoonDetailTextures(surfaceMaterial, loadSurfaceDetailTexture) {
  loadSurfaceDetailTexture(
    "moon",
    "normalTexture",
    (tex) => {
      surfaceMaterial.normalMap = tex;
      surfaceMaterial.normalScale = _moonNormalScale;
      surfaceMaterial.needsUpdate = true;
    },
    { colorSpace: NoColorSpace },
  );
}
