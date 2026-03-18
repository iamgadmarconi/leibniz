/**
 * Earth-specific rendering: LOD tile setup, Phong material, bump/specular maps.
 * Extracted from bodies.js to isolate the heaviest single-body rendering path.
 */
import * as THREE from "three";
import { EarthLOD } from "./earth-lod.js";

/**
 * Create the earth-specific MeshPhongMaterial (shininess + specular).
 * @param {THREE.Texture} texture - The base surface texture (or procedural fallback).
 * @returns {THREE.MeshPhongMaterial}
 */
export function createEarthSurfaceMaterial(texture) {
  return new THREE.MeshPhongMaterial({
    map: texture,
    shininess: 18,
    specular: new THREE.Color(0x5a6672),
  });
}

/**
 * Set up Earth's LOD tile system on the mesh group.
 * @param {THREE.Group} mesh - The body group to add the LOD into.
 * @param {number} sceneRadius - Earth's radius in scene units.
 * @param {THREE.Material} surfaceMaterial - Fallback surface material.
 * @param {THREE.SphereGeometry} sharedSphereGeometry - Shared sphere geometry.
 */
export function setupEarthLOD(mesh, sceneRadius, surfaceMaterial, sharedSphereGeometry) {
  const earthLod = new EarthLOD(sceneRadius);
  const fallbackSphere = new THREE.Mesh(sharedSphereGeometry, surfaceMaterial);
  fallbackSphere.scale.setScalar(sceneRadius);
  earthLod.setFallback(fallbackSphere);
  mesh.add(earthLod.getGroup());
  mesh.userData.earthLOD = earthLod;
}

/**
 * Load earth-specific bump and specular detail textures onto the surface material.
 * @param {THREE.MeshPhongMaterial} surfaceMaterial
 * @param {THREE.MeshPhongMaterial|null} placeholderMaterial
 * @param {function} loadSurfaceDetailTexture - Texture loader from bodies.js.
 */
export function loadEarthDetailTextures(surfaceMaterial, placeholderMaterial, loadSurfaceDetailTexture) {
  loadSurfaceDetailTexture("earth", "bumpTexture", (tex) => {
    surfaceMaterial.bumpMap = tex;
    surfaceMaterial.bumpScale = 0.03;
    surfaceMaterial.needsUpdate = true;
    if (placeholderMaterial?.isMeshPhongMaterial) {
      placeholderMaterial.bumpMap = tex;
      placeholderMaterial.bumpScale = 0.03;
      placeholderMaterial.needsUpdate = true;
    }
  });

  loadSurfaceDetailTexture("earth", "specularTexture", (tex) => {
    surfaceMaterial.specularMap = tex;
    surfaceMaterial.needsUpdate = true;
    if (placeholderMaterial?.isMeshPhongMaterial) {
      placeholderMaterial.specularMap = tex;
      placeholderMaterial.needsUpdate = true;
    }
  });
}
