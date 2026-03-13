import * as THREE from "three";

const AXIS_LENGTH_KM = 5000;
const CONE_HEIGHT_RATIO = 0.08;
const CONE_RADIUS_RATIO = 0.04;

const FRAME_XYZ_COLORS = [0xff4444, 0x44ff44, 0x4444ff];
const LVLH_COLORS = [0xff8844, 0x44ff88, 0x4488ff];

function createArrow(color, lengthScene) {
  const group = new THREE.Group();
  const coneHeight = lengthScene * CONE_HEIGHT_RATIO;
  const coneRadius = lengthScene * CONE_RADIUS_RATIO;

  const shaftPoints = [
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(lengthScene - coneHeight, 0, 0),
  ];
  const shaftGeom = new THREE.BufferGeometry().setFromPoints(shaftPoints);
  const shaft = new THREE.Line(shaftGeom, new THREE.LineBasicMaterial({ color, linewidth: 2 }));
  group.add(shaft);

  const cone = new THREE.ConeGeometry(coneRadius, coneHeight, 24);
  cone.rotateZ(-Math.PI / 2);
  cone.translate(lengthScene - coneHeight / 2, 0, 0);
  const coneMesh = new THREE.Mesh(cone, new THREE.MeshBasicMaterial({ color }));
  group.add(coneMesh);

  return group;
}

export function createFrameVectorsOverlay(eclipticToScene, scale) {
  const group = new THREE.Group();
  group.name = "frameVectors";
  group.visible = false;

  const lengthScene = AXIS_LENGTH_KM * scale;
  const lvlhLengthScene = lengthScene * 0.6;

  const frameXyzGroup = new THREE.Group();
  frameXyzGroup.name = "frameXyz";
  for (let i = 0; i < 3; i++) {
    const arrow = createArrow(FRAME_XYZ_COLORS[i], lengthScene);
    frameXyzGroup.add(arrow);
  }
  group.add(frameXyzGroup);

  const lvlhGroup = new THREE.Group();
  lvlhGroup.name = "lvlh";
  for (let i = 0; i < 3; i++) {
    const arrow = createArrow(LVLH_COLORS[i], lvlhLengthScene);
    lvlhGroup.add(arrow);
  }
  group.add(lvlhGroup);

  return {
    group,
    update(animTime, vectorsData, animTimes, scStates, bodyPositions, referenceBody, getBodyRadiusKm, scale) {
      group.visible = !!vectorsData;
      if (!vectorsData) return;

      const { frame_xyz, lvlh } = vectorsData;
      const hasFrameXyz = Array.isArray(frame_xyz) && frame_xyz.length > 0;
      const hasLvlh = Array.isArray(lvlh) && lvlh.length > 0;

      frameXyzGroup.visible = hasFrameXyz;
      lvlhGroup.visible = hasLvlh;

      if (hasFrameXyz) {
        const bodyRadiusKm = referenceBody && typeof getBodyRadiusKm === "function"
          ? getBodyRadiusKm(referenceBody)
          : 0;
        const bodyRadiusScene = (bodyRadiusKm || 0) * scale;
        const minLength = bodyRadiusScene * 2.5;
        const baseLength = AXIS_LENGTH_KM * scale;
        const scaleFactor = minLength > baseLength ? minLength / baseLength : 1;
        frameXyzGroup.scale.setScalar(scaleFactor);
        let idx = 0;
        if (animTimes && animTimes.length > 1 && frame_xyz.length > 1) {
          const t0 = animTimes[0];
          const t1 = animTimes[animTimes.length - 1];
          const frac = t1 > t0 ? (animTime - t0) / (t1 - t0) : 0;
          idx = Math.max(0, Math.min(Math.round(frac * (frame_xyz.length - 1)), frame_xyz.length - 1));
        }
        const basis = frame_xyz[idx];
        if (basis && basis.length >= 3) {
          for (let i = 0; i < 3; i++) {
            const axis = basis[i];
            if (axis && axis.length >= 3) {
              const [sx, sy, sz] = eclipticToScene(axis[0], axis[1], axis[2], scale);
              const dir = new THREE.Vector3(sx, sy, sz).normalize();
              const arrow = frameXyzGroup.children[i];
              if (arrow && arrow.quaternion) {
                arrow.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), dir);
              }
            }
          }
        }
        frameXyzGroup.position.set(0, 0, 0);
      }

      if (hasLvlh && scStates && scStates.length > 0) {
        let idx = 0;
        if (animTimes && animTimes.length > 1 && scStates.length > 1) {
          const t0 = animTimes[0];
          const t1 = animTimes[animTimes.length - 1];
          const frac = t1 > t0 ? (animTime - t0) / (t1 - t0) : 0;
          idx = Math.max(0, Math.min(Math.round(frac * (scStates.length - 1)), scStates.length - 1));
        }
        const state = scStates[idx];
        const basis = lvlh[idx];
        if (state && state.length >= 3 && basis && basis.length >= 3) {
          const [sx, sy, sz] = eclipticToScene(state[0], state[1], state[2], scale);
          lvlhGroup.position.set(sx, sy, sz);
          for (let i = 0; i < 3; i++) {
            const axis = basis[i];
            if (axis && axis.length >= 3) {
              const [dx, dy, dz] = eclipticToScene(axis[0], axis[1], axis[2], 1);
              const dir = new THREE.Vector3(dx, dy, dz).normalize();
              const arrow = lvlhGroup.children[i];
              if (arrow && arrow.quaternion) {
                arrow.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), dir);
              }
            }
          }
        }
      }
    },
    setVisible(visible) {
      group.visible = visible;
    },
  };
}
