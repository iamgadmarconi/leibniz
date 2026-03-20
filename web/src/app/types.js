/**
 * Shared domain constants — single source of truth for string identifiers
 * used across artifact, frame, and model subsystems.
 */

export const ARTIFACT_TYPES = Object.freeze({
  INITIAL_CONDITION: "initial_condition",
  ORBIT: "orbit",
  ORBIT_FAMILY: "orbit_family",
  MANIFOLD: "manifold",
  TRANSFER_ARC: "transfer_arc",
  MGADSM_SOLUTION: "mgadsm_solution",
  MGADSM_TRAJECTORY: "mgadsm_trajectory",
  LIBRATION_POINTS: "libration_points",
  POINCARE_MAP: "poincare_map",
  HETEROCLINIC_MAP: "heteroclinic_map",
  CENTER_MANIFOLD: "center_manifold",
});

export const FRAME_TYPES = Object.freeze({
  CR3BP_ROTATING: "cr3bp_rotating",
  BODY_INERTIAL: "body_inertial",
  SUN_INERTIAL: "sun_inertial",
  BODY_FIXED_ROTATING: "body_fixed_rotating",
  LVLH: "lvlh",
  VNB: "vnb",
  BODY_ORBITAL_ROTATING: "body_orbital_rotating",
});

export const MODEL_IDS = Object.freeze({
  CR3BP: "cr3bp",
  NBODY: "nbody",
  TWO_BODY: "two_body",
});

/** Human-readable labels for artifact types. */
export const ARTIFACT_TYPE_LABELS = Object.freeze({
  [ARTIFACT_TYPES.INITIAL_CONDITION]: "Initial Condition",
  [ARTIFACT_TYPES.ORBIT]: "Orbit",
  [ARTIFACT_TYPES.ORBIT_FAMILY]: "Orbit Family",
  [ARTIFACT_TYPES.MANIFOLD]: "Manifold",
  [ARTIFACT_TYPES.TRANSFER_ARC]: "Transfer Arc",
  [ARTIFACT_TYPES.MGADSM_SOLUTION]: "MGADSM Solution",
  [ARTIFACT_TYPES.MGADSM_TRAJECTORY]: "MGADSM Trajectory",
  [ARTIFACT_TYPES.LIBRATION_POINTS]: "Libration Points",
  [ARTIFACT_TYPES.POINCARE_MAP]: "Poincare Map",
  [ARTIFACT_TYPES.HETEROCLINIC_MAP]: "Heteroclinic Map",
  [ARTIFACT_TYPES.CENTER_MANIFOLD]: "Center Manifold",
});

/** Sort weight for artifact types in the library list. */
export const ARTIFACT_TYPE_SORT_ORDER = Object.freeze({
  [ARTIFACT_TYPES.INITIAL_CONDITION]: 1,
  [ARTIFACT_TYPES.ORBIT]: 2,
  [ARTIFACT_TYPES.TRANSFER_ARC]: 3,
  [ARTIFACT_TYPES.MGADSM_TRAJECTORY]: 4,
  [ARTIFACT_TYPES.LIBRATION_POINTS]: 4,
  [ARTIFACT_TYPES.MGADSM_SOLUTION]: 5,
  [ARTIFACT_TYPES.ORBIT_FAMILY]: 5,
  [ARTIFACT_TYPES.MANIFOLD]: 6,
  [ARTIFACT_TYPES.CENTER_MANIFOLD]: 7,
  [ARTIFACT_TYPES.POINCARE_MAP]: 8,
  [ARTIFACT_TYPES.HETEROCLINIC_MAP]: 9,
});

/** Library category metadata per artifact type. */
export const ARTIFACT_CATEGORY_META = Object.freeze({
  [ARTIFACT_TYPES.INITIAL_CONDITION]: { id: "seeds", label: "Seeds", order: 1 },
  [ARTIFACT_TYPES.LIBRATION_POINTS]: { id: "geometry", label: "Geometry", order: 2 },
  [ARTIFACT_TYPES.ORBIT]: { id: "trajectories", label: "Trajectories", order: 3 },
  [ARTIFACT_TYPES.TRANSFER_ARC]: { id: "trajectories", label: "Trajectories", order: 3 },
  [ARTIFACT_TYPES.MGADSM_TRAJECTORY]: { id: "trajectories", label: "Trajectories", order: 3 },
  [ARTIFACT_TYPES.ORBIT_FAMILY]: { id: "families", label: "Families", order: 4 },
  [ARTIFACT_TYPES.MANIFOLD]: { id: "manifolds", label: "Manifolds", order: 5 },
  [ARTIFACT_TYPES.CENTER_MANIFOLD]: { id: "analysis", label: "Analysis", order: 6 },
  [ARTIFACT_TYPES.MGADSM_SOLUTION]: { id: "analysis", label: "Analysis", order: 6 },
  [ARTIFACT_TYPES.POINCARE_MAP]: { id: "maps", label: "Maps", order: 7 },
  [ARTIFACT_TYPES.HETEROCLINIC_MAP]: { id: "maps", label: "Maps", order: 7 },
});
