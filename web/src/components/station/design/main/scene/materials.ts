import * as THREE from "three";

/**
 * Finishes of the station's hardware (PBR parameters of `meshStandardMaterial`). Colours are
 * physical finishes, not theme tokens: the scene is a product view and reads the same in both
 * themes.
 */
export const METAL = {
  /** Black-anodised aluminium: housings, collars, lens barrels. */
  dark: { color: "#2b2e33", metalness: 0.55, roughness: 0.42 },
  /** Satin silver anodising of the table's housing. */
  housing: { color: "#a3a9b1", metalness: 0.65, roughness: 0.34 },
  /** Clear-anodised extrusion. */
  extrusion: { color: "#b9bec5", metalness: 0.75, roughness: 0.32 },
  /** Machined steel: the robot flange. */
  steel: { color: "#a4aab1", metalness: 0.9, roughness: 0.25 },
  /** Bead-blasted aluminium: camera bodies. */
  satin: { color: "#8d95a0", metalness: 0.7, roughness: 0.38 },
} as const;

export const PAINT = {
  charcoal: { color: "#3a3d42", metalness: 0.1, roughness: 0.7 },
  /** Soft-touch plastic of the e-reader's body. */
  graphite: { color: "#2f3135", metalness: 0.0, roughness: 0.62 },
  /** Light grey paint of the robot's wrist. */
  robot: { color: "#d7dade", metalness: 0.05, roughness: 0.45 },
} as const;

/** Height (m) of the bench the station stands on, below the pupils' plane. */
export const BENCH_Z = -0.32;

/** The cutaway: everything with `y < 0` (the half toward the opening views) is cut off. */
export const CUT = [new THREE.Plane(new THREE.Vector3(0, 1, 0), 0)];
