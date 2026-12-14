import type { SceneConfig } from "../types/api";

/**
 * Upgrades a scene written before the current scene schema version to the current serialized names, the
 * way the server reads it (`calib_light_core::scene::SCENE_SCHEMA_VERSION`, book: Conventions):
 *
 * - `rig.rig_se3_world` → `rig.world_se3_rig`;
 * - every `mount` (a `MountFrame`): tag `frame` → `kind`;
 * - every `distortion` (a `DistortionModel`): tag `kind` → `type`;
 * - every `sensor_tilt` (a `SensorTilt`): tag `kind` → `type`, `tilt_x_rad`/`tilt_y_rad` →
 *   `tilt_x`/`tilt_y`;
 * - (version 3) every `dof_model`: `coc_blur_scale` → `detector_ratio`.
 *
 * In a scene those keys hold only those types, so the rename is keyed by field name. A key is
 * renamed only when its new name is absent, so a current scene passes through unchanged. Used
 * wherever the Studio reads a scene it did not just receive from the server: stored custom
 * presets and scene files loaded from disk.
 */
export function upgradeLegacyScene(scene: SceneConfig): SceneConfig {
  const copy = structuredClone(scene) as unknown;
  upgrade(copy);
  const rig = (copy as { rig?: Record<string, unknown> }).rig;
  if (rig) renameKey(rig, "rig_se3_world", "world_se3_rig");
  const out = copy as SceneConfig;
  if (typeof out.schema_version !== "number" || out.schema_version < CURRENT_SCENE_SCHEMA_VERSION) {
    out.schema_version = CURRENT_SCENE_SCHEMA_VERSION;
  }
  return out;
}

/** `calib_light_core::SCENE_SCHEMA_VERSION`. */
export const CURRENT_SCENE_SCHEMA_VERSION = 3;

type Json = Record<string, unknown>;

function isObject(v: unknown): v is Json {
  return typeof v === "object" && v !== null && !Array.isArray(v);
}

function renameKey(obj: Json, from: string, to: string): void {
  if (from in obj && !(to in obj)) {
    obj[to] = obj[from];
    delete obj[from];
  }
}

function upgrade(value: unknown): void {
  if (Array.isArray(value)) {
    value.forEach(upgrade);
    return;
  }
  if (!isObject(value)) return;
  for (const [key, child] of Object.entries(value)) {
    if (isObject(child)) {
      if (key === "mount") renameKey(child, "frame", "kind");
      if (key === "distortion") renameKey(child, "kind", "type");
      if (key === "dof_model") renameKey(child, "coc_blur_scale", "detector_ratio");
      if (key === "sensor_tilt") {
        renameKey(child, "kind", "type");
        renameKey(child, "tilt_x_rad", "tilt_x");
        renameKey(child, "tilt_y_rad", "tilt_y");
      }
    }
    upgrade(child);
  }
}
