import { colormapRgb } from "@vitavision/charts";
import type { ExclusionReport } from "../../types/api";

export type ExclusionOverlayMode = "exclusion_margin" | "glare_sensitivity" | "drive_glare";

/** Emitting patches as dots on the inferno map: angular margin, glare sensitivity or drive glare. */
export function StationPatchExclusionOverlay3D({
  exclusion,
  mode,
}: {
  exclusion: ExclusionReport;
  mode: ExclusionOverlayMode;
}) {
  const patches = exclusion.patch_summaries;
  const maxSens = Math.max(1e-6, ...patches.map((p) => p.max_glare_sensitivity));
  const maxDrive = Math.max(1e-6, ...patches.map((p) => p.max_drive_weighted_glare_e_ms));
  return (
    <>
      {patches.map((p) => {
        // Margin: 0° is the worst (1.0), ≥ 25° the safest (0.0).
        const t =
          mode === "exclusion_margin"
            ? 1 - Math.min(1, Math.max(0, p.min_angular_margin_deg / 25))
            : mode === "glare_sensitivity"
              ? Math.min(1, Math.max(0, p.max_glare_sensitivity / maxSens))
              : Math.min(1, Math.max(0, p.max_drive_weighted_glare_e_ms / maxDrive));
        const [r, g, b] = colormapRgb("inferno", t);
        return (
          <mesh key={p.patch_id} position={p.position_local}>
            <sphereGeometry args={[0.0055, 8, 8]} />
            <meshBasicMaterial color={`rgb(${r},${g},${b})`} />
          </mesh>
        );
      })}
    </>
  );
}
