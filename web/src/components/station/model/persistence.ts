import type { StudyDefaultsResponse } from "../../../types/api";
import { findCandidate } from "./design";
import type {
  CompareMode,
  DesignSpec,
  LayerToggles,
  MainView,
  MapKind,
  MapRender,
  PanelTab,
  Pin,
  PinSlot,
  PolicySpec,
  PoseSpec,
  PowerOverride,
  RailTab,
  SearchRanges,
  SensorKind,
  View3D,
  VolumeSpec,
} from "./types";

const KEY = "calib-light-station-explorer";
// 2: maps render mode and dots, 3D view side; the recommended design as the starting point.
const VERSION = 2;

/** The last session: specs only (a few hundred bytes), never server results. */
export interface PersistedSession {
  design: DesignSpec;
  policy: PolicySpec;
  targetId: string;
  sensor: SensorKind;
  volume: VolumeSpec;
  pose: PoseSpec;
  sampleGrid: number | null;
  selectedCameraId: string | null;
  mapKind: MapKind;
  mapRender: MapRender;
  mapDots: boolean;
  mainView: MainView;
  view3d: View3D;
  railTab: RailTab;
  panelTab: PanelTab;
  compare: CompareMode;
  layers: LayerToggles;
  pins: Record<PinSlot, Pin | null>;
  searchRanges: SearchRanges;
  powerOverride: PowerOverride | null;
}

export function saveSession(s: PersistedSession): void {
  try {
    localStorage.setItem(KEY, JSON.stringify({ v: VERSION, s }));
  } catch {
    // Storage full or unavailable: the session simply is not restored next time.
  }
}

/**
 * The stored session when its version matches and every id it references still exists in the
 * server defaults; `null` otherwise (the explorer then starts from the defaults).
 */
export function loadSession(defaults: StudyDefaultsResponse): Partial<PersistedSession> | null {
  try {
    const raw = localStorage.getItem(KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw) as { v?: number; s?: PersistedSession };
    if (parsed.v !== VERSION || !parsed.s) return null;
    const s = parsed.s;
    const knownDesign = (d: DesignSpec | undefined) => !!d && !!findCandidate(defaults, d.candidateId);
    if (!knownDesign(s.design)) return null;
    if (!defaults.targets.some((t) => t.id === s.targetId)) return null;
    const pins: Record<PinSlot, Pin | null> = {
      A: s.pins?.A && knownDesign(s.pins.A.design) ? s.pins.A : null,
      B: s.pins?.B && knownDesign(s.pins.B.design) ? s.pins.B : null,
    };
    return { ...s, pins };
  } catch {
    return null;
  }
}
