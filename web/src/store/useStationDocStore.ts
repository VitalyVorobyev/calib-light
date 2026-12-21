import { create } from "zustand";
import { api } from "../api/client";
import type { PoseLevels, RigView, StationDocView } from "../types/stationDoc";

/** The Station workspace shows the current design (a station document) or the earlier studies. */
export type StationMode = "design" | "study";
/** Opening views of the design's 3-D scene. */
export type DesignViewPreset = "station" | "under" | "side";
export type DesignSource = "soft_table" | "file";

export interface DesignOverlays {
  labels: boolean;
  volume: boolean;
  frustums: boolean;
  mirrorRays: boolean;
  cutaway: boolean;
}

/** What a colleague should see first: hardware and labels, no analysis lines. */
export const PRESENTATION_OVERLAYS: DesignOverlays = {
  labels: true,
  volume: true,
  frustums: false,
  mirrorRays: false,
  cutaway: false,
};

type Loadable = { status: "idle" | "loading" } | { status: "ready"; view: StationDocView } | { status: "error"; error: string };

interface StationDocState {
  mode: StationMode;
  source: DesignSource;
  softTable: Loadable;
  opened: { name: string; view: StationDocView } | null;
  openError: string | null;
  opening: boolean;
  rigId: string;
  /** `PoseLevels.pose_id` of the shown pose; `null`: the rig's default. */
  poseId: string | null;
  viewPreset: DesignViewPreset;
  overlays: DesignOverlays;

  loadSoftTable: () => Promise<void>;
  openFile: (file: File) => Promise<void>;
  setMode: (mode: StationMode) => void;
  setSource: (source: DesignSource) => void;
  setRig: (id: string) => void;
  setPose: (id: string) => void;
  setViewPreset: (preset: DesignViewPreset) => void;
  toggleOverlay: (key: keyof DesignOverlays) => void;
  presentation: () => void;
}

const STORAGE_KEY = "calib-light-station-design";

interface Persisted {
  mode: StationMode;
  rigId: string;
  viewPreset: DesignViewPreset;
  overlays: DesignOverlays;
}

function loadPersisted(): Partial<Persisted> {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return {};
    const p = JSON.parse(raw) as Partial<Persisted>;
    return {
      ...(p.mode === "design" || p.mode === "study" ? { mode: p.mode } : {}),
      ...(typeof p.rigId === "string" ? { rigId: p.rigId } : {}),
      ...(p.viewPreset === "station" || p.viewPreset === "under" || p.viewPreset === "side"
        ? { viewPreset: p.viewPreset }
        : {}),
      ...(p.overlays ? { overlays: { ...PRESENTATION_OVERLAYS, ...p.overlays } } : {}),
    };
  } catch {
    return {};
  }
}

export const useStationDocStore = create<StationDocState>((set, get) => ({
  mode: "design",
  source: "soft_table",
  softTable: { status: "idle" },
  opened: null,
  openError: null,
  opening: false,
  rigId: "rig6",
  poseId: null,
  viewPreset: "station",
  overlays: PRESENTATION_OVERLAYS,
  ...loadPersisted(),

  loadSoftTable: async () => {
    const s = get().softTable.status;
    if (s === "loading" || s === "ready") return;
    set({ softTable: { status: "loading" } });
    try {
      set({ softTable: { status: "ready", view: await api.getSoftTableDesign() } });
    } catch (err) {
      set({ softTable: { status: "error", error: err instanceof Error ? err.message : String(err) } });
    }
  },
  openFile: async (file) => {
    set({ opening: true, openError: null });
    try {
      const view = await api.openStationDocument(await file.text());
      const rigId = view.rigs.some((r) => r.id === get().rigId) ? get().rigId : (view.rigs[0]?.id ?? get().rigId);
      set({ opened: { name: file.name, view }, source: "file", mode: "design", rigId, poseId: null, opening: false });
    } catch (err) {
      set({ openError: `${file.name}: ${err instanceof Error ? err.message : String(err)}`, opening: false });
    }
  },
  setMode: (mode) => set({ mode }),
  setSource: (source) => {
    const view = source === "file" ? get().opened?.view : readyView(get().softTable);
    const rigId = view && !view.rigs.some((r) => r.id === get().rigId) ? (view.rigs[0]?.id ?? get().rigId) : get().rigId;
    set({ source, rigId, poseId: null });
  },
  setRig: (rigId) => set({ rigId, poseId: null }),
  setPose: (poseId) => set({ poseId }),
  setViewPreset: (viewPreset) => set({ viewPreset }),
  toggleOverlay: (key) => set({ overlays: { ...get().overlays, [key]: !get().overlays[key] } }),
  presentation: () => set({ overlays: PRESENTATION_OVERLAYS, viewPreset: "station" }),
}));

function readyView(l: Loadable): StationDocView | null {
  return l.status === "ready" ? l.view : null;
}

useStationDocStore.subscribe((s) => {
  try {
    const p: Persisted = { mode: s.mode, rigId: s.rigId, viewPreset: s.viewPreset, overlays: s.overlays };
    localStorage.setItem(STORAGE_KEY, JSON.stringify(p));
  } catch {
    // storage unavailable: the session is not kept
  }
});

/** The shown station document, or `null` while it loads. */
export function useShownDoc(): StationDocView | null {
  return useStationDocStore((s) => (s.source === "file" ? (s.opened?.view ?? null) : readyView(s.softTable)));
}

/** The shown rig: the chosen one, else the document's first. */
export function useShownRig(): RigView | null {
  const doc = useShownDoc();
  const rigId = useStationDocStore((s) => s.rigId);
  return doc ? (doc.rigs.find((r) => r.id === rigId) ?? doc.rigs[0] ?? null) : null;
}

/** The rig's default pose: level, at the height nearest its focus. */
export function defaultPose(rig: RigView): PoseLevels | null {
  const levels = rig.levels;
  if (!levels) return null;
  const focus = levels.working_range.focus_m;
  const level = levels.poses.filter((p) => p.tilt_deg === 0);
  const pool = level.length ? level : levels.poses;
  return pool.reduce<PoseLevels | null>(
    (best, p) => (!best || Math.abs(p.z_m - focus) < Math.abs(best.z_m - focus) ? p : best),
    null,
  );
}

/** The shown pose of the shown rig. */
export function useShownPose(): PoseLevels | null {
  const rig = useShownRig();
  const poseId = useStationDocStore((s) => s.poseId);
  if (!rig?.levels) return null;
  return rig.levels.poses.find((p) => p.pose_id === poseId) ?? defaultPose(rig);
}
