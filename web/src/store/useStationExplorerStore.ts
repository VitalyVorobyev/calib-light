import { create } from "zustand";
import { api } from "../api/client";
import type {
  FlatTableSearchResult,
  JobStatus,
  PoseEvalResponse,
  QuadratureSpec,
  StationDrawing,
  StudyPowerModel,
  StudyDefaultsResponse,
  StudyPolicy,
  StudyPoseRow,
  StudyPoseRowsResponse,
  StudySensorSelection,
  StudySummary,
  VolumeIlluminationField,
} from "../types/api";
import { designSpecOf, isFlatTable } from "../components/station/model/design";
import { loadSession, saveSession, type PersistedSession } from "../components/station/model/persistence";
import { policySpecFromLabel } from "../components/station/model/policy";
import { initialSession, PLACEHOLDER_SESSION, stratumPose } from "../components/station/model/session";
import type {
  CompareMode,
  DesignSpec,
  EvalSlot,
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
  StudyPoseOverride,
  View3D,
  VolumeSpec,
} from "../components/station/model/types";

export interface EvalState {
  response: PoseEvalResponse | null;
  /** Key of the evaluated design and sensor (finds its drawing in `drawings`). */
  drawingKey: string | null;
  error: string | null;
  pending: boolean;
  latencyMs: number | null;
}

/** One (design, policy) submitted to a volume study, and where its results live. */
export interface StudyEntry {
  key: string;
  label: string;
  candidateId: string;
  /** Design id and policy, for tooltips. */
  title: string;
  policy: StudyPolicy;
  /** The server's policy label: results and pose rows are keyed by (candidate, label). */
  policyLabel: string;
  reference: boolean;
  /** The session spec, to load the entry back into the Design tab (absent for references). */
  pin: Pin | null;
}

export type Loadable<T> = { state: "loading" } | { state: "ready"; data: T } | { state: "error"; error: string };

/** What a study was run with, so its poses can be re-evaluated exactly later. */
export interface StudyContext {
  targetId: string;
  sensorKind: SensorKind;
  sensor: StudySensorSelection;
  volume: VolumeSpec;
  quadrature: QuadratureSpec;
  power: StudyPowerModel;
}

export interface StudyState {
  status: JobStatus | null;
  context: StudyContext | null;
  summary: StudySummary | null;
  entries: StudyEntry[];
  targetId: string | null;
  error: string | null;
  includeReferences: boolean;
  selectedEntryKey: string | null;
  poseRows: Record<string, Loadable<StudyPoseRowsResponse>>;
}

export interface SearchState {
  status: JobStatus | null;
  result: FlatTableSearchResult | null;
  error: string | null;
}

export interface FieldState {
  status: "idle" | "loading" | "ready" | "error";
  data: VolumeIlluminationField | null;
  error: string | null;
  /** The design, sensor, target and volume the field was computed for; a mismatch marks it stale. */
  key: string | null;
}

const IDLE_EVAL: EvalState = {
  response: null,
  drawingKey: null,
  error: null,
  pending: false,
  latencyMs: null,
};

interface StationExplorerState extends PersistedSession {
  defaults: StudyDefaultsResponse | null;
  status: "idle" | "loading" | "ready" | "offline";
  loadError: string | null;
  evals: Record<EvalSlot, EvalState>;
  /** Station drawings by design + sensor key (pose-independent; fetched once per pair). */
  drawings: Record<string, StationDrawing>;
  study: StudyState;
  search: SearchState;
  field: FieldState;
  /** A study pose evaluated exactly (see `StudyPoseOverride`); cleared by any spec edit. */
  poseOverride: StudyPoseOverride | null;

  init: () => Promise<void>;
  setDesign: (design: DesignSpec) => void;
  selectCandidate: (candidateId: string) => void;
  setPolicy: (patch: Partial<PolicySpec>) => void;
  setTargetId: (id: string) => void;
  setSensor: (sensor: SensorKind) => void;
  setVolume: (patch: Partial<VolumeSpec>) => void;
  setPose: (patch: Partial<PoseSpec>) => void;
  setSampleGrid: (n: number | null) => void;
  setPowerOverride: (o: PowerOverride | null) => void;
  selectCamera: (id: string | null) => void;
  cycleCamera: (delta: 1 | -1) => void;
  setMapKind: (kind: MapKind) => void;
  setMapRender: (mode: MapRender) => void;
  toggleMapDots: () => void;
  setView3d: (view: View3D) => void;
  jumpToStudyPose: (entry: StudyEntry, rows: StudyPoseRowsResponse, row: StudyPoseRow) => void;
  setMainView: (view: MainView) => void;
  setRailTab: (tab: RailTab) => void;
  setPanelTab: (tab: PanelTab) => void;
  setCompare: (mode: CompareMode) => void;
  toggleLayer: (layer: keyof LayerToggles) => void;
  pin: (slot: PinSlot) => void;
  unpin: (slot: PinSlot) => void;
  loadPin: (pin: Pin) => void;
  patchEval: (slot: EvalSlot, patch: Partial<EvalState>) => void;
  putDrawing: (key: string, drawing: StationDrawing) => void;
  patchStudy: (patch: Partial<StudyState>) => void;
  patchSearch: (patch: Partial<SearchState>) => void;
  setSearchRanges: (patch: Partial<SearchRanges>) => void;
  patchField: (patch: Partial<FieldState>) => void;
}

const EMPTY_STUDY: StudyState = {
  status: null,
  context: null,
  summary: null,
  entries: [],
  targetId: null,
  error: null,
  includeReferences: false,
  selectedEntryKey: null,
  poseRows: {},
};

export const useStationExplorerStore = create<StationExplorerState>((set, get) => ({
  ...PLACEHOLDER_SESSION,
  defaults: null,
  status: "idle",
  loadError: null,
  evals: { current: IDLE_EVAL, A: IDLE_EVAL, B: IDLE_EVAL },
  drawings: {},
  study: EMPTY_STUDY,
  search: { status: null, result: null, error: null },
  field: { status: "idle", data: null, error: null, key: null },
  poseOverride: null,

  init: async () => {
    if (get().status === "loading" || get().status === "ready") return;
    set({ status: "loading", loadError: null });
    try {
      const defaults = await api.getStudyDefaults();
      const session = { ...initialSession(defaults), ...loadSession(defaults) };
      set({ ...session, defaults, status: "ready" });
    } catch (err) {
      set({ status: "offline", loadError: err instanceof Error ? err.message : String(err) });
    }
  },

  setDesign: (design) => set({ design, poseOverride: null }),
  selectCandidate: (candidateId) => {
    const cand = get().defaults?.candidates.find((c) => c.id === candidateId);
    if (!cand) return;
    const next = designSpecOf(cand);
    // Keep an expert quadrature override across candidates; geometry follows the candidate.
    set({ design: { ...next, quadrature: get().design.quadrature }, poseOverride: null });
    const kinds = new Set(cand.policies.map((p) => p.kind));
    if (!isFlatTable(cand.design.family) && !kinds.has(get().policy.kind)) {
      set({ policy: { ...get().policy, kind: "all_on" } });
    }
  },
  setPolicy: (patch) => set({ policy: { ...get().policy, ...patch }, poseOverride: null }),
  setTargetId: (targetId) => set({ targetId, poseOverride: null }),
  setSensor: (sensor) => set({ sensor, selectedCameraId: null, poseOverride: null }),
  setVolume: (patch) => {
    const volume = { ...get().volume, ...patch };
    const pose = get().pose;
    set({
      volume,
      poseOverride: null,
      pose: {
        ...pose,
        zM: Math.min(volume.zMaxM, Math.max(volume.zMinM, pose.zM)),
        tiltDeg: Math.min(volume.maxTiltDeg, pose.tiltDeg),
      },
    });
  },
  setPose: (patch) => set({ pose: { ...get().pose, ...patch }, poseOverride: null }),
  setSampleGrid: (sampleGrid) => set({ sampleGrid }),
  setPowerOverride: (powerOverride) => set({ powerOverride, poseOverride: null }),
  selectCamera: (selectedCameraId) => set({ selectedCameraId }),
  cycleCamera: (delta) => {
    const cams = get().evals.current.response?.kpi.cameras?.map((c) => c.camera_id) ?? [];
    if (cams.length === 0) return;
    const cur = get().selectedCameraId;
    const i = cur === null ? (delta > 0 ? -1 : cams.length) : cams.indexOf(cur);
    const j = i + delta;
    set({ selectedCameraId: j < 0 || j >= cams.length ? null : cams[j]! });
  },
  setMapKind: (mapKind) => set({ mapKind }),
  setMapRender: (mapRender) => set({ mapRender }),
  toggleMapDots: () => set({ mapDots: !get().mapDots }),
  setView3d: (view3d) => set({ view3d }),
  jumpToStudyPose: (entry, rows, row) => {
    const { study, defaults } = get();
    const ctx = study.context;
    if (!ctx || !defaults) return;
    const cand = entry.pin ? null : defaults.candidates.find((c) => c.id === entry.candidateId);
    set({
      // The study's own target, sensor and volume; the entry's design and policy.
      targetId: ctx.targetId,
      sensor: ctx.sensorKind,
      volume: ctx.volume,
      ...(entry.pin ? structuredClone(entry.pin) : {}),
      ...(cand ? { design: { ...designSpecOf(cand), quadrature: get().design.quadrature } } : {}),
      ...(cand ? { policy: policySpecFromLabel(entry.policyLabel, get().policy) } : {}),
      pose: stratumPose(row.pose.stratum),
      poseOverride: {
        pose: row.pose_spec,
        policy: rows.policy_spec,
        oracleSeeds: rows.oracle_seeds,
        quadrature: ctx.quadrature,
        sensor: ctx.sensor,
        power: ctx.power,
        poseId: row.pose.id,
        entryLabel: entry.label,
      },
    });
  },
  setMainView: (mainView) => set({ mainView }),
  setRailTab: (railTab) => set({ railTab }),
  setPanelTab: (panelTab) => set({ panelTab }),
  setCompare: (compare) => set({ compare }),
  toggleLayer: (layer) => set({ layers: { ...get().layers, [layer]: !get().layers[layer] } }),
  pin: (slot) => {
    const { design, policy, pins } = get();
    set({ pins: { ...pins, [slot]: structuredClone({ design, policy }) } });
  },
  unpin: (slot) => {
    const { pins, compare, evals } = get();
    const nextCompare = compare === slot || compare === "AB" ? "current" : compare;
    set({ pins: { ...pins, [slot]: null }, compare: nextCompare, evals: { ...evals, [slot]: IDLE_EVAL } });
  },
  loadPin: (pin) => set({ design: structuredClone(pin.design), policy: { ...pin.policy }, poseOverride: null }),
  patchEval: (slot, patch) => set({ evals: { ...get().evals, [slot]: { ...get().evals[slot], ...patch } } }),
  putDrawing: (key, drawing) => {
    // Keep the drawings of the three evaluation slots at most.
    const kept = Object.entries(get().drawings).slice(-2);
    set({ drawings: { ...Object.fromEntries(kept), [key]: drawing } });
  },
  patchStudy: (patch) => set({ study: { ...get().study, ...patch } }),
  patchSearch: (patch) => set({ search: { ...get().search, ...patch } }),
  setSearchRanges: (patch) => set({ searchRanges: { ...get().searchRanges, ...patch } }),
  patchField: (patch) => set({ field: { ...get().field, ...patch } }),
}));

/** Persist the session specs (debounced) whenever they change. */
let saveTimer: ReturnType<typeof setTimeout> | null = null;
useStationExplorerStore.subscribe((s) => {
  if (s.status !== "ready") return;
  if (saveTimer) clearTimeout(saveTimer);
  saveTimer = setTimeout(() => {
    saveSession({
      design: s.design,
      policy: s.policy,
      targetId: s.targetId,
      sensor: s.sensor,
      volume: s.volume,
      pose: s.pose,
      sampleGrid: s.sampleGrid,
      selectedCameraId: s.selectedCameraId,
      mapKind: s.mapKind,
      mapRender: s.mapRender,
      mapDots: s.mapDots,
      mainView: s.mainView,
      view3d: s.view3d,
      railTab: s.railTab,
      panelTab: s.panelTab,
      compare: s.compare,
      layers: s.layers,
      pins: s.pins,
      searchRanges: s.searchRanges,
      powerOverride: s.powerOverride,
    });
  }, 400);
});
