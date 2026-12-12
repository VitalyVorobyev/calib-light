import { toast } from "@vitavision/ui";
import { api } from "../../../api/client";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import {
  useStationExplorerStore,
  type StudyContext,
  type StudyEntry,
} from "../../../store/useStationExplorerStore";
import type { DefaultCandidate, JobStatus, StationStudySpec, StudyCandidate } from "../../../types/api";
import { candidateGroup, candidateLabel, designKey, resolveDesign } from "./design";
import { buildPolicy, policySpecLabel, studyPolicyLabel } from "./policy";
import { powerModelOf } from "./power";
import { samplerFor, sensorSelection, studioRigInput, volumeShape } from "./request";

const POLL_MS = 600;
const isActive = (s: JobStatus) => s.state === "running" || s.state === "cancelling";
const message = (err: unknown) => (err instanceof Error ? err.message : String(err));

/** Poll a job until it leaves `running`/`cancelling`, or until `alive()` turns false. */
async function poll<T extends JobStatus>(
  fetchStatus: () => Promise<T>,
  onUpdate: (s: T) => void,
  alive: () => boolean,
): Promise<T | null> {
  for (;;) {
    await new Promise((r) => setTimeout(r, POLL_MS));
    if (!alive()) return null;
    const s = await fetchStatus();
    if (!alive()) return null;
    onUpdate(s);
    if (!isActive(s)) return s;
  }
}

const store = () => useStationExplorerStore.getState();

interface SharedSpec {
  spec: Partial<StationStudySpec>;
  rigInputs: ReturnType<typeof studioRigInput>[];
  context: StudyContext;
}

/** Targets, sensors, volume and sampler shared by the study and the search. */
function sharedSpec(): SharedSpec | null {
  const s = store();
  const d = s.defaults;
  const target = d?.targets.find((t) => t.id === s.targetId);
  if (!d || !target) return null;
  const scene = useCalibLightStore.getState().scene;
  const sensor = sensorSelection(s.sensor, scene);
  if (!sensor) return null;
  const quadrature = s.design.quadrature ? { ...d.spec.quadrature, ...s.design.quadrature } : d.spec.quadrature;
  const power = powerModelOf(d, s.powerOverride);
  return {
    context: { targetId: s.targetId, sensorKind: s.sensor, sensor, volume: { ...s.volume }, quadrature, power },
    spec: {
      volume: volumeShape(s.volume),
      sampler: samplerFor(d, s.volume),
      targets: [target],
      quadrature,
      power,
      ...(s.sensor === "studio" ? { generic_sensor: null, rigs: [] } : {}),
    },
    rigInputs: s.sensor === "studio" && scene ? [studioRigInput(scene)] : [],
  };
}

/** The (design, policy) entries of a study: the current design, the pins and, optionally, the references. */
function studyEntries(): { entries: StudyEntry[]; candidates: StudyCandidate[] } {
  const s = store();
  const d = s.defaults!;
  const slots = [
    { key: "current", label: "Current", pin: { design: s.design, policy: s.policy } },
    ...(["A", "B"] as const).flatMap((k) => (s.pins[k] ? [{ key: k, label: k, pin: s.pins[k] }] : [])),
  ];
  // One study candidate per design; a second policy with a label the design already carries
  // (labels are unique per candidate) gets a candidate of its own.
  const candidates: StudyCandidate[] = [];
  const entries: StudyEntry[] = [];
  const entryDesign = new Map<string, string>();
  for (const slot of slots) {
    const design = resolveDesign(d, slot.pin.design);
    if (!design) continue;
    const policy = buildPolicy(d, slot.pin.policy);
    const label = studyPolicyLabel(policy);
    const dk = designKey(design);
    // The same design and policy spec in two slots is studied once.
    const same = entries.find(
      (e) => entryDesign.get(e.key) === dk && JSON.stringify(e.pin?.policy) === JSON.stringify(slot.pin.policy),
    );
    if (same) {
      same.label = `${same.label}+${slot.label}`;
      continue;
    }
    let cand = candidates.find(
      (c) => designKey(c.design) === dk && !c.policies.some((p) => studyPolicyLabel(p) === label),
    );
    if (!cand) {
      cand = { id: `${slot.key}_${design.id}`, group: "explorer", design, policies: [] };
      candidates.push(cand);
    }
    cand.policies.push(policy);
    entryDesign.set(slot.key, dk);
    entries.push({
      key: slot.key,
      label: slot.label,
      candidateId: cand.id,
      policy,
      policyLabel: label,
      reference: false,
      pin: structuredClone(slot.pin),
      title: `${design.id} · ${policySpecLabel(slot.pin.policy)}`,
    });
  }
  if (s.study.includeReferences) {
    const nominal = d.candidate_sets.find((c) => c.set === "nominal")?.candidate_ids ?? [];
    for (const c of d.candidates.filter((c) => nominal.includes(c.id) && candidateGroup(c) !== "table")) {
      candidates.push(c);
      c.policies.forEach((p, i) => {
        const label = (c as DefaultCandidate).policy_labels?.[i] ?? studyPolicyLabel(p);
        entries.push({
          key: `ref:${c.id}:${label}`,
          // A reference is studied under each of its policies: the label names both.
          label: `${candidateLabel(c)} · ${label}`,
          candidateId: c.id,
          policy: p,
          policyLabel: label,
          reference: true,
          pin: null,
          title: c.id,
        });
      });
    }
  }
  return { entries, candidates };
}

let studyGeneration = 0;

export async function startStudy(): Promise<void> {
  const shared = sharedSpec();
  if (!shared) {
    toast({ title: "Study needs a target and a sensor", tone: "error" });
    return;
  }
  const { entries, candidates } = studyEntries();
  const gen = ++studyGeneration;
  const s = store();
  s.patchStudy({
    entries,
    context: shared.context,
    summary: null,
    error: null,
    poseRows: {},
    targetId: s.targetId,
    selectedEntryKey: "current",
  });
  try {
    const status = await api.startStationStudy({
      spec: { ...shared.spec, candidates },
      rig_inputs: shared.rigInputs,
    });
    store().patchStudy({ status });
    const done = await poll(
      () => api.getStationStudyStatus(status.job_id),
      (st) => store().patchStudy({ status: st }),
      () => gen === studyGeneration,
    );
    if (!done) return;
    if (done.result) {
      store().patchStudy({ summary: done.result });
      void loadPoseRows("current");
    }
    if (done.state === "failed") store().patchStudy({ error: done.error ?? "Study failed" });
  } catch (err) {
    if (gen === studyGeneration) store().patchStudy({ error: message(err) });
  }
}

export async function cancelStudy(): Promise<void> {
  const id = store().study.status?.job_id;
  if (!id) return;
  try {
    store().patchStudy({ status: await api.cancelStationStudy(id) });
  } catch (err) {
    store().patchStudy({ error: message(err) });
  }
}

/** Fetch (once) the per-pose rows of a study entry: worst poses and stratum jumps read them. */
export async function loadPoseRows(entryKey: string): Promise<void> {
  const { study } = store();
  const entry = study.entries.find((e) => e.key === entryKey);
  const jobId = study.status?.job_id;
  const rig = study.summary?.sensor_ids[0];
  if (!entry || !jobId || !rig || !study.targetId) return;
  if (study.poseRows[entryKey]?.state === "ready" || study.poseRows[entryKey]?.state === "loading") return;
  const put = (v: (typeof study.poseRows)[string]) =>
    store().patchStudy({ poseRows: { ...store().study.poseRows, [entryKey]: v } });
  put({ state: "loading" });
  try {
    const data = await api.getStationStudyPoses(jobId, {
      candidate: entry.candidateId,
      policy: entry.policyLabel,
      target: study.targetId,
      rig,
    });
    put({ state: "ready", data });
  } catch (err) {
    put({ state: "error", error: message(err) });
  }
}

let searchGeneration = 0;

export async function startSearch(): Promise<void> {
  const shared = sharedSpec();
  if (!shared) {
    toast({ title: "Search needs a target and a sensor", tone: "error" });
    return;
  }
  const s = store();
  const d = s.defaults!;
  const r = s.searchRanges;
  const gen = ++searchGeneration;
  s.patchSearch({ result: null, error: null });
  try {
    const status = await api.startFlatTableSearch({
      spec: shared.spec,
      search: {
        ...d.flat_table_search,
        n_sectors: r.nSectors,
        n_rings: r.nRings,
        outer_radii_m: r.outerRadiiM,
        margins_deg: r.marginsDeg,
        max_evals: r.maxEvals,
        n_finalists: r.nFinalists,
      },
      rig_inputs: shared.rigInputs,
    });
    store().patchSearch({ status });
    const done = await poll(
      () => api.getFlatTableSearchStatus(status.job_id),
      (st) => store().patchSearch({ status: st }),
      () => gen === searchGeneration,
    );
    if (!done) return;
    if (done.result) store().patchSearch({ result: done.result });
    if (done.state === "failed") store().patchSearch({ error: done.error ?? "Search failed" });
  } catch (err) {
    if (gen === searchGeneration) store().patchSearch({ error: message(err) });
  }
}

export async function cancelSearch(): Promise<void> {
  const id = store().search.status?.job_id;
  if (!id) return;
  try {
    store().patchSearch({ status: await api.cancelFlatTableSearch(id) });
  } catch (err) {
    store().patchSearch({ error: message(err) });
  }
}

export { isActive as isJobActive };
