import { useEffect, useState } from "react";
import {
  Badge,
  Button,
  Dialog,
  Field,
  Input,
  NumberInput,
  Section,
  toast,
} from "@vitavision/ui";
import { Copy, Plus, Save, Trash2, Wrench } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { RigTopology } from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";

interface PresetManagerDialogProps {
  open: boolean;
  onOpenChange: (open: boolean) => void;
}

export function PresetManagerDialog({ open, onOpenChange }: PresetManagerDialogProps) {
  const presets = useCalibLightStore((s) => s.presets);
  const customPresets = useCalibLightStore((s) => s.customPresets);
  const activePresetId = useCalibLightStore((s) => s.activePresetId);
  const scene = useCalibLightStore((s) => s.scene);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const loadPreset = useCalibLightStore((s) => s.loadPreset);
  const saveCustomPreset = useCalibLightStore((s) => s.saveCustomPreset);
  const updateCustomPreset = useCalibLightStore((s) => s.updateCustomPreset);
  const deleteCustomPreset = useCalibLightStore((s) => s.deleteCustomPreset);

  const [editName, setEditName] = useState("");
  const [editDesc, setEditDesc] = useState("");
  const [topology, setTopology] = useState<RigTopology>("circular_ring");
  const [camCount, setCamCount] = useState(3);
  const [radiusMm, setRadiusMm] = useState(65);
  const [aimZMm, setAimZMm] = useState(250);
  const [sensor, setSensor] = useState<"imx287" | "imx265">("imx287");
  const [focalMm, setFocalMm] = useState(8.0);
  const [fNum, setFNum] = useState(4.0);
  const [tiltDeg, setTiltDeg] = useState(0.0);
  const [bandpassChoice, setBandpassChoice] = useState("none");
  const [buildingRig, setBuildingRig] = useState(false);

  useEffect(() => {
    if (!open || !scene) return;
    setEditName(scene.name);
    setEditDesc(scene.description);
    const n = scene.rig.cameras.length;
    setTopology(n <= 1 ? "mono" : n === 2 ? "stereo" : "circular_ring");
    setCamCount(n);
    const c0 = scene.rig.cameras[0];
    if (c0) {
      setSensor(c0.width_px > 1000 ? "imx265" : "imx287");
      setFocalMm(Number(c0.focal_length_mm.value.toFixed(1)));
      setFNum(Number(c0.f_number.value.toFixed(1)));
      setTiltDeg(
        c0.sensor_tilt.kind === "scheimpflug"
          ? Number(((c0.sensor_tilt.tilt_y_rad * 180) / Math.PI).toFixed(1))
          : 0,
      );
      setBandpassChoice(c0.filter.kind === "bandpass" ? String(c0.filter.center_nm) : "none");
    }
    setAimZMm(Math.round(scene.active_pose.translation[2] * 1000));
  }, [open, scene]);

  if (!scene) return null;

  const isCustomActive = customPresets.some((c) => c.id === activePresetId);
  const activeBuiltin = presets.find((p) => p.id === activePresetId);

  const handleRebuildRig = async () => {
    setBuildingRig(true);
    try {
      const c0 = scene.rig.cameras[0];
      const rig = await api.generateRig({
        name: editName.trim() || scene.rig.name,
        topology,
        camera_count: camCount,
        radius_or_baseline_m: radiusMm / 1000,
        aim_z_m: aimZMm / 1000,
        sensor,
        focal_length_mm: focalMm,
        f_number: fNum,
        scheimpflug_tilt_deg: tiltDeg,
        bandpass_nm: bandpassChoice === "none" ? null : Number(bandpassChoice),
        exposure_ms: c0?.exposure_ms ?? 1.0,
      });
      updateScene(
        (prev) => ({
          ...prev,
          name: editName.trim() || prev.name,
          description: editDesc,
          rig,
          active_pose: {
            ...prev.active_pose,
            translation: [0, 0, aimZMm / 1000],
          },
        }),
        true,
      );
      toast({ title: `Rebuilt ${rig.cameras.length}-camera rig`, tone: "success" });
    } catch (err) {
      toast({
        title: "Failed to build rig",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    } finally {
      setBuildingRig(false);
    }
  };

  return (
    <Dialog
      open={open}
      onOpenChange={onOpenChange}
      title="Hardware Presets & Rig Editor"
      description="Inspect preset hardware specs, edit rig geometry, or save custom device presets (available to Studio and Multi-Device Fleet)."
      className="max-w-4xl"
    >
      <div className="grid grid-cols-1 gap-4 md:grid-cols-2">
        {/* Left column: Built-in + Custom preset catalog */}
        <div className="flex flex-col gap-3">
          <Section title="Built-in Reference Rigs">
            <div className="flex flex-col gap-1.5">
              {presets.map((p) => {
                const active = p.id === activePresetId;
                return (
                  <button
                    key={p.id}
                    type="button"
                    onClick={() => void loadPreset(p.id)}
                    className={`flex flex-col gap-1 rounded-control border p-2 text-left transition-colors ${
                      active
                        ? "border-signal bg-signal/10"
                        : "border-line bg-ground/60 hover:border-fg-muted/50"
                    }`}
                  >
                    <div className="flex items-center justify-between gap-2">
                      <span className="text-xs font-semibold text-fg">{p.name}</span>
                      <div className="flex flex-wrap gap-1">
                        {p.tags.map((t) => (
                          <Badge key={t} tone={t === "Scheimpflug" ? "info" : "neutral"}>
                            {t}
                          </Badge>
                        ))}
                      </div>
                    </div>
                    <p className="text-[11px] leading-snug text-fg-muted">{p.description}</p>
                    <div className="font-mono text-[10px] text-fg-muted">
                      {p.sensor_summary} · {p.lens_summary} · Z {p.working_distance_mm[0].toFixed(0)}–
                      {p.working_distance_mm[1].toFixed(0)} mm
                    </div>
                    <div className="font-mono text-[10px] text-fg-muted">{p.target_summary}</div>
                  </button>
                );
              })}
            </div>
          </Section>

          <Section
            title="Custom Saved Rigs"
            actions={
              <Button
                size="sm"
                variant="secondary"
                onClick={() => {
                  const name = editName.trim() || `${scene.name} (Copy)`;
                  saveCustomPreset(name, editDesc, scene);
                }}
              >
                <Plus className="size-3.5" />
                Save Current
              </Button>
            }
          >
            {customPresets.length === 0 ? (
              <div className="rounded-control border border-dashed border-line px-3 py-3 text-center text-xs text-fg-muted">
                No custom presets saved yet. Edit or build a rig on the right and save it here.
              </div>
            ) : (
              <div className="flex flex-col gap-1.5">
                {customPresets.map((c) => {
                  const active = c.id === activePresetId;
                  return (
                    <div
                      key={c.id}
                      className={`flex items-center justify-between gap-2 rounded-control border p-2 ${
                        active ? "border-signal bg-signal/10" : "border-line bg-ground/60"
                      }`}
                    >
                      <button
                        type="button"
                        onClick={() => void loadPreset(c.id)}
                        className="min-w-0 flex-1 text-left"
                      >
                        <div className="truncate text-xs font-semibold text-fg">{c.name}</div>
                        <div className="truncate text-[11px] text-fg-muted">
                          {c.scene.rig.cameras.length} cam · {c.description || "Custom setup"}
                        </div>
                      </button>
                      <Button
                        size="sm"
                        variant="ghost"
                        title="Delete custom preset"
                        onClick={() => deleteCustomPreset(c.id)}
                      >
                        <Trash2 className="size-3.5" />
                      </Button>
                    </div>
                  );
                })}
              </div>
            )}
          </Section>
        </div>

        {/* Right column: Edit active preset metadata + parametric rig builder */}
        <div className="flex flex-col gap-3">
          <Section
            title="Active Preset Details"
            actions={
              activeBuiltin ? <Badge tone="neutral">Built-in</Badge> : <Badge tone="info">Custom</Badge>
            }
          >
            <div className="flex flex-col gap-2">
              <Field label="Setup Name">
                <Input
                  value={editName}
                  onChange={(e) => setEditName(e.target.value)}
                  placeholder="Device setup name"
                />
              </Field>
              <Field label="Notes / Explanation">
                <Input
                  value={editDesc}
                  onChange={(e) => setEditDesc(e.target.value)}
                  placeholder="Sensor, lens, working envelope, and target notes"
                />
              </Field>
              <div className="flex flex-wrap gap-1.5 pt-1">
                <Button
                  size="sm"
                  variant="secondary"
                  onClick={() => {
                    updateScene(
                      (prev) => ({
                        ...prev,
                        name: editName.trim() || prev.name,
                        description: editDesc,
                      }),
                      false,
                    );
                    if (isCustomActive) {
                      updateCustomPreset(activePresetId, editName.trim() || scene.name, editDesc, {
                        ...scene,
                        name: editName.trim() || scene.name,
                        description: editDesc,
                      });
                    } else {
                      toast({ title: "Updated active scene name & notes", tone: "success" });
                    }
                  }}
                >
                  <Save className="size-3.5" />
                  {isCustomActive ? "Update Preset" : "Apply Notes"}
                </Button>
                <Button
                  size="sm"
                  variant="primary"
                  onClick={() =>
                    saveCustomPreset(
                      editName.trim() ? `${editName.trim()}${isCustomActive ? " (Copy)" : ""}` : "Custom Rig",
                      editDesc,
                      scene,
                    )
                  }
                >
                  <Copy className="size-3.5" />
                  Save as New Preset
                </Button>
              </div>
            </div>
          </Section>

          <Section title="Parametric Camera Rig Builder" hint="Regenerates camera poses & optics">
            <div className="flex flex-col gap-2">
              <Field label="Rig Topology">
                <ChoiceGroup
                  columns={3}
                  ariaLabel="Rig topology"
                  value={topology}
                  onValueChange={setTopology}
                  options={[
                    { value: "mono", label: "Mono" },
                    { value: "stereo", label: "Stereo" },
                    { value: "circular_ring", label: "Ring" },
                  ]}
                />
              </Field>

              <Field label="Sensor Template">
                <ChoiceGroup
                  columns={2}
                  ariaLabel="Sensor template"
                  value={sensor}
                  onValueChange={(s) => {
                    setSensor(s);
                    setFocalMm(s === "imx265" ? 50.0 : 8.0);
                  }}
                  options={[
                    { value: "imx287", label: "IMX287 (720×540, 6.9 µm)" },
                    { value: "imx265", label: "IMX265 (2048×1536, 3.45 µm)" },
                  ]}
                />
              </Field>

              <div className="grid grid-cols-3 gap-1.5">
                {topology === "circular_ring" && (
                  <Field label="Cameras">
                    <NumberInput
                      value={camCount}
                      min={2}
                      max={12}
                      onValueChange={(v) => v !== null && setCamCount(Math.max(2, Math.round(v)))}
                    />
                  </Field>
                )}
                {topology !== "mono" && (
                  <Field label={topology === "stereo" ? "Baseline (mm)" : "Ring R (mm)"}>
                    <NumberInput
                      value={radiusMm}
                      min={15}
                      max={400}
                      step={5}
                      onValueChange={(v) => v !== null && setRadiusMm(v)}
                    />
                  </Field>
                )}
                <Field label="Aim Z (mm)">
                  <NumberInput
                    value={aimZMm}
                    min={60}
                    max={1500}
                    step={10}
                    onValueChange={(v) => v !== null && setAimZMm(v)}
                  />
                </Field>
                <Field label="Focal (mm)">
                  <NumberInput
                    value={focalMm}
                    min={2}
                    max={150}
                    step={0.5}
                    onValueChange={(v) => v !== null && setFocalMm(v)}
                  />
                </Field>
                <Field label="f-number">
                  <NumberInput
                    value={fNum}
                    min={1.4}
                    max={16}
                    step={0.2}
                    onValueChange={(v) => v !== null && setFNum(v)}
                  />
                </Field>
                <Field label="Tilt τy (°)">
                  <NumberInput
                    value={tiltDeg}
                    min={-25}
                    max={25}
                    step={0.5}
                    onValueChange={(v) => v !== null && setTiltDeg(v)}
                  />
                </Field>
              </div>

              <Field label="Bandpass Filter (nm)">
                <ChoiceGroup
                  columns={5}
                  ariaLabel="Rig bandpass filter"
                  value={bandpassChoice}
                  onValueChange={setBandpassChoice}
                  options={[
                    { value: "none", label: "Off" },
                    { value: "405", label: "405" },
                    { value: "525", label: "525" },
                    { value: "630", label: "630" },
                    { value: "850", label: "850" },
                  ]}
                />
              </Field>

              <Button onClick={() => void handleRebuildRig()} disabled={buildingRig}>
                <Wrench className="size-3.5" />
                {buildingRig ? "Building Rig…" : "Apply Rig Geometry to Studio"}
              </Button>
            </div>
          </Section>
        </div>
      </div>
    </Dialog>
  );
}
