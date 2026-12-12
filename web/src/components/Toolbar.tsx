import { useRef, useState } from "react";
import { Button, Dialog, Field, SegmentedControl, ThemeToggle, toast } from "@vitavision/ui";
import { Download, FolderOpen, Upload } from "lucide-react";
import { api } from "../api/client";
import { upgradeLegacyScene } from "../api/legacy";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { SceneConfig } from "../types/api";

export function Toolbar() {
  const scene = useCalibLightStore((s) => s.scene);
  const setScene = useCalibLightStore((s) => s.setScene);
  const sceneFileRef = useRef<HTMLInputElement>(null);
  const importFileRef = useRef<HTMLInputElement>(null);
  const [importOpen, setImportOpen] = useState(false);
  const [sensorTemplate, setSensorTemplate] = useState<"imx287" | "imx265">("imx287");
  const [importing, setImporting] = useState(false);

  const handleSaveScene = () => {
    if (!scene) return;
    const blob = new Blob([JSON.stringify(scene, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${scene.name.toLowerCase().replace(/[^a-z0-9]+/g, "_")}.scene.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleLoadScene = async (file: File | undefined) => {
    if (!file) return;
    try {
      const text = await file.text();
      const raw = JSON.parse(text) as SceneConfig;
      if (!raw.rig?.cameras || !raw.lighting?.sources) {
        throw new Error("File does not look like a CalibLight SceneConfig");
      }
      const parsed = upgradeLegacyScene(raw);
      setScene(parsed, true);
      toast({ title: `Loaded scene: ${parsed.name}`, tone: "success" });
    } catch (err) {
      toast({
        title: "Failed to load scene JSON",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const handleImportRig = async (file: File | undefined) => {
    if (!file || !scene) return;
    setImporting(true);
    try {
      const text = await file.text();
      const imported = await api.importCalibrationRs(text, sensorTemplate);
      const next: SceneConfig = {
        ...scene,
        name: imported.rig.name,
        rig: imported.rig,
        ...(imported.poses.length > 0
          ? {
              active_pose: imported.poses[0]!.pose,
              pose_sweep: { kind: "explicit", poses: imported.poses },
            }
          : {}),
      };
      setScene(next, true);
      setImportOpen(false);
      toast({
        title: `Imported ${imported.rig.cameras.length} calibrated camera(s)`,
        description:
          imported.warnings.length > 0
            ? imported.warnings[0]
            : `${imported.poses.length} pose(s) loaded locally`,
        tone: imported.warnings.length > 0 ? "warn" : "success",
      });
    } catch (err) {
      toast({
        title: "Rig import failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    } finally {
      setImporting(false);
    }
  };

  return (
    <div className="flex h-11 items-center justify-between border-b border-line bg-surface px-3">
      <div className="flex items-center gap-2.5">
        <span className="font-mono text-sm font-semibold tracking-tight text-fg">
          CalibLight
        </span>
        {scene && <span className="hidden text-xs text-fg-muted sm:inline">{scene.name}</span>}
      </div>

      <div className="flex items-center gap-1.5">
        <input
          ref={sceneFileRef}
          type="file"
          accept=".json,application/json"
          className="hidden"
          onChange={(e) => {
            void handleLoadScene(e.target.files?.[0]);
            e.target.value = "";
          }}
        />
        <Button size="sm" variant="secondary" onClick={() => sceneFileRef.current?.click()}>
          <FolderOpen className="size-3.5" />
          Load
        </Button>
        <Button size="sm" variant="secondary" onClick={handleSaveScene} disabled={!scene}>
          <Download className="size-3.5" />
          Save
        </Button>
        <Button size="sm" variant="secondary" onClick={() => setImportOpen(true)} disabled={!scene}>
          <Upload className="size-3.5" />
          Import Rig
        </Button>
        <ThemeToggle />
      </div>

      <Dialog
        open={importOpen}
        onOpenChange={setImportOpen}
        title="Import vision-calibration Export"
        description="Load local calibrated cameras, Scheimpflug tilt, extrinsics, and target poses without saving private data to disk."
      >
        <div className="flex flex-col gap-3">
          <Field label="Sensor Radiometric Template">
            <SegmentedControl
              value={sensorTemplate}
              onValueChange={(v) => {
                if (v === "imx287" || v === "imx265") setSensorTemplate(v);
              }}
              options={[
                { value: "imx287", label: "IMX287 (6.9 µm, 720×540)" },
                { value: "imx265", label: "IMX265 (3.45 µm, 2048×1536)" },
              ]}
              aria-label="Sensor radiometric template"
            />
          </Field>
          <input
            ref={importFileRef}
            type="file"
            accept=".json,application/json"
            className="hidden"
            onChange={(e) => {
              void handleImportRig(e.target.files?.[0]);
              e.target.value = "";
            }}
          />
          <Button onClick={() => importFileRef.current?.click()} disabled={importing}>
            <Upload className="size-3.5" />
            {importing ? "Importing…" : "Choose Export JSON File…"}
          </Button>
        </div>
      </Dialog>
    </div>
  );
}
