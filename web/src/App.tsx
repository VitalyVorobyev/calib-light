import { useEffect } from "react";
import { Tabs, Toaster, TooltipProvider, initTheme } from "@vitavision/ui";
import { AppShell, NavRail, NavRailItem, StatusBar } from "@vitavision/workbench";
import { Activity, GitCompare, Sun } from "lucide-react";
import { CameraSynthPanel } from "./components/CameraSynthPanel";
import { ComparePanel } from "./components/ComparePanel";
import { IrradiancePanel } from "./components/IrradiancePanel";
import { SceneControls } from "./components/SceneControls";
import { SweepPanel } from "./components/SweepPanel";
import { Toolbar } from "./components/Toolbar";
import { Viewport3D } from "./components/Viewport3D";
import { useCalibLightStore, type WorkspaceTab } from "./store/useCalibLightStore";

export function App() {
  const init = useCalibLightStore((s) => s.init);
  const irrData = useCalibLightStore((s) => s.irradianceData);
  const renderData = useCalibLightStore((s) => s.renderData);
  const workspaceTab = useCalibLightStore((s) => s.workspaceTab);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);
  const analysisTab = useCalibLightStore((s) => s.analysisTab);
  const setAnalysisTab = useCalibLightStore((s) => s.setAnalysisTab);

  useEffect(() => {
    initTheme();
    void init();
  }, [init]);

  const rightPanel = (
    <div className="flex h-full flex-col">
      <div className="border-b border-line px-3 py-2">
        <Tabs
          label="Analysis views"
          active={analysisTab}
          onSelect={setAnalysisTab}
          items={[
            { id: "irradiance", label: "Irradiance" },
            { id: "camera", label: "Camera & Detector" },
          ]}
        />
      </div>
      <div className="min-h-0 flex-1 overflow-y-auto">
        {analysisTab === "irradiance" ? <IrradiancePanel /> : <CameraSynthPanel />}
      </div>
    </div>
  );

  const mainSurface =
    workspaceTab === "studio" ? (
      <Viewport3D />
    ) : workspaceTab === "sweep" ? (
      <SweepPanel />
    ) : (
      <ComparePanel />
    );

  return (
    <TooltipProvider>
      <AppShell
        storageKey="calib-light-shell"
        leftSize={{ defaultSize: 320, minSize: 260, maxSize: 460, collapsible: true }}
        rightSize={{ defaultSize: 440, minSize: 320, maxSize: 720, collapsible: true }}
        header={<Toolbar />}
        rail={
          <NavRail
            value={workspaceTab}
            onValueChange={(v) => setWorkspaceTab(v as WorkspaceTab)}
          >
            <NavRailItem value="studio" label="Studio" icon={<Sun className="size-4" />} />
            <NavRailItem value="sweep" label="Sweep" icon={<Activity className="size-4" />} />
            <NavRailItem value="compare" label="Compare" icon={<GitCompare className="size-4" />} />
          </NavRail>
        }
        left={
          <div className="h-full overflow-y-auto">
            <SceneControls />
          </div>
        }
        main={mainSurface}
        right={rightPanel}
        bottom={
          <StatusBar
            start={[
              {
                label: "Power",
                value: irrData
                  ? `${irrData.irradiance.total_optical_power_w.toFixed(2)} W`
                  : undefined,
              },
              {
                label: "Mean E",
                value: irrData
                  ? `${irrData.irradiance.summary.mean_w_m2.toFixed(1)} W/m²`
                  : undefined,
              },
              {
                label: "Uniformity",
                value: irrData
                  ? `${(irrData.irradiance.summary.uniformity_min_over_max * 100).toFixed(1)}%`
                  : undefined,
              },
            ]}
            end={[
              {
                label: "Contrast",
                value: renderData
                  ? `${(renderData.metrics.michelson_contrast * 100).toFixed(1)}%`
                  : undefined,
              },
              {
                label: "Detector",
                value: renderData?.detector_eval
                  ? `${(renderData.detector_eval.detection_rate * 100).toFixed(0)}%${
                      renderData.detector_eval.rms_error_px !== null
                        ? ` (${renderData.detector_eval.rms_error_px.toFixed(2)} px)`
                        : ""
                    }`
                  : undefined,
              },
            ]}
          />
        }
      />
      <Toaster />
    </TooltipProvider>
  );
}

export default App;
