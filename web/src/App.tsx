import { useEffect } from "react";
import { Tabs, Toaster, TooltipProvider, initTheme } from "@vitavision/ui";
import { AppShell, NavRail, NavRailItem, StatusBar } from "@vitavision/workbench";
import { Activity, Aperture, GitCompare, Grid2x2, Layers, Sliders, Sun } from "lucide-react";
import { CameraSynthPanel } from "./components/CameraSynthPanel";
import { ComparePanel } from "./components/ComparePanel";
import { FleetPanel } from "./components/FleetPanel";
import { IrradiancePanel } from "./components/IrradiancePanel";
import { OptimizePanel } from "./components/OptimizePanel";
import { SceneControls } from "./components/SceneControls";
import { SurfaceChartsPanel } from "./components/SurfaceChartsPanel";
import { SurfaceControls } from "./components/SurfaceControls";
import { SurfaceGoniometer3D } from "./components/SurfaceGoniometer3D";
import { DesignMain } from "./components/station/design/main/DesignMain";
import { DesignPanel } from "./components/station/design/panel/DesignPanel";
import { useDesignStatus } from "./components/station/design/useDesignStatus";
import { StationMain } from "./components/station/main/StationMain";
import { StationPanel } from "./components/station/panel/StationPanel";
import { StationRail } from "./components/station/rail/StationRail";
import { useStationInit, useStationStatus } from "./components/station/useStationStatus";
import { SweepPanel } from "./components/SweepPanel";
import { Toolbar } from "./components/Toolbar";
import { Viewport3D } from "./components/Viewport3D";
import { useCalibLightStore, type WorkspaceTab } from "./store/useCalibLightStore";
import { useStationDocStore } from "./store/useStationDocStore";

export function App() {
  const init = useCalibLightStore((s) => s.init);
  const irrData = useCalibLightStore((s) => s.irradianceData);
  const renderData = useCalibLightStore((s) => s.renderData);
  const surfaceEval = useCalibLightStore((s) => s.surfaceEval);
  const surfaceMaterial = useCalibLightStore((s) => s.surfaceMaterial);
  const workspaceTab = useCalibLightStore((s) => s.workspaceTab);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);
  const analysisTab = useCalibLightStore((s) => s.analysisTab);
  const setAnalysisTab = useCalibLightStore((s) => s.setAnalysisTab);

  useEffect(() => {
    initTheme();
    void init();
  }, [init]);

  const isSurfaceTab = workspaceTab === "surface";
  const isStationTab = workspaceTab === "station";
  const stationMode = useStationDocStore((s) => s.mode);
  const isDesign = isStationTab && stationMode === "design";
  useStationInit(isStationTab && !isDesign);
  const studyStatus = useStationStatus();
  const designStatus = useDesignStatus();
  const stationStatus = isDesign ? designStatus : studyStatus;

  const rightPanel = isDesign ? (
    <DesignPanel />
  ) : isStationTab ? (
    <StationPanel />
  ) : isSurfaceTab ? (
    <SurfaceChartsPanel />
  ) : (
    <div className="flex h-full flex-col overflow-hidden">
      <div className="shrink-0 border-b border-line px-3 py-2">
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
      <div className="min-h-0 flex-1 overflow-hidden">
        {analysisTab === "irradiance" ? <IrradiancePanel /> : <CameraSynthPanel />}
      </div>
    </div>
  );

  const mainSurface =
    workspaceTab === "studio" ? (
      <Viewport3D />
    ) : isDesign ? (
      <DesignMain />
    ) : isStationTab ? (
      <StationMain />
    ) : workspaceTab === "surface" ? (
      <SurfaceGoniometer3D />
    ) : workspaceTab === "sweep" ? (
      <SweepPanel />
    ) : workspaceTab === "fleet" ? (
      <FleetPanel />
    ) : workspaceTab === "optimize" ? (
      <OptimizePanel />
    ) : (
      <ComparePanel />
    );

  const statusStart = isStationTab
    ? stationStatus.start
    : isSurfaceTab
    ? [
        {
          label: "Material",
          value: surfaceMaterial?.name,
        },
        {
          label: "Model",
          value: surfaceEval?.model_kind.replace("_", " "),
        },
      ]
    : [
        {
          label: "Power",
          value: irrData ? `${irrData.irradiance.total_optical_power_w.toFixed(2)} W` : undefined,
        },
        {
          label: "Mean E",
          value: irrData ? `${irrData.irradiance.summary.mean_w_m2.toFixed(1)} W/m²` : undefined,
        },
        {
          label: "Uniformity",
          value: irrData
            ? `${(irrData.irradiance.summary.uniformity_min_over_max * 100).toFixed(1)}%`
            : undefined,
        },
      ];

  const statusEnd = isStationTab
    ? stationStatus.end
    : isSurfaceTab
    ? [
        {
          label: "Contrast",
          value: surfaceEval
            ? `${(surfaceEval.current_point.michelson_contrast * 100).toFixed(1)}%`
            : undefined,
        },
        {
          label: "Glare",
          value: surfaceEval
            ? `${(surfaceEval.current_point.glare_fraction_white * 100).toFixed(1)}%`
            : undefined,
        },
        {
          label: "Parallax",
          value: surfaceEval ? `${surfaceEval.current_point.parallax_shift_um.toFixed(0)} µm` : undefined,
        },
      ]
    : [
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
      ];

  return (
    <TooltipProvider>
      <AppShell
        storageKey="calib-light-shell"
        leftSize={{ defaultSize: 320, minSize: 270, maxSize: 460, collapsible: true }}
        rightSize={{ defaultSize: 440, minSize: 320, maxSize: 720, collapsible: true }}
        header={<Toolbar />}
        rail={
          <NavRail
            value={workspaceTab}
            onValueChange={(v) => setWorkspaceTab(v as WorkspaceTab)}
          >
            <NavRailItem value="studio" label="Studio" icon={<Sun className="size-4" />} />
            <NavRailItem value="station" label="Station" icon={<Aperture className="size-4" />} />
            <NavRailItem value="surface" label="Surface" icon={<Layers className="size-4" />} />
            <NavRailItem value="sweep" label="Sweep" icon={<Activity className="size-4" />} />
            <NavRailItem value="fleet" label="Fleet" icon={<Grid2x2 className="size-4" />} />
            <NavRailItem value="optimize" label="Optimize" icon={<Sliders className="size-4" />} />
            <NavRailItem value="compare" label="Compare" icon={<GitCompare className="size-4" />} />
          </NavRail>
        }
        left={
          <div className="h-full overflow-hidden">
            {isStationTab ? <StationRail /> : isSurfaceTab ? <SurfaceControls /> : <SceneControls />}
          </div>
        }
        main={mainSurface}
        right={rightPanel}
        bottom={<StatusBar start={statusStart} end={statusEnd} />}
      />
      <Toaster />
    </TooltipProvider>
  );
}

export default App;
