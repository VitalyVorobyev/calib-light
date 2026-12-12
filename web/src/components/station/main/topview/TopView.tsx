import { useCallback, useLayoutEffect, useRef, useState } from "react";
import { useStationExplorerStore } from "../../../../store/useStationExplorerStore";
import { AzimuthTicks, ScaleBar, VolumeRings } from "./Decorations";
import { FootprintLayer, SensorLayer, TargetProjection } from "./OverlayLayers";
import { TableDefs, TableLayer } from "./TableLayer";
import { CellReadout, TopViewLegend } from "./TopViewChrome";
import { useTopViewModel } from "./useTopViewModel";

/** CSS pixels kept outside the content for the azimuth ticks and their labels. */
const MARGIN_PX = 46;

function useSize<T extends HTMLElement>() {
  const ref = useRef<T>(null);
  const [size, setSize] = useState({ w: 0, h: 0 });
  useLayoutEffect(() => {
    const el = ref.current;
    if (!el) return;
    const ro = new ResizeObserver(([e]) => {
      if (e) setSize({ w: e.contentRect.width, h: e.contentRect.height });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);
  return [ref, size] as const;
}

/**
 * The primary instrument: the table to scale, seen from above (+X right, +Y up). Cells are lit or
 * hatched by the current mask, specular footprints are outlined per camera, and the target is
 * projected straight down onto the table plane.
 */
export function TopView() {
  const model = useTopViewModel();
  const layers = useStationExplorerStore((s) => s.layers);
  const volume = useStationExplorerStore((s) => s.volume);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const selectCamera = useStationExplorerStore((s) => s.selectCamera);
  const [ref, size] = useSize<HTMLDivElement>();
  const [hovered, setHovered] = useState<number | null>(null);
  const [pointer, setPointer] = useState<{ x: number; y: number } | null>(null);
  const onHover = useCallback((i: number | null) => setHovered(i), []);

  const m = Math.min(size.w, size.h);
  const ready = model && m > 2 * MARGIN_PX + 40;
  const viewR = ready ? model.extentM / (1 - (2 * MARGIN_PX) / m) : 1;
  const px = ready ? (2 * viewR) / m : 0.001;
  const hoveredCell = hovered !== null ? model?.cells[hovered] ?? null : null;
  const nOn = model?.cells.filter((c) => c.state !== "off").length ?? 0;

  return (
    <div
      ref={ref}
      className="relative h-full w-full overflow-hidden bg-ground"
      onPointerMove={(e) => {
        const r = e.currentTarget.getBoundingClientRect();
        setPointer({ x: e.clientX - r.left, y: e.clientY - r.top });
      }}
      onPointerLeave={() => setPointer(null)}
    >
      {ready && (
        <svg
          className="absolute inset-0 h-full w-full select-none"
          viewBox={`${-viewR} ${-viewR} ${2 * viewR} ${2 * viewR}`}
          preserveAspectRatio="xMidYMid meet"
          role="group"
          aria-label={`Top view of the table: ${nOn} of ${model.cells.length} channels ON at pose ${model.resp.pose.id}`}
        >
          <TableDefs px={px} />
          <AzimuthTicks radiusM={model.extentM} px={px} />
          <TableLayer model={model} hovered={hovered} onHover={onHover} px={px} />
          {(layers.footprints || layers.hits) && (
            <FootprintLayer
              model={model}
              selected={selected}
              showOutlines={layers.footprints}
              showHits={layers.hits}
              px={px}
            />
          )}
          {layers.volume && <VolumeRings volume={volume} radiusAtPoseM={model.volumeRadiusM} />}
          <SensorLayer model={model} selected={selected} onSelect={selectCamera} px={px} />
          <TargetProjection model={model} showGrid={layers.targetGrid} px={px} />
          <ScaleBar viewR={viewR} px={px} />
        </svg>
      )}
      {model && <TopViewLegend model={model} />}
      {hoveredCell && pointer && model && (
        <CellReadout cell={hoveredCell} model={model} x={pointer.x} y={pointer.y} width={size.w} />
      )}
    </div>
  );
}
