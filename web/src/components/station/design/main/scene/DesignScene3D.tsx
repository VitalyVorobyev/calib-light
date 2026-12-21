import { useEffect, useRef } from "react";
import { ContactShadows } from "@react-three/drei";
import { useThree } from "@react-three/fiber";
import { SceneCanvas } from "@vitavision/three-react";
import type { Pose3 } from "../../../../../types/api";
import type { RigView, StationDocView } from "../../../../../types/stationDoc";
import type { DesignOverlays, DesignViewPreset } from "../../../../../store/useStationDocStore";
import { headRadius, luminousSpan, type V3 } from "../../model/sceneGeometry";
import { EReader } from "./EReader";
import { LightTable } from "./LightTable";
import { BENCH_Z } from "./materials";
import { Frustums, LabelLayer, LabelProjector, MirrorRays, type SceneLabel, WorkingVolume } from "./Overlays";
import { SensorHead } from "./SensorHead";

/** The diffuser's emission at full radiance: 405 nm drawn as a light violet that still reads as light. */
const LIGHT_405 = "#8e7dff";

/** Opening eye and orbit target of each view (station frame, Z up, metres). */
export function viewOf(preset: DesignViewPreset, poseZ: number): { eye: V3; target: V3 } {
  switch (preset) {
    case "under":
      // Low over the luminous ring, looking up: the target's face, its pattern and the glow.
      return { eye: [0.27, -0.34, 0.024], target: [0, 0, poseZ * 0.62] };
    case "side":
      return { eye: [0.0, -1.8, 0.06], target: [0, 0, -0.02] };
    default:
      return { eye: [0.95, -1.12, 0.72], target: [0, 0, -0.03] };
  }
}

/** Moves the camera when the view changes (the canvas takes its eye only when it opens). */
function EyeOf({ eye }: { eye: V3 }) {
  const camera = useThree((s) => s.camera);
  const invalidate = useThree((s) => s.invalidate);
  const [x, y, z] = eye;
  useEffect(() => {
    camera.position.set(x, y, z);
    invalidate();
  }, [camera, invalidate, x, y, z]);
  return null;
}

/** Clipping planes (the cutaway) need the renderer's local clipping. */
function LocalClipping() {
  const gl = useThree((s) => s.gl);
  useEffect(() => {
    // oxlint-disable-next-line react/immutability -- the renderer is a three.js object, set in place
    gl.localClippingEnabled = true;
  }, [gl]);
  return null;
}

/**
 * Lights of the room and of the table: a soft key with shadows, a fill, and a hemisphere whose
 * lavender ground stands for the table's glow on everything facing down.
 */
function Lights() {
  return (
    <>
      <hemisphereLight args={["#f4f6fa", "#b9b3d9", 0.9]} position={[0, 0, 1]} />
      <directionalLight
        position={[0.9, -0.7, 1.8]}
        intensity={2.2}
        castShadow
        shadow-mapSize={[2048, 2048]}
        shadow-camera-left={-0.7}
        shadow-camera-right={0.7}
        shadow-camera-top={0.7}
        shadow-camera-bottom={-0.7}
        shadow-camera-near={0.5}
        shadow-camera-far={4}
        shadow-bias={-0.0004}
        shadow-normalBias={0.002}
        shadow-radius={4}
        shadow-blurSamples={10}
      />
      <directionalLight position={[-1.2, 0.8, 0.6]} intensity={0.6} />
      {/* The table's glow on the target's face: light from below, the diffuser's tint. */}
      <directionalLight position={[0, 0, -1]} color="#d4ccff" intensity={1.6} />
    </>
  );
}

/**
 * The station as hardware: the soft light table with its radiance profile, the sensor head with
 * the rig's cameras, the e-reader target at the chosen pose and, optionally, the working range,
 * the cameras' fields of view and the cover's mirror rays.
 */
export function DesignScene3D({
  doc,
  rig,
  pose,
  preset,
  overlays,
  poseLabel,
}: {
  doc: StationDocView;
  rig: RigView | null;
  pose: Pose3;
  preset: DesignViewPreset;
  overlays: DesignOverlays;
  poseLabel: string;
}) {
  const span = luminousSpan(doc.emitters) ?? { inner: 0.09, outer: 0.35 };
  const head = headRadius(rig);
  const hole = Math.max(span.inner, head + 0.002);
  const { eye, target } = viewOf(preset, pose.translation[2]);
  const range = rig?.levels?.working_range;
  const [, , pz] = pose.translation;
  const mm = (m: number) => Math.round(m * 1000);
  const taper = doc.emitters.find((e) => e.kind === "revolved");
  const tableText = [
    `luminous r ${mm(span.inner)}–${mm(span.outer)} mm`,
    ...(taper?.kind === "revolved"
      ? [taper.edge_taper_m[0] > 0 ? `${mm(taper.edge_taper_m[0])} mm soft edges` : "hard edges"]
      : []),
    `${doc.wavelength_nm.toFixed(0)} nm`,
  ].join(", ");
  const headText = rig ? `: ${rig.cameras.length} cameras, pupils in the table plane` : "";
  const targetText = `: e-reader, ${poseLabel}`;
  const rangeText = range ? `Working range ${mm(range.z_min_m)}–${mm(range.z_max_m)} mm` : "";
  const labelRefs = useRef<(HTMLDivElement | null)[]>([]);
  const labels: SceneLabel[] = [
    {
      key: "table",
      at: [span.outer * 0.72, -span.outer * 0.72, 0.012],
      content: (
        <>
          <b>Diffuser light table</b>
          <br />
          {tableText}
        </>
      ),
    },
    ...(rig
      ? [
          {
            key: "head",
            at: [-head * 0.2, -head * 1.05, -0.03] as V3,
            content: (
              <>
                <b>Sensor head</b>
                {headText}
              </>
            ),
          },
        ]
      : []),
    {
      key: "target",
      at: [-doc.panel.housing_m[0] * 0.55, 0, pz + 0.03],
      content: (
        <>
          <b>Target</b>
          {targetText}
        </>
      ),
    },
    ...(overlays.volume && range ? [{ key: "range", at: [0.15, 0.06, range.z_max_m] as V3, content: rangeText }] : []),
  ];

  return (
    <div className="relative h-full w-full">
      <SceneCanvas
        className="h-full w-full"
        eye={eye}
        target={target}
        fov={34}
        clip={[0.005, 20]}
        grid={0}
        lighting="none"
        shadows="soft"
        environment="room"
        environmentIntensity={0.35}
        toneMapping="neutral"
        exposure={1.0}
        background="#e4e6ea"
        label="Calibration station in 3D"
      >
        <EyeOf eye={eye} />
        <fog attach="fog" args={["#e4e6ea", 2.6, 7]} />
        <LocalClipping />
        <Lights />
        {/* The bench: a matte top that takes the shadows; the contact shadow lies on the breadboard. */}
        <mesh position={[0, 0, BENCH_Z]} receiveShadow>
          <planeGeometry args={[30, 30]} />
          <meshStandardMaterial color="#cfd2d6" roughness={0.92} metalness={0} />
        </mesh>
        <ContactShadows
          position={[0, 0, BENCH_Z + 0.0142]}
          rotation={[Math.PI / 2, 0, 0]}
          scale={0.9}
          far={0.4}
          blur={2.4}
          opacity={0.55}
          resolution={1024}
        />
        <LightTable
          emitters={doc.emitters}
          holeRadius={hole}
          luminousOuter={span.outer}
          colour={LIGHT_405}
          cutaway={overlays.cutaway}
        />
        {rig && <SensorHead rig={rig} radius={head} cutaway={overlays.cutaway} />}
        <EReader pose={pose} active={doc.panel.active_m} housing={doc.panel.housing_m} pattern={rig?.pattern} />
        {overlays.volume && range && <WorkingVolume range={range} />}
        {overlays.frustums && rig && <Frustums rig={rig} depth={pz} />}
        {overlays.mirrorRays && rig && (
          <MirrorRays rig={rig} pose={pose} active={doc.panel.active_m} tableRadius={span.outer + 0.028} />
        )}
        {overlays.labels && <LabelProjector points={labels.map((l) => l.at)} refs={labelRefs} />}
      </SceneCanvas>
      {overlays.labels && <LabelLayer labels={labels} refs={labelRefs} />}
    </div>
  );
}
