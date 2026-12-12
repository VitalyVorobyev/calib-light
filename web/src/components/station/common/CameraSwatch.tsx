import { cameraStyle } from "../model/palette";

/** A short line sample in a camera's hue and dash, as drawn on the views. */
export function CameraSwatch({ index, className = "" }: { index: number; className?: string }) {
  const st = cameraStyle(index);
  return (
    <svg width="18" height="8" viewBox="0 0 18 8" aria-hidden className={`shrink-0 ${className}`}>
      <line x1="1" y1="4" x2="17" y2="4" stroke="var(--surface)" strokeWidth="4" strokeLinecap="round" />
      <line
        x1="1"
        y1="4"
        x2="17"
        y2="4"
        stroke={st.colour}
        strokeWidth="2"
        strokeDasharray={st.dash}
        strokeLinecap="round"
      />
    </svg>
  );
}
