import { Field, Slider } from "@vitavision/ui";
import type { ReactNode } from "react";

interface SliderFieldProps {
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  onChange: (v: number) => void;
  /** Formats the readout (fixed width, mono). */
  format: (v: number) => string;
  annotation?: ReactNode;
  description?: ReactNode;
  disabled?: boolean;
}

/**
 * A labelled slider with a fixed-width readout. Arrow keys nudge the focused thumb by one step
 * (Page Up / Page Down by ten, Home / End to the bounds) — Radix behaviour, kept as is.
 */
export function SliderField({
  label,
  value,
  min,
  max,
  step,
  onChange,
  format,
  annotation,
  description,
  disabled,
}: SliderFieldProps) {
  return (
    <Field label={label} annotation={annotation} description={description}>
      <Slider
        value={Math.min(max, Math.max(min, value))}
        min={min}
        max={max}
        step={step}
        disabled={disabled}
        onValueChange={onChange}
        readout={<span className="inline-block w-16 text-right font-mono text-[11px] text-fg">{format(value)}</span>}
        aria-label={label}
      />
    </Field>
  );
}
