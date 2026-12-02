import { Tooltip } from "@vitavision/ui";

export interface ChoiceOption<T extends string> {
  value: T;
  label: string;
  note?: string;
  tooltip?: string;
  colorDot?: string;
  disabled?: boolean;
}

interface ChoiceGroupProps<T extends string> {
  value: T | "";
  options: readonly ChoiceOption<T>[];
  onValueChange: (value: T) => void;
  columns?: 2 | 3 | 4 | 5 | 6;
  ariaLabel: string;
  className?: string;
}

/** Compact one-click toggle button group replacing `<Select>` dropdowns. */
export function ChoiceGroup<T extends string>({
  value,
  options,
  onValueChange,
  columns,
  ariaLabel,
  className = "",
}: ChoiceGroupProps<T>) {
  const layoutCls =
    columns === 2
      ? "grid grid-cols-2 gap-1"
      : columns === 3
        ? "grid grid-cols-3 gap-1"
        : columns === 4
          ? "grid grid-cols-4 gap-1"
          : columns === 5
            ? "grid grid-cols-5 gap-1"
            : columns === 6
              ? "grid grid-cols-6 gap-1"
              : "flex flex-wrap gap-1";

  return (
    <div role="radiogroup" aria-label={ariaLabel} className={`${layoutCls} ${className}`}>
      {options.map((opt) => {
        const active = value === opt.value;
        const btn = (
          <button
            key={opt.value}
            type="button"
            role="radio"
            aria-checked={active}
            disabled={opt.disabled}
            onClick={() => onValueChange(opt.value)}
            className={`inline-flex items-center justify-center gap-1 rounded-control border px-2 py-1 text-[11px] font-medium leading-tight transition-colors focus-visible:outline-2 focus-visible:outline-signal disabled:opacity-45 ${
              active
                ? "border-signal bg-signal text-white"
                : "border-line bg-ground/70 text-fg-muted hover:border-fg-muted/50 hover:text-fg"
            }`}
          >
            {opt.colorDot && (
              <span
                className="inline-block size-2 shrink-0 rounded-full border border-black/25"
                style={{ backgroundColor: opt.colorDot }}
              />
            )}
            <span className="truncate">{opt.label}</span>
            {opt.note && (
              <span className={`font-mono text-[10px] ${active ? "text-white/80" : "text-fg-muted/75"}`}>
                {opt.note}
              </span>
            )}
          </button>
        );
        return opt.tooltip ? (
          <Tooltip key={opt.value} content={opt.tooltip}>
            {btn}
          </Tooltip>
        ) : (
          btn
        );
      })}
    </div>
  );
}
