import { useEffect } from "react";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";

function isTyping(el: EventTarget | null): boolean {
  if (!(el instanceof HTMLElement)) return false;
  return el.isContentEditable || el.tagName === "INPUT" || el.tagName === "TEXTAREA" || el.tagName === "SELECT";
}

/** `[` and `]` cycle the isolated camera (through "all cameras") while the Station tab is open. */
export function useStationKeyboard(): void {
  const cycle = useStationExplorerStore((s) => s.cycleCamera);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey || isTyping(e.target)) return;
      if (e.key === "[") cycle(-1);
      else if (e.key === "]") cycle(1);
      else return;
      e.preventDefault();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [cycle]);
}
