import { useMemo } from "react";
import { useSceneColors } from "@vitavision/three-react";
import { resolveCssColour } from "../../model/palette";

/**
 * Concrete colours for CSS tokens (three.js cannot read `var(--x)`). `useSceneColors` returns a
 * new object whenever the theme class changes; that identity is what re-resolves them here.
 */
export function useThemeColours(tokens: readonly string[]): string[] {
  const scene = useSceneColors();
  const key = tokens.join("|");
  return useMemo(() => (scene ? key.split("|").map((t) => resolveCssColour(t)) : []), [scene, key]);
}
