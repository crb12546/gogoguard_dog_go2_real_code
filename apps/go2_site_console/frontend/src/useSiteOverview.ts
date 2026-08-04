import { useEffect, useState } from "react";

export interface SiteOverview {
  imageUrl: string;
  bounds: [number, number, number, number];
  widthPx: number;
  heightPx: number;
  resolutionM: number;
}

interface SiteOverviewState {
  state: "idle" | "loading" | "ready" | "error";
  overview: SiteOverview | null;
  error: string;
}

function finitePair(value: unknown): [number, number] | null {
  if (
    !Array.isArray(value)
    || value.length !== 2
    || !value.every((item) => Number.isFinite(item))
  ) return null;
  return [Number(value[0]), Number(value[1])];
}

export function useSiteOverview(versionId: string | null, enabled = true): SiteOverviewState {
  const [result, setResult] = useState<SiteOverviewState>({
    state: "idle",
    overview: null,
    error: "",
  });

  useEffect(() => {
    if (!enabled || !versionId) {
      setResult({ state: "idle", overview: null, error: "" });
      return;
    }
    let active = true;
    const controller = new AbortController();
    const encodedVersion = encodeURIComponent(versionId);
    const metadataUrl = `/api/v1/maps/${encodedVersion}/artifacts/site_overview/metadata.json`;
    const imageUrl = `/api/v1/maps/${encodedVersion}/artifacts/site_overview/density.png`;
    setResult({ state: "loading", overview: null, error: "" });

    void (async () => {
      try {
        const response = await fetch(metadataUrl, { cache: "no-store", signal: controller.signal });
        if (!response.ok) throw new Error(`现场总览不可用（HTTP ${response.status}）`);
        const metadata = await response.json() as Record<string, unknown>;
        const bounds = metadata.bounds as Record<string, unknown> | undefined;
        const minimum = finitePair(bounds?.min);
        const maximum = finitePair(bounds?.max);
        const widthPx = Number(metadata.widthPx);
        const heightPx = Number(metadata.heightPx);
        const resolutionM = Number(metadata.resolutionM);
        if (
          metadata.schema !== "go2.site_overview.v1"
          || metadata.frame !== "map"
          || !minimum
          || !maximum
          || minimum[0] >= maximum[0]
          || minimum[1] >= maximum[1]
          || !Number.isInteger(widthPx)
          || !Number.isInteger(heightPx)
          || widthPx < 1
          || heightPx < 1
          || !Number.isFinite(resolutionM)
          || resolutionM <= 0
        ) throw new Error("现场总览的地图坐标契约无效");

        const image = new Image();
        await new Promise<void>((resolve, reject) => {
          image.onload = () => {
            if (image.naturalWidth !== widthPx || image.naturalHeight !== heightPx) {
              reject(new Error("现场总览图片尺寸与地图坐标不一致"));
            } else {
              resolve();
            }
          };
          image.onerror = () => reject(new Error("现场总览图片加载失败"));
          image.src = imageUrl;
        });
        if (!active) return;
        setResult({
          state: "ready",
          overview: {
            imageUrl,
            bounds: [minimum[0], minimum[1], maximum[0], maximum[1]],
            widthPx,
            heightPx,
            resolutionM,
          },
          error: "",
        });
      } catch (reason) {
        if (!active || controller.signal.aborted) return;
        setResult({
          state: "error",
          overview: null,
          error: reason instanceof Error ? reason.message : "现场总览加载失败",
        });
      }
    })();

    return () => {
      active = false;
      controller.abort();
    };
  }, [enabled, versionId]);

  return result;
}
