import type { SiteSnapshot } from "./types";

export async function loadStatus(signal?: AbortSignal): Promise<SiteSnapshot> {
  const response = await fetch("/api/v1/status", { cache: "no-store", signal });
  if (!response.ok) throw new Error(`交付服务返回 ${response.status}`);
  return response.json() as Promise<SiteSnapshot>;
}

export async function postAction(path: string, payload: Record<string, unknown> = {}): Promise<SiteSnapshot> {
  const response = await fetch(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  const body = (await response.json()) as SiteSnapshot | { detail?: string; error?: string; operatorMessage?: string };
  if (!response.ok) {
    const error = body as { detail?: string; error?: string; operatorMessage?: string };
    if (error.operatorMessage) throw new Error(error.operatorMessage);
    const detail = error.detail ?? error.error ?? `操作失败（${response.status}）`;
    if (detail.startsWith("route crosses forbidden region")) {
      throw new Error("路线进入了现场确认的禁入区；请调整红色冲突路段后再保存");
    }
    throw new Error(detail);
  }
  return body as SiteSnapshot;
}
