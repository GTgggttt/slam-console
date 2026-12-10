import { PointerEvent as ReactPointerEvent, ReactNode, useEffect, useRef, useState } from "react";

function readStoredRatio(id: string, fallback: number): number {
  try {
    const raw = window.localStorage.getItem(`console.split.${id}`);
    if (!raw) return fallback;
    const parsed = Number(raw);
    if (Number.isFinite(parsed) && parsed >= 28 && parsed <= 72) return parsed;
  } catch {
    // Ignore storage errors in private/restricted browser contexts.
  }
  return fallback;
}

export function ResizableSplit({
  id,
  left,
  right,
  leftCollapsed = false,
  rightCollapsed = false,
  defaultRatio = 46,
}: {
  id: string;
  left: ReactNode;
  right: ReactNode;
  leftCollapsed?: boolean;
  rightCollapsed?: boolean;
  defaultRatio?: number;
}) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const [ratio, setRatio] = useState<number>(() => readStoredRatio(id, defaultRatio));
  const [dragging, setDragging] = useState(false);
  const [narrow, setNarrow] = useState<boolean>(() =>
    typeof window !== "undefined" ? window.matchMedia("(max-width: 820px)").matches : false
  );

  useEffect(() => {
    setRatio(readStoredRatio(id, defaultRatio));
  }, [id, defaultRatio]);

  useEffect(() => {
    const mq = window.matchMedia("(max-width: 820px)");
    const onChange = (event: MediaQueryListEvent) => setNarrow(event.matches);
    setNarrow(mq.matches);
    mq.addEventListener("change", onChange);
    return () => mq.removeEventListener("change", onChange);
  }, []);

  function updateRatio(next: number) {
    const clamped = Math.max(28, Math.min(72, Math.round(next * 10) / 10));
    setRatio(clamped);
    try {
      window.localStorage.setItem(`console.split.${id}`, String(clamped));
    } catch {
      // Ignore storage failures.
    }
  }

  function onPointerDown(event: ReactPointerEvent<HTMLDivElement>) {
    event.preventDefault();
    event.currentTarget.setPointerCapture(event.pointerId);
    setDragging(true);
  }

  function onPointerMove(event: ReactPointerEvent<HTMLDivElement>) {
    if (!dragging || !containerRef.current) return;
    const rect = containerRef.current.getBoundingClientRect();
    if (rect.width <= 0) return;
    const pct = ((event.clientX - rect.left) / rect.width) * 100;
    updateRatio(pct);
  }

  function onPointerUp(event: ReactPointerEvent<HTMLDivElement>) {
    if (!dragging) return;
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    setDragging(false);
  }

  const singleColumn = narrow || leftCollapsed || rightCollapsed;

  if (singleColumn) {
    return (
      <div className="panels split-single">
        {left}
        {right}
      </div>
    );
  }

  return (
    <div
      ref={containerRef}
      className={"panels split-panels" + (dragging ? " split-dragging" : "")}
      style={{ gridTemplateColumns: `minmax(260px, ${ratio}fr) 12px minmax(280px, ${100 - ratio}fr)` }}
    >
      {left}
      <div
        className="split-handle"
        role="separator"
        aria-orientation="vertical"
        aria-label="拖动调节左右面板宽度"
        aria-valuenow={Math.round(ratio)}
        aria-valuemin={28}
        aria-valuemax={72}
        tabIndex={0}
        title="拖动调节参数与状态面板宽度（双击恢复默认比例）"
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={onPointerUp}
        onPointerCancel={onPointerUp}
        onDoubleClick={() => updateRatio(defaultRatio)}
        onKeyDown={(event) => {
          if (event.key === "ArrowLeft") {
            event.preventDefault();
            updateRatio(ratio - 3);
          } else if (event.key === "ArrowRight") {
            event.preventDefault();
            updateRatio(ratio + 3);
          } else if (event.key === "Home") {
            event.preventDefault();
            updateRatio(defaultRatio);
          }
        }}
      >
        <span aria-hidden="true" />
      </div>
      {right}
    </div>
  );
}

export function RuntimeParamStrip({
  items,
  running = false,
}: {
  items: [string, string][];
  running?: boolean;
}) {
  if (!items.length) return null;
  return (
    <div className={"param-strip" + (running ? " param-strip-live" : "")} aria-label="当前运行参数摘要">
      <span className="param-strip-tag">
        <i />{running ? "运行中参数" : "当前配置"}
      </span>
      {items.map(([label, value]) => (
        <span className="param-chip" key={label}>
          <span>{label}</span>
          <code>{value}</code>
        </span>
      ))}
    </div>
  );
}
