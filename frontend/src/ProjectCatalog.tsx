import { useEffect, useState } from "react";
import { api, ApiError, ProjectEntry, ProjectsCatalogResponse, ScenarioId } from "./session";

export function ProjectCatalog({ currentScenario, activeScenario, expired, onSelect, onClose }: {
  currentScenario: ScenarioId;
  activeScenario: string | null;
  expired: () => void;
  onSelect: (id: ScenarioId) => void;
  onClose: () => void;
}) {
  const [catalog, setCatalog] = useState<ProjectsCatalogResponse | null>(null);
  const [expanded, setExpanded] = useState<Record<string, boolean>>({});
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState("");

  async function refresh() {
    setLoading(true);
    setError("");
    try {
      const data = await api<ProjectsCatalogResponse>("projects");
      setCatalog(data);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setError(err instanceof Error ? err.message : "无法读取 SLAM 项目清单");
    } finally {
      setLoading(false);
    }
  }

  useEffect(() => {
    void refresh();
  }, []);

  const slamProjects = catalog?.projects.filter((p) => p.category === "slam") ?? [];
  const auxProjects = catalog?.projects.filter((p) => p.category === "aux") ?? [];
  const extensions = catalog?.projects.filter((p) => p.category === "extension") ?? [];
  const devices = Object.values(catalog?.devices ?? {});

  function renderCard(project: ProjectEntry) {
    const isCurrent = project.id === currentScenario;
    const isRunning = activeScenario === project.id;
    const isOpen = Boolean(expanded[project.id]);
    const badgeClass = !project.supported
      ? "badge-unsupported"
      : project.ready_now
        ? "badge-ready"
        : "badge-warn";
    const badgeText = !project.supported
      ? "暂未开放直跑"
      : project.ready_now
        ? "本机就绪"
        : project.missing_packages.length > 0
          ? "缺工作区包"
          : "待接外设";

    return (
      <article key={project.id} className={"project-card " + (isCurrent ? "project-current" : "")}>
        <div className="project-card-head">
          <div>
            <div className="project-title-row">
              <strong>{project.name}</strong>
              <span className={"status-badge " + badgeClass}>{badgeText}</span>
              {isRunning && <span className="status-badge badge-ready">正在运行</span>}
            </div>
            <p className="muted project-sub">{project.subtitle}</p>
          </div>
          <div className="project-actions">
            {project.supported && (
              <button type="button" className={isCurrent ? "primary compact-btn" : "compact-btn"}
                onClick={() => { onSelect(project.id as ScenarioId); onClose(); }}>
                {isCurrent ? "当前画面" : "进入项目"}
              </button>
            )}
            <button type="button" className="compact-btn"
              onClick={() => setExpanded({ ...expanded, [project.id]: !isOpen })}>
              {isOpen ? "收起详情" : "能力详情"}
            </button>
          </div>
        </div>

        <p className={"project-summary " + (!project.supported ? "bad-inline" : "")}>
          {project.availability_summary}
        </p>

        {isOpen && (
          <div className="project-details">
            {project.package_checks.length > 0 && (
              <div>
                <h4>包与配置检查</h4>
                <ul>
                  {project.package_checks.map((pkg) => (
                    <li key={pkg.path}>
                      <span className={pkg.ok ? "ok-dot" : "bad-dot"}>{pkg.ok ? "✓" : "✕"}</span>
                      {pkg.label} <code>{pkg.path}</code>
                    </li>
                  ))}
                </ul>
              </div>
            )}
            {project.required_devices.length > 0 && (
              <div>
                <h4>必需硬件外设</h4>
                <ul>
                  {project.required_devices.map((dev) => (
                    <li key={dev.id}>
                      <span className={dev.ok ? "ok-dot" : "bad-dot"}>{dev.ok ? "✓" : "✕"}</span>
                      {dev.label}（{dev.detail}）
                    </li>
                  ))}
                </ul>
              </div>
            )}
            {project.tunable_params.length > 0 && (
              <div>
                <h4>支持在线调参</h4>
                <ul>{project.tunable_params.map((item) => <li key={item}>{item}</li>)}</ul>
              </div>
            )}
            {project.readiness_checks.length > 0 && (
              <div>
                <h4>就绪检查门槛</h4>
                <ul>{project.readiness_checks.map((item) => <li key={item}><code>{item}</code></li>)}</ul>
              </div>
            )}
            {project.artifacts.length > 0 && (
              <div>
                <h4>归档产物（默认 <code>{project.default_output_dir}</code>）</h4>
                <ul>{project.artifacts.map((item) => <li key={item}>{item}</li>)}</ul>
              </div>
            )}
            {project.blocking_gates.length > 0 && (
              <div className="wide">
                <h4>未开放阻塞门禁（扩展接入前须闭合）</h4>
                <ul>
                  {project.blocking_gates.map((gate) => (
                    <li key={gate} className="bad-inline">{gate}</li>
                  ))}
                </ul>
              </div>
            )}
          </div>
        )}
      </article>
    );
  }

  return (
    <section className="panel drawer-panel" aria-label="多 SLAM 项目能力与设备清单">
      <div className="section-heading">
        <h2>多 SLAM 项目选择与本机能力清单</h2>
        <div className="inline-tools">
          <button type="button" className="compact-btn" disabled={loading} onClick={() => void refresh()}>
            {loading ? "检测中..." : "重新检测硬件/包"}
          </button>
          <button type="button" className="compact-btn" onClick={onClose}>收起清单</button>
        </div>
      </div>
      <div className="option-body">
        {error && <p role="alert" className="notice bad">{error}</p>}

        {devices.length > 0 && (
          <div className="device-strip" aria-label="本机硬件外设实时状态">
            {devices.map((dev) => (
              <span key={dev.id} className={"device-chip " + (dev.ok ? "ok" : "off")} title={dev.detail}>
                <i />{dev.label.split(" (")[0]}
              </span>
            ))}
          </div>
        )}

        <h3 className="catalog-group-title">已接通 SLAM 建图与定位项目（{slamProjects.length} 项）</h3>
        <div className="project-grid">{slamProjects.map(renderCard)}</div>

        <h3 className="catalog-group-title">底盘定位、导航与单模块点检（{auxProjects.length} 项）</h3>
        <div className="project-grid">{auxProjects.map(renderCard)}</div>

        <h3 className="catalog-group-title">扩展槽位与未开放项目实盘评估</h3>
        <div className="project-grid">{extensions.map(renderCard)}</div>
      </div>
    </section>
  );
}
