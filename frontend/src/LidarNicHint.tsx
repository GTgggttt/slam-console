import { useEffect, useState } from "react";
import { api } from "./session";

export function LidarNicHint({ value }: { value: string }) {
  const [info, setInfo] = useState<{ interface: string | null; detail: string } | null>(null);
  useEffect(() => {
    let live = true;
    api<{ interface: string | null; detail: string }>("network/lidar")
      .then((result) => { if (live) setInfo(result); })
      .catch(() => { if (live) setInfo(null); });
    return () => { live = false; };
  }, []);
  if (value.trim() && value.trim().toLowerCase() !== "auto") {
    return <span className="form-hint">已手动指定网卡 {value}；填 <code>auto</code> 可自动识别</span>;
  }
  if (!info) return null;
  return <span className="form-hint">
    {info.interface ? <>自动识别：<code>{info.interface}</code>（换系统盘后网卡名变化无需修改）</> : "自动识别失败：" + info.detail}
  </span>;
}
