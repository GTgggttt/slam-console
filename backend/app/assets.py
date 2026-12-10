import ctypes
import errno
import hashlib
import json
import os
import re
import shutil
from dataclasses import dataclass
from pathlib import Path


def mapping_paths(workspace):
    algorithm = workspace / "src/FAST_LIO"
    return algorithm / "PCD", algorithm / "Log"


@dataclass(frozen=True)
class PreviousPcd:
    path: Path
    identity: tuple
    size: int


@dataclass(frozen=True)
class PreparedMappingOutputs:
    directory: tuple
    previous_pcds: tuple


def preserve_previous(workspace, run_id):
    maps, logs = mapping_paths(workspace)
    directory = directory_identity(maps)
    previous_pcds = []
    for source, pattern, target in (
        (maps, "*.pcd", workspace / "data/maps/fastlio"),
        (logs, "*.txt", workspace / "data/trajectories"),
    ):
        files = sorted(source.glob(pattern))
        if pattern == "*.txt":
            files.extend(source.glob("fast_lio_time_log.csv"))
        if files:
            before = target / (run_id + "_before_start")
            before.mkdir(parents=True)
            for path in files:
                if path.is_symlink() or not path.is_file():
                    raise ValueError("历史产物不是普通文件：{}".format(path))
                preserved = before / path.name
                shutil.move(str(path), str(preserved))
                if source == maps:
                    info = preserved.stat()
                    previous_pcds.append(PreviousPcd(preserved, (info.st_dev, info.st_ino), info.st_size))
    if os.path.lexists(maps / "scans.pcd"):
        raise ValueError("隔离历史 PCD 后，scans.pcd 输出路径仍有文件")
    return PreparedMappingOutputs(directory, tuple(previous_pcds))


def binary_pcd_points(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError("本轮没有生成 scans.pcd")
    with path.open("rb") as stream:
        header = {}
        for _ in range(32):
            row = stream.readline(4097)
            if not row or len(row) > 4096:
                raise ValueError("PCD 文件头不完整")
            parts = row.decode("ascii").split()
            if parts and not parts[0].startswith("#"):
                header[parts[0]] = parts[1:]
                if parts[0] == "DATA":
                    break
        try:
            points, = map(int, header["POINTS"])
            width, = map(int, header["WIDTH"])
            height, = map(int, header["HEIGHT"])
            names = header["FIELDS"]
            sizes = list(map(int, header["SIZE"]))
            types = header["TYPE"]
            counts = list(map(int, header.get("COUNT", ["1"] * len(names))))
            valid = (
                header["DATA"] == ["binary"] and points > 0 and width > 0 and height > 0
                and points == width * height and {"x", "y", "z"}.issubset(names)
                and len(names) == len(sizes) == len(types) == len(counts)
                and all(size in (1, 2, 4, 8) for size in sizes)
                and all(kind in ("I", "U", "F") for kind in types)
                and all(count > 0 for count in counts)
            )
        except (KeyError, ValueError):
            valid = False
        if not valid:
            raise ValueError("PCD 文件头无效或点数为零")
        payload = points * sum(size * count for size, count in zip(sizes, counts))
        if os.fstat(stream.fileno()).st_size - stream.tell() != payload:
            raise ValueError("PCD 文件的数据长度和头部点数不一致")
    return points


def directory_identity(path):
    info = path.stat()
    return info.st_dev, info.st_ino


def is_inside(path, root):
    return path == root or root in path.parents


def canonical_directory(path):
    try:
        resolved = path.resolve()
    except RuntimeError as error:
        raise ValueError("保存目录的符号链接无法解析") from error
    if ".." in path.parts or resolved != path:
        raise ValueError("保存目录不可经过符号链接或上级路径")
    return path


@dataclass(frozen=True)
class OutputTarget:
    directory: Path
    anchor: Path
    identity: tuple
    minimum_free_bytes: int

    def open(self):
        flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
        canonical_directory(self.directory)
        descriptor = os.open(self.anchor, flags)
        try:
            info = os.fstat(descriptor)
            if (info.st_dev, info.st_ino) != self.identity:
                raise ValueError("保存目录或挂载点已经变化")
            for part in self.directory.relative_to(self.anchor).parts:
                try:
                    os.mkdir(part, dir_fd=descriptor)
                except FileExistsError:
                    pass
                next_descriptor = os.open(part, flags, dir_fd=descriptor)
                os.close(descriptor)
                descriptor = next_descriptor
                if os.fstat(descriptor).st_dev != self.identity[0]:
                    raise ValueError("保存路径出现新的挂载点")
            self.verify(descriptor)
            return descriptor
        except BaseException:
            os.close(descriptor)
            raise

    def verify(self, descriptor, check_space=True):
        info = os.fstat(descriptor)
        canonical_directory(self.directory)
        if directory_identity(self.anchor) != self.identity or (
            directory_identity(self.directory) != (info.st_dev, info.st_ino)
            or info.st_dev != self.identity[0]
        ):
            raise ValueError("保存目录或挂载点已经变化")
        if check_space:
            stats = os.fstatvfs(descriptor)
            if stats.f_bavail * stats.f_frsize < self.minimum_free_bytes:
                raise ValueError("目标分区剩余空间不足")


def _allowed_target(workspace, directory, roots):
    data = workspace / "data"
    external_bases = (Path("/media") / workspace.parent.name, Path("/mnt"))
    for root_name in roots:
        root = workspace / root_name
        if not is_inside(directory, root):
            continue
        canonical_directory(root)
        if is_inside(root, data):
            return
        if not any(root != base and is_inside(root, base) for base in external_bases):
            continue
        if any(os.path.ismount(item) for item in (root, *root.parents)
               if any(item != base and is_inside(item, base) for base in external_bases)):
            return
        raise ValueError("配置的外部保存目录尚未挂载")
    raise ValueError("保存目录不在允许范围内")


def prepare_target(workspace, options, roots, minimum_free_bytes):
    workspace = workspace.resolve()
    directory = canonical_directory(workspace / (options.output_dir or "data/maps/fastlio"))
    _allowed_target(workspace, directory, roots)
    anchor = next(item for item in (directory, *directory.parents) if item.exists())
    if not anchor.is_dir() or not os.access(anchor, os.W_OK | os.X_OK):
        raise ValueError("保存目录不可写：{}".format(anchor))
    if shutil.disk_usage(anchor).free < minimum_free_bytes:
        raise ValueError("目标分区剩余空间不足（至少需要 {:.1f} GiB）".format(
            minimum_free_bytes / 1024 ** 3))
    return OutputTarget(directory, anchor, directory_identity(anchor), minimum_free_bytes)


def _rename_new(descriptor, temporary, final):
    # Linux renameat2 with RENAME_NOREPLACE publishes the whole run atomically.
    rename = ctypes.CDLL(None, use_errno=True).renameat2
    if rename(descriptor, os.fsencode(temporary), descriptor, os.fsencode(final), 1) != 0:
        code = ctypes.get_errno()
        raise OSError(code, os.strerror(code), final)


def _stage_file(source, destination):
    if source.is_symlink() or not source.is_file():
        raise ValueError("归档产物不是普通文件：{}".format(source))
    digest = hashlib.sha256()
    try:
        os.link(source, destination)
    except OSError as error:
        if error.errno not in (errno.EXDEV, errno.EPERM, errno.EOPNOTSUPP):
            raise
        with source.open("rb") as original, destination.open("xb") as target:
            for chunk in iter(lambda: original.read(1024 * 1024), b""):
                digest.update(chunk)
                target.write(chunk)
            target.flush()
            os.fsync(target.fileno())
    else:
        with destination.open("rb") as target:
            for chunk in iter(lambda: target.read(1024 * 1024), b""):
                digest.update(chunk)
            os.fsync(target.fileno())
    return {"name": destination.name, "bytes": destination.stat().st_size,
            "sha256": digest.hexdigest()}


def _reject_previous_pcd_copy(artifact, previous_pcds):
    for previous in previous_pcds:
        if previous.size != artifact["bytes"]:
            continue
        digest = hashlib.sha256()
        with previous.path.open("rb") as stream:
            info = os.fstat(stream.fileno())
            if (info.st_dev, info.st_ino) != previous.identity or info.st_size != previous.size:
                raise ValueError("无法核对已隔离的前轮 PCD：{}".format(previous.path))
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        if digest.hexdigest() == artifact["sha256"]:
            raise ValueError("拒绝归档：scans.pcd 与已隔离的前轮 PCD 内容相同（{}）".format(previous.path))


def archive_run(workspace, run_id, settings, target, prepared, manifest):
    maps, logs = mapping_paths(workspace)
    if directory_identity(maps) != prepared.directory:
        raise ValueError("FAST-LIO2 输出目录在本轮运行中发生变化")
    source = maps / "scans.pcd"
    pcd_enabled = settings.mapping.save_pcd
    if not pcd_enabled and (source.exists() or source.is_symlink()):
        raise ValueError("本轮关闭了 PCD 保存，但算法仍生成了 scans.pcd")
    if pcd_enabled:
        points = binary_pcd_points(source)
        source_id = directory_identity(source)
        for previous in prepared.previous_pcds:
            if source_id == previous.identity:
                raise ValueError("拒绝归档：scans.pcd 是已隔离的前轮 PCD（{}）".format(previous.path))
    final_name = "{}-{}".format(settings.output.map_name, run_id) if settings.output.map_name else run_id
    stage_name = "." + run_id + ".partial"
    descriptor = target.open()
    stage = Path("/proc/self/fd") / str(descriptor) / stage_name
    created = False
    published = False
    files = []
    artifacts = []
    warnings = []
    pose_log_status = "disabled"
    try:
        os.mkdir(stage_name, dir_fd=descriptor)
        created = True
        if pcd_enabled:
            artifact = _stage_file(source, stage / source.name)
            if directory_identity(source) != source_id:
                raise ValueError("归档时 scans.pcd 来源发生变化，已保留原件")
            _reject_previous_pcd_copy(artifact, prepared.previous_pcds)
            if binary_pcd_points(stage / source.name) != points:
                raise ValueError("归档 PCD 点数发生变化")
            artifacts.append(dict(artifact, kind="pcd", points=points))
            files.append(source)
        if settings.mapping.save_pose_log:
            pose_log_status = "missing"
            for name in ("pos_log.txt", "mat_out.txt", "fast_lio_time_log.csv"):
                logfile = logs / name
                if logfile.is_file() and logfile.stat().st_size > 0:
                    artifacts.append(dict(_stage_file(logfile, stage / name), kind="fastlio_log"))
                    files.append(logfile)
                    pose_log_status = "saved"
            if pose_log_status == "missing":
                warnings.append("本轮要求保存位姿调试日志，但算法未生成非空日志")
        final = target.directory / final_name
        record = {
            "run_id": run_id, "name": settings.output.map_name or run_id,
            "status": "saved" if pcd_enabled else "skipped",
            "map_path": str(final / source.name) if pcd_enabled else None,
            "manifest_path": str(final / "run_manifest.json"),
        }
        with (stage / "run_manifest.json").open("x", encoding="utf-8") as stream:
            json.dump(dict(manifest, **record, schema_version=1, artifacts=artifacts,
                           pose_log_status=pose_log_status),
                      stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        stage_descriptor = os.open(stage, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            os.fsync(stage_descriptor)
        finally:
            os.close(stage_descriptor)
        target.verify(descriptor, check_space=False)
        _rename_new(descriptor, stage_name, final_name)
        published = True
        try:
            os.fsync(descriptor)
        except OSError as error:
            return record, ["目录同步失败，算法原件已保留：{}".format(error)]
        for original in files:
            try:
                original.unlink()
            except OSError as error:
                warnings.append("已归档，算法原件保留：{}".format(error))
        return record, warnings
    finally:
        if created and not published:
            shutil.rmtree(stage)
        os.close(descriptor)


RUN_NAME = re.compile(r"(?:run[0-9]+|[0-9]{8}_[0-9]{6}_[0-9a-f]{10})")


def recent_archives(workspace, roots, limit=10):
    workspace = workspace.resolve()
    maps = workspace / "data/maps/fastlio"
    logs = workspace / "data/logs/console"
    runs = sorted({path.name for parent in (maps, logs) for path in parent.glob("*")
                   if RUN_NAME.fullmatch(path.name) and not path.is_symlink()
                   and path.is_dir()}, reverse=True)
    results = []
    for run_id in runs:
        index = logs / run_id / "archive.json"
        if not index.is_file():
            index = maps / run_id / "run_manifest.json"
        try:
            if index.is_file() and not index.is_symlink():
                record = json.loads(index.read_text(encoding="utf-8"))
                manifest = Path(record["manifest_path"])
                _allowed_target(workspace, canonical_directory(manifest.parent), roots)
                if (record["run_id"] != run_id or record["status"] not in ("saved", "skipped")
                    or manifest.name != "run_manifest.json"
                    or not manifest.is_file() or manifest.is_symlink()):
                    continue
                if record["status"] == "saved":
                    expected = manifest.parent / "scans.pcd"
                    if record["map_path"] != str(expected) or expected.is_symlink() or not expected.is_file():
                        continue
                results.append({key: record[key] for key in
                                ("run_id", "name", "status", "map_path", "manifest_path")})
            else:
                pcd = maps / run_id / "scans.pcd"
                if index.exists() or index.is_symlink():
                    continue
                _allowed_target(workspace, canonical_directory(pcd.parent), roots)
                binary_pcd_points(pcd)
                results.append({"run_id": run_id, "name": run_id, "status": "legacy",
                                "map_path": str(pcd), "manifest_path": None})
        except (KeyError, OSError, TypeError, ValueError):
            continue
        if len(results) >= limit:
            break
    return results
