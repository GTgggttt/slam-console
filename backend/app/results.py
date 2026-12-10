"""Durable, run-scoped user decisions. Producers still validate their own outputs."""
import fcntl
import hashlib
import json
import os
import re
import shutil
import threading
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

from .assets import (OutputTarget, _allowed_target, _rename_new, _stage_file,
                     canonical_directory, prepare_target)


RUN_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,95}")


def write_json(path, value):
    temporary = path.with_name("." + path.name + "." + uuid4().hex)
    try:
        with temporary.open("x", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
    finally:
        if temporary.exists():
            temporary.unlink()


def fingerprint(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError("结果文件不是普通文件：{}".format(path))
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return {"name": path.name, "bytes": path.stat().st_size, "sha256": digest.hexdigest()}


class PendingResults:
    def __init__(self, workspace, allowed_roots=("data",)):
        self.workspace = workspace.resolve()
        self.root = self.workspace / "data/logs/console"
        self.allowed_roots = tuple(allowed_roots)
        self.lock = threading.RLock()

    def directory(self, run_id):
        if not RUN_ID.fullmatch(run_id):
            raise ValueError("无效运行编号")
        return canonical_directory(self.root / run_id)

    @contextmanager
    def transaction(self, run_id):
        directory = self.directory(run_id)
        with self.lock:
            descriptor = os.open(directory / ".result.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            try:
                fcntl.flock(descriptor, fcntl.LOCK_EX)
                yield directory
            finally:
                os.close(descriptor)

    def prepare(self, run_id, scenario, target):
        with self.transaction(run_id) as directory:
            index = directory / "result-decision.json"
            if index.exists() or index.is_symlink():
                raise ValueError("本轮结果已进入保存流程")
            _allowed_target(self.workspace, target.directory, self.allowed_roots)
            state = {
                "run_id": run_id, "scenario": scenario, "state": "preparing",
                "decision_id": uuid4().hex,
                "target": {"directory": str(target.directory), "anchor": str(target.anchor),
                           "identity": target.identity, "minimum_free_bytes": target.minimum_free_bytes},
            }
            write_json(index, state)
            options = type("Output", (), {"output_dir": str(directory / "pending-results")})()
            return prepare_target(self.workspace, options, ("data",), target.minimum_free_bytes)

    def _read(self, directory):
        index = canonical_directory(directory / "result-decision.json")
        if not index.is_file():
            raise ValueError("找不到本轮待处理结果")
        state = json.loads(index.read_text(encoding="utf-8"))
        if state["run_id"] != directory.name:
            raise ValueError("结果运行编号不匹配")
        return state

    def register(self, record):
        with self.transaction(record["run_id"]) as directory:
            return self._register(directory, record)

    def _register(self, directory, record):
        state = self._read(directory)
        payload = canonical_directory(Path(record["manifest_path"]).parent)
        if payload.parent != directory / "pending-results":
            raise ValueError("结果不属于本轮临时目录")
        manifest = json.loads((payload / "run_manifest.json").read_text(encoding="utf-8"))
        files = [fingerprint(path) for path in sorted(payload.iterdir())]
        state.update(state="awaiting_decision", record=record, payload_name=payload.name,
                     files=files, artifacts=manifest.get("artifacts", []))
        write_json(directory / "result-decision.json", state)
        return self.summary(state)

    @staticmethod
    def summary(state):
        return {"run_id": state["run_id"], "scenario": state["scenario"], "state": state["state"],
                "name": state.get("record", {}).get("name", state["run_id"]),
                "result_status": state.get("record", {}).get("status"),
                "output_dir": state["target"]["directory"],
                "files": state.get("files", []), "artifacts": state.get("artifacts", []),
                "record": state.get("saved_record"), "error": state.get("error")}

    def pending(self):
        records = []
        for index in sorted(self.root.glob("*/result-decision.json"), reverse=True):
            try:
                with self.transaction(index.parent.name) as directory:
                    state = self._read(directory)
                    # A producer may have published its validated temporary directory just
                    # before a crash. Recover it using the durable intent and manifest.
                    if state["state"] == "preparing":
                        manifests = list((directory / "pending-results").glob("*/run_manifest.json"))
                        if len(manifests) == 1:
                            manifest = json.loads(manifests[0].read_text(encoding="utf-8"))
                            record = {key: manifest[key] for key in
                                      ("run_id", "name", "status", "map_path", "manifest_path")}
                            for key in ("scenario", "yaml_path", "pgm_path", "pbstream_path",
                                        "bag_path", "bag_id", "size_bytes", "duration_s"):
                                if key in manifest:
                                    record[key] = manifest[key]
                            self._register(directory, record)
                            state = self._read(directory)
                    if state["state"] == "awaiting_decision":
                        records.append(self.summary(state))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        return records

    def _target(self, state):
        item = state["target"]
        directory = canonical_directory(Path(item["directory"]))
        _allowed_target(self.workspace, directory, self.allowed_roots)
        return OutputTarget(directory, canonical_directory(Path(item["anchor"])),
                            tuple(item["identity"]), item["minimum_free_bytes"])

    def decide(self, run_id, action):
        if action not in ("save", "discard"):
            raise ValueError("结果操作必须是 save 或 discard")
        with self.transaction(run_id) as directory:
            state = self._read(directory)
            desired = "saved" if action == "save" else "discarded"
            if state["state"] == desired:
                payload = canonical_directory(directory / "pending-results" / state["payload_name"])
                if payload.exists():
                    shutil.rmtree(payload)
                return self.summary(state)
            if state["state"] != "awaiting_decision":
                raise ValueError("本轮结果已处理或尚未准备完成")
            payload = canonical_directory(directory / "pending-results" / state["payload_name"])
            try:
                if action == "save":
                    state["saved_record"] = self._save(state, payload)
                    write_json(directory / "archive.json", state["saved_record"])
                else:
                    published = Path(state["target"]["directory"]) / state["payload_name"] / "run_manifest.json"
                    if published.exists():
                        canonical_directory(published)
                        if json.loads(published.read_text(encoding="utf-8")).get("result_decision_id") == state["decision_id"]:
                            raise ValueError("结果已发布，请重试保存以完成索引，不可再丢弃正式归档")
                state["state"] = desired
                state.pop("error", None)
                write_json(directory / "result-decision.json", state)
            except (OSError, ValueError) as error:
                state["error"] = str(error)
                write_json(directory / "result-decision.json", state)
                raise
            # Never touch algorithm directories, historic archives or diagnostic logs.
            # Repeating the same decision is safe even if cleanup was interrupted.
            shutil.rmtree(payload)
            return self.summary(state)

    def _save(self, state, payload):
        expected = {item["name"]: item for item in state["files"]}
        if set(path.name for path in payload.iterdir()) != set(expected):
            raise ValueError("待保存文件清单发生变化")
        for path in payload.iterdir():
            if fingerprint(path) != expected[path.name]:
                raise ValueError("待保存结果内容发生变化：{}".format(path.name))
        target = self._target(state)
        final_name = state["payload_name"]
        if Path(final_name).name != final_name or final_name in (".", ".."):
            raise ValueError("无效结果目录")
        final = target.directory / final_name
        record = dict(state["record"])
        for key, value in list(record.items()):
            if key.endswith("_path") and value and Path(value).parent == payload:
                record[key] = str(final / Path(value).name)
        descriptor = target.open()
        stage_name = ".decision-" + state["decision_id"] + ".partial"
        stage = Path("/proc/self/fd") / str(descriptor) / stage_name
        created = False
        try:
            if final.exists() or final.is_symlink():
                # Only our own exact completed publication can recover an interrupted save.
                canonical_directory(final)
                manifest = json.loads((final / "run_manifest.json").read_text(encoding="utf-8"))
                if manifest.get("result_decision_id") != state["decision_id"]:
                    raise ValueError("正式结果目录已存在，拒绝覆盖")
                for name, item in expected.items():
                    if name != "run_manifest.json" and fingerprint(final / name) != item:
                        raise ValueError("已发布结果不一致，拒绝覆盖")
                return record
            os.mkdir(stage_name, dir_fd=descriptor)
            created = True
            for name, item in expected.items():
                if name == "run_manifest.json":
                    continue
                if _stage_file(payload / name, stage / name) != item:
                    raise ValueError("结果复制校验失败")
            manifest = json.loads((payload / "run_manifest.json").read_text(encoding="utf-8"))
            manifest.update(record, result_decision_id=state["decision_id"], user_decision="save")
            write_json(stage / "run_manifest.json", manifest)
            target.verify(descriptor, check_space=False)
            _rename_new(descriptor, stage_name, final_name)
            created = False
            os.fsync(descriptor)
            return record
        finally:
            if created:
                shutil.rmtree(stage)
            os.close(descriptor)
