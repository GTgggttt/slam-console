import ipaddress
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, Optional

import yaml
from pydantic import BaseModel, ConfigDict, Field, StrictInt, field_validator, model_validator


CONSOLE = Path(__file__).resolve().parents[2]
WORKSPACE = CONSOLE.parent


class MappingSettings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    filter_size_map: float = Field(0.5, ge=0.05, le=1.0)
    filter_size_surf: float = Field(0.5, ge=0.05, le=1.0)
    point_filter_num: StrictInt = Field(4, ge=1, le=8)
    blind: float = Field(0.5, ge=0.05, le=5.0)
    det_range: float = Field(50.0, ge=1.0, le=200.0)
    save_pcd: bool = Field(True, strict=True)
    save_pose_log: bool = Field(False, strict=True)

    @model_validator(mode="after")
    def check_range(self):
        if self.blind >= self.det_range:
            raise ValueError("盲区必须小于局部地图范围")
        return self


class OutputSettings(BaseModel):
    model_config = ConfigDict(extra="forbid")

    output_dir: Optional[str] = Field(None, max_length=300)
    map_name: Optional[str] = Field(None, max_length=48)

    @field_validator("output_dir")
    @classmethod
    def valid_path(cls, value):
        if value is None or not value.strip():
            return None
        value = value.strip()
        if any(ord(char) < 32 or ord(char) == 127 for char in value) or ".." in Path(value).parts:
            raise ValueError("保存目录不可包含上级路径或控制字符")
        return value

    @field_validator("map_name")
    @classmethod
    def valid_name(cls, value):
        if value is None or not value.strip():
            return None
        value = value.strip()
        if not re.fullmatch(r"[\w-][\w .-]*", value):
            raise ValueError("实验名只允许文字、数字、空格、点、短横线和下划线")
        return value


class RvizSettings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    point_size_m: float = Field(0.01, ge=0.001, le=1.0)
    point_size_px: StrictInt = Field(3, ge=1, le=24)
    style: Literal["Points", "Flat Squares", "Spheres"] = "Flat Squares"
    decay_time: float = Field(0.0, ge=0.0, le=30.0)


class Settings(BaseModel):
    model_config = ConfigDict(extra="forbid")

    imu_port: str
    imu_baudrate: StrictInt
    lidar_interface: str
    lidar_address: str
    lidar_host_cidr: str
    mapping: MappingSettings = Field(default_factory=MappingSettings)
    output: OutputSettings = Field(default_factory=OutputSettings)
    rviz: RvizSettings = Field(default_factory=RvizSettings)

    @field_validator("imu_port")
    @classmethod
    def serial_path(cls, value):
        if not re.fullmatch(
            r"/dev/(?:tty(?:USB|ACM|S)[0-9]+|serial/by-id/[A-Za-z0-9_.:+-]+)", value
        ) or Path(value).name in {".", ".."}:
            raise ValueError("请选择 /dev 下的串口设备")
        return value

    @field_validator("imu_baudrate")
    @classmethod
    def baudrate(cls, value):
        if not 1 <= value <= 4_000_000:
            raise ValueError("波特率须在 1 到 4000000 之间")
        return value

    @field_validator("lidar_interface")
    @classmethod
    def interface_name(cls, value):
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", value):
            raise ValueError("网卡名称无效")
        return value

    @field_validator("lidar_address")
    @classmethod
    def address(cls, value):
        return str(ipaddress.IPv4Address(value))

    @field_validator("lidar_host_cidr")
    @classmethod
    def host_address(cls, value):
        if "/" not in value:
            raise ValueError("请填写 IPv4 地址及前缀，如 192.168.1.102/24")
        return str(ipaddress.IPv4Interface(value))


@dataclass(frozen=True)
class Profile:
    settings: Settings
    startup_timeout: int
    minimum_free_bytes: int
    allowed_output_roots: tuple = ("data",)
    presets: dict = field(default_factory=dict)


def load_profile():
    with (CONSOLE / "scenarios/s3_fastlio2_3d.yaml").open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    presets = {
        name: {"label": item["label"], "mapping": MappingSettings(**item["mapping"]).model_dump()}
        for name, item in data["presets"].items()
    }
    return Profile(Settings(**data["settings"]), data["startup_timeout"], data["minimum_free_bytes"],
                   tuple(data["allowed_output_roots"]), presets)
