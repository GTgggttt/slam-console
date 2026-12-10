from copy import deepcopy
from xml.etree import ElementTree as ET

import yaml


def write_mapping_config(workspace, cfg_dir, mapping):
    package = workspace / "src/FAST_LIO"
    with (package / "config/helios16_hi12h3.yaml").open(encoding="utf-8") as source:
        config = yaml.safe_load(source)
    root = ET.parse(package / "launch/mapping_helios16.launch").getroot()
    loaders = [item for item in root.findall("rosparam")
               if item.get("file") == "$(find fast_lio)/config/helios16_hi12h3.yaml"]
    if len(loaders) != 1:
        raise ValueError("无法定位 FAST-LIO2 参数加载入口")
    loaders[0].set("file", "$(dirname)/mapping.yaml")
    overrides = {
        "filter_size_map": mapping.filter_size_map,
        "filter_size_surf": mapping.filter_size_surf,
        "point_filter_num": mapping.point_filter_num,
        "runtime_pos_log_enable": mapping.save_pose_log,
    }
    for param in root.findall("param"):
        if param.get("name") in overrides:
            root.remove(param)
    config.update(overrides)
    config["preprocess"]["blind"] = mapping.blind
    config["mapping"]["det_range"] = mapping.det_range
    config["pcd_save"].update(pcd_save_en=mapping.save_pcd, interval=-1)
    (cfg_dir / "mapping.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    launch = cfg_dir / "mapping.launch"
    ET.ElementTree(root).write(launch, encoding="utf-8", xml_declaration=True)

    # Include the unchanged top-level ROS parameter declarations in the snapshot.
    effective = deepcopy(config)
    for param in root.findall("param"):
        value = param.get("value")
        if value is not None:
            if param.get("type") == "bool":
                value = value.lower() in ("true", "1")
            else:
                value = yaml.safe_load(value)
            effective[param.get("name")] = value
    return effective


def write_rviz_config(workspace, path, settings):
    template = workspace / "src/FAST_LIO/rviz_cfg/helios16_mapping.rviz"
    with template.open(encoding="utf-8") as source:
        config = yaml.safe_load(source)
    displays = config["Visualization Manager"]["Displays"]
    clouds = [display for display in displays if display.get("Class") == "rviz/PointCloud2"
              and display.get("Topic") == "/cloud_registered"]
    if len(clouds) != 1:
        raise ValueError("无法定位 RViz 的 /cloud_registered 显示项")
    clouds[0].update({
        "Size (m)": settings.point_size_m,
        "Size (Pixels)": settings.point_size_px,
        "Style": settings.style,
        "Decay Time": settings.decay_time,
    })
    config.setdefault("Preferences", {})["PromptSaveOnExit"] = False
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
