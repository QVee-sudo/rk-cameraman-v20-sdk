"""两端用同一份生效参数计算会话摘要，避免跨场景串用旧参考。"""

import json
import math
from hashlib import sha256
from pathlib import Path

import yaml


def load_profile(path):
    config = yaml.safe_load(Path(path).read_text())
    for key, value in config.items():
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"参数 {key} 必须为正的有限值")
    if config["scale_metric"] not in ("area", "height") or config["loss_strategy"] not in (
        "hold",
        "search",
    ):
        raise ValueError("构图尺度或失锁策略无效")
    if (
        not 0 < config["target_height_fraction"] < 1
        or config["observation_sim_ms"] <= 1000 / config["rgb_2d_hz"]
    ):
        raise ValueError("构图尺度或观测时效无效")
    return config


def config_id(config):
    return sha256(json.dumps(config, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
