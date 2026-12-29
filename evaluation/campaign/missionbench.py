"""Offline input boundary for the upstream MissionBench public archives. No answer data in actor input."""

import argparse
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

import yaml


@dataclass(frozen=True)
class Brief:
    instruction: str
    max_actions: int
    step_m: float
    pitch_degrees: float
    fov_degrees: float


@dataclass(frozen=True)
class Episode:
    code: str
    environment: str
    category: str
    spawn: tuple
    brief: Brief
    config_path: str


def checked(zip_file, path):
    name = PurePosixPath(path)
    if (
        name.is_absolute()
        or ".." in name.parts
        or name.parts[0] != "dataset"
        or name.suffix != ".yaml"
    ):
        raise ValueError("invalid manifest path")
    if zip_file.getinfo(str(name)).file_size > 1_000_000:
        raise ValueError("oversize config")
    return yaml.safe_load(zip_file.read(str(name)))


def catalog(archive, split="unit"):
    with ZipFile(archive) as z:
        if split == "unit":
            paths = ["dataset/test_unittest_missions.yaml"]
        elif split == "test":
            paths = list(checked(z, "dataset/test_missions.yaml").values())
        else:
            raise ValueError("unknown split")
        cases = []
        for path in paths:
            for rel in checked(z, path).values():
                doc = checked(z, "dataset/" + rel)
                caps = doc["tolerances"]
                camera = doc["camera"]
                pose = doc["drone_start_pose"]
                brief = Brief(
                    doc["instruction"],
                    caps["MAX_ACTIONS"],
                    caps["MAX_STEP_SIZE"],
                    camera["pitch"],
                    camera["fov"],
                )
                if not (
                    type(brief.max_actions) is int
                    and 0 < brief.max_actions <= 100
                    and math.isfinite(brief.step_m)
                    and brief.step_m > 0
                    and len(brief.instruction.strip()) > 0
                ):
                    raise ValueError("invalid episode limits")
                initial = tuple(float(pose[k]) for k in ("x", "y", "z", "yaw"))
                if not all(map(math.isfinite, initial)):
                    raise ValueError("invalid spawn")
                code = hashlib.sha256(rel.encode()).hexdigest()[:12]
                cases.append(
                    Episode(
                        code,
                        doc["metadata"]["environment"],
                        doc["metadata"]["task_category"],
                        initial,
                        brief,
                        "dataset/" + rel,
                    )
                )
        if len(set(e.code for e in cases)) != len(cases):
            raise ValueError("duplicate mission")
        return cases


def summarize(archive):
    result = {}
    ids = set()
    for split in ("unit", "test"):
        items = catalog(archive, split)
        if split == "test":
            result["also_unit"] = sorted(ids.intersection(e.code for e in items))
            result["held_out"] = [e.code for e in items if e.code not in ids]
        ids.update(e.code for e in items)
        result[split] = dict(
            count=len(items),
            environments=dict(Counter(e.environment for e in items)),
            categories=dict(Counter(e.category for e in items)),
            codes=[e.code for e in items],
        )
    with ZipFile(archive) as z:
        result["configs"] = sum(
            p.endswith("/mission_config.yaml") for p in z.namelist()
        )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.archive), indent=2))
