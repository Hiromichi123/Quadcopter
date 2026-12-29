"""Install a public MissionBench Linux scene in its own directory, without modifying the upstream checkout."""

import argparse
from pathlib import Path, PurePosixPath
import shutil
from tempfile import TemporaryDirectory
from zipfile import ZipFile
import stat


def unpack(root, name):
    scene = root / "envs" / name
    exe = Path("Blocks/Binaries/Linux/Blocks")
    if (scene / exe).is_file():
        return scene / exe
    scene.parent.mkdir(parents=True, exist_ok=True)
    with (
        ZipFile(root / f"{name}.zip") as z,
        TemporaryDirectory(dir=scene.parent) as temp,
    ):
        area = Path(temp)
        total = sum(i.file_size for i in z.infolist())
        if total > 150 * 1024**3 or total + 25 * 1024**3 > shutil.disk_usage(root).free:
            raise ValueError("scene exceeds available storage")
        for info in z.infolist():
            path = PurePosixPath(info.filename)
            if (
                path.is_absolute()
                or ".." in path.parts
                or stat.S_ISLNK(info.external_attr >> 16)
            ):
                raise ValueError(f"unsafe entry {path}")
            if info.is_dir():
                continue
            dest = area / path
            dest.parent.mkdir(exist_ok=True, parents=True)
            with z.open(info) as src, dest.open("xb") as out:
                shutil.copyfileobj(src, out, 2**20)
            if info.external_attr >> 16 & 0o111:
                dest.chmod(0o755)
        found = list(area.rglob(str(exe)))
        if len(found) != 1:
            raise ValueError("expected one Linux Blocks binary")
        found[0].chmod(0o755)
        if scene.exists():
            raise FileExistsError(scene)
        found[0].parents[3].rename(scene)
    return scene / exe


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("scene", choices=("NHEnv", "CityEnv", "ForestEnv"))
    args = parser.parse_args()
    print(unpack(args.root, args.scene))
