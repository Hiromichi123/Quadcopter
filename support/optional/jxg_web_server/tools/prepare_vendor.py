#!/usr/bin/env python3
"""Restore the browser distributions omitted from the device export."""

import base64
import hashlib
import io
from pathlib import Path, PurePosixPath
import tarfile
from urllib.request import urlopen


REGISTRY = "https://registry.npmjs.org"
VENDOR = Path(__file__).resolve().parents[1] / "web" / "vendor"
PACKAGES = {
    "three": ("0.176.0", "PWRKYWQo23ojf9oZSlRGH8K09q7nRSWx6LY/HF/UUrMdYgN9i1e2OwJYHoQjwc6HF/4lvvYLC5YC1X8UJL2ZpA=="),
    "xterm": ("5.3.0", "8QqjlekLUFTrU6x7xck1MsPzPA571K5zNqWm0M0oroYEWVOptZ0+ubQSkQ3uxIEhcIHRujJy6emDWX4A7qyFzg=="),
    "xterm-addon-fit": ("0.8.0", "yj3Np7XlvxxhYF/EJ7p3KHaMt6OdwQ+HDu573Vx1lRXsVxOcnVJs51RgjZOouIZOczTsskaS+CpXspK81/DLqw=="),
    "ml-matrix": ("6.12.1", "TJ+8eOFdp+INvzR4zAuwBQJznDUfktMtOB6g/hUcGh3rcyjxbz4Te57Pgri8Q9bhSQ7Zys4IYOGhFdnlgeB6Lw=="),
    "codemirror": ("5.65.18", "Gaz4gHnkbHMGgahNt3CA5HBk5lLQBqmD/pBgeB4kQU6OedZmqMBjlRF0LSrp2tJ4wlLNPm2FfaUd1pDy0mdlpA=="),
}


def archive_for(name):
    version, sha512 = PACKAGES[name]
    with urlopen(f"{REGISTRY}/{name}/-/{name}-{version}.tgz", timeout=30) as response:
        data = response.read()
    if hashlib.sha512(data).digest() != base64.b64decode(sha512):
        raise RuntimeError(f"Integrity check failed for {name}@{version}")
    return tarfile.open(fileobj=io.BytesIO(data), mode="r:gz")


def write_asset(relative_path, content):
    destination = VENDOR / relative_path
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_bytes(content)


def copy_files(name, files):
    with archive_for(name) as archive:
        for source, destination in files.items():
            with archive.extractfile(f"package/{source}") as asset:
                write_asset(destination, asset.read())


def install_codemirror():
    files = {
        "lib/codemirror.js": "codemirror/codemirror.min.js",
        "lib/codemirror.css": "codemirror/codemirror.min.css",
        "addon/dialog/dialog.js": "codemirror/addon/search/dialog.js",
        "addon/dialog/dialog.css": "codemirror/addon/search/dialog-local.css",
        "LICENSE": "codemirror/LICENSE",
    }
    with archive_for("codemirror") as archive:
        for member in archive:
            path = PurePosixPath(member.name)
            if (not member.isfile() or len(path.parts) < 3 or path.parts[0] != "package"
                    or path.parts[1] not in {"addon", "mode", "theme"}
                    or ".." in path.parts or path.suffix not in {".js", ".css"}):
                continue
            relative = PurePosixPath(*path.parts[1:])
            # The console uses the deployed .min paths. The npm package
            # provides the same modules in unminified form.
            files.setdefault(str(relative), str("codemirror" / relative.with_suffix(".min" + path.suffix)))
        for source, destination in files.items():
            with archive.extractfile(f"package/{source}") as asset:
                write_asset(destination, asset.read())


def main():
    three_files = {
        "build/three.module.js": "three/three.module.js",
        "build/three.core.js": "three/three.core.js",
        "LICENSE": "three/LICENSE",
    }
    for addon in ("controls/OrbitControls.js", "renderers/CSS2DRenderer.js",
                  "loaders/OBJLoader.js", "loaders/STLLoader.js"):
        three_files[f"examples/jsm/{addon}"] = f"three/addons/{addon}"
    copy_files("three", three_files)
    copy_files("xterm", {
        "lib/xterm.js": "xterm/xterm.js", "css/xterm.css": "xterm/xterm.css", "LICENSE": "xterm/LICENSE",
    })
    copy_files("xterm-addon-fit", {
        "lib/xterm-addon-fit.js": "xterm/fit-addon.js", "LICENSE": "xterm/addon-fit-LICENSE",
    })
    copy_files("ml-matrix", {"matrix.umd.js": "ml-matrix.umd.js", "LICENSE": "ml-matrix-LICENSE"})
    write_asset("ml-matrix.js", b"""import './ml-matrix.umd.js';
export const { Matrix, inverse } = globalThis.mlMatrix;
""")
    install_codemirror()
    print(f"Browser dependencies prepared in {VENDOR}")


if __name__ == "__main__":
    main()
