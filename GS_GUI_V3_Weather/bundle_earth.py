"""Rebuild the offline browser assets from the pinned upstream npm tarball."""

import base64
import hashlib
import tarfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PACKAGE = "cesium-1.124.0.tgz"
SHA512 = "FDfjr7sWLeYkrblW50KXXbe2vsLuKmY6BY/gFDCjntQBdmQs0uWuOhtM0rW+V4510IgqQj4MYLK8CHOOChvA8w=="


def build():
    source = ROOT / ".runtime" / PACKAGE
    if hashlib.sha512(source.read_bytes()).digest() != base64.b64decode(SHA512):
        raise ValueError("Unexpected Cesium package checksum")
    with (
        tarfile.open(source) as archive,
        zipfile.ZipFile(ROOT / "cesium-1.124.zip", "w") as out,
    ):
        for entry in archive:
            if not entry.isfile():
                continue
            name = entry.name.removeprefix("package/")
            if name.startswith("Build/Cesium/"):
                name = name.removeprefix("Build/Cesium/")
                if name in ("index.js", "index.cjs"):
                    continue
            elif name not in (
                "ThirdParty.json",
                "ThirdParty.extra.json",
                "LICENSE.md",
                "package.json",
            ):
                continue
            out.writestr(
                zipfile.ZipInfo(name),
                archive.extractfile(entry).read(),
                compress_type=zipfile.ZIP_DEFLATED,
            )


if __name__ == "__main__":
    build()
