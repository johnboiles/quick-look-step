#!/usr/bin/env python3
"""Fetch pinned official OCCT headers; use installed FreeCAD dylibs read-only.

No build or installation is performed. Dependencies stay in ignored third_party/.
An optional --archive avoids network access. Linux/Windows should normally use
their own matched OCCT development package instead of this Mac bootstrap.
"""
import argparse
import hashlib
from pathlib import Path
import tarfile
import urllib.request

VERSION = "7.8.1"
SOURCE_NAME = "OCCT-7_8_1"
URL = "https://github.com/Open-Cascade-SAS/OCCT/archive/refs/tags/V7_8_1.tar.gz"
SHA256 = "7321af48c34dc253bf8aae3f0430e8cb10976961d534d8509e72516978aa82f5"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    third = root / "third_party"
    third.mkdir(exist_ok=True)
    archive = args.archive or third / "occt-7.8.1.tar.gz"
    if not archive.exists():
        print(f"Downloading {URL}")
        urllib.request.urlretrieve(URL, archive)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    if digest != SHA256:
        raise SystemExit(f"Archive checksum mismatch: {digest}; expected {SHA256}")
    source = third / SOURCE_NAME
    if not source.exists():
        with tarfile.open(archive) as tar:
            # Require all archive members beneath the pinned source directory.
            for member in tar.getmembers():
                # TarInfo omits '/' on the verified archive's empty root entry.
                # Match the offline release wrapper; retain every check below.
                if member.name == SOURCE_NAME and member.isdir() and member.size == 0:
                    member.name += "/"
                if not member.name.startswith(SOURCE_NAME + "/"):
                    raise SystemExit("Unexpected archive root")
                target = (third / member.name).resolve()
                if not target.is_relative_to(third.resolve()):
                    raise SystemExit("Unsafe archive path")
                if member.issym() or member.islnk():
                    raise SystemExit("Unexpected archive link")
            tar.extractall(third)
    include = third / f"occt-{VERSION}" / "include"
    include.mkdir(parents=True, exist_ok=True)
    count = 0
    for header in sorted((source / "src").glob("*/*")):
        if header.suffix not in {".hxx", ".lxx", ".gxx", ".h"}:
            continue
        target = include / header.name
        if target.exists() and target.resolve() != header.resolve():
            raise SystemExit(f"Duplicate header basename: {header.name}")
        if not target.exists():
            target.symlink_to("../../" + header.relative_to(third).as_posix())
        count += 1
    print(f"Prepared {count} headers at {include}")
    print("Use matching OCCT 7.8.1 libraries; macOS bootstrap default:")
    print("/Applications/FreeCAD.app/Contents/Resources/lib")


if __name__ == "__main__":
    main()
