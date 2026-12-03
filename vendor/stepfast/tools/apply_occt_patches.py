#!/usr/bin/env python3
"""Apply/verify the exact reviewed OCCT patch on a private source extraction.

No downloads, builds, imports, installed headers, archives or provider edits.
Run after setup_occt.py and before build_occt_static.sh configure. Python 3.9+.
The official archive remains unchanged. A report records every allowed delta.
"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import re
import tarfile

MANIFEST = "patches/occt-7.8.1/ap242-invisible-item/manifest.json"
MANIFEST_SHA256 = "90d63e9fec24d432aeb7671308ef3573603d30c0e7ddb92f15b3e9d94bf5614c"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha_bytes(data):
    return hashlib.sha256(data).hexdigest()


def pin(path):
    path = Path(path).resolve(strict=True)
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": str(path), "bytes": path.stat().st_size,
            "sha256": digest.hexdigest()}


def load_patch_set():
    path = Path(__file__).resolve().parents[1] / MANIFEST
    manifest_bytes = path.read_bytes()
    require(sha_bytes(manifest_bytes) == MANIFEST_SHA256,
            "Reviewed OCCT patch manifest differs")
    manifest = json.loads(manifest_bytes)
    patch = path.parent / manifest["patch"]["file"]
    require(pin(patch)["sha256"] == manifest["patch"]["sha256"],
            "Reviewed OCCT patch differs")
    return manifest, {"manifest": pin(path), "patch": pin(patch),
                      "applicator": pin(__file__)}


def patched_files(originals, patch_bytes):
    """Apply pinned unified hunks at exact original offsets, with no fuzzy match.

    This intentionally implements only the syntax used by our pinned patch.
    Every context/removal line and both hunk lengths are checked; resulting
    whole-file hashes are checked by the caller against the reviewed manifest.
    """
    lines = patch_bytes.splitlines(keepends=True)
    result = {}
    at = 0
    while at < len(lines):
        require(lines[at].startswith(b"--- a/"), "Expected original patch path")
        name = lines[at][6:].rstrip(b"\n").decode("ascii")
        at += 1
        require(at < len(lines) and lines[at] == b"+++ b/" + name.encode() + b"\n",
                "Patch destination differs")
        at += 1
        require(name in originals and name not in result, "Unexpected patch file")
        source = originals[name].splitlines(keepends=True)
        output = []
        cursor = 0
        hunks = 0
        while at < len(lines) and not lines[at].startswith(b"--- a/"):
            header = re.fullmatch(rb"@@ -(\d+),(\d+) \+(\d+),(\d+) @@\n", lines[at])
            require(header is not None, "Expected exact pinned hunk syntax")
            old_start, old_count, new_start, new_count = map(int, header.groups())
            begin = old_start - 1
            require(cursor <= begin <= len(source), "Hunk original offset differs")
            output.extend(source[cursor:begin])
            cursor = begin
            require(len(output) == new_start - 1, "Hunk destination offset differs")
            at += 1
            used_old = used_new = 0
            while at < len(lines) and not lines[at].startswith((b"@@ ", b"--- a/")):
                line = lines[at]
                require(line[:1] in (b" ", b"-", b"+"), "Unexpected hunk line")
                if line[:1] in (b" ", b"-"):
                    require(cursor < len(source) and source[cursor] == line[1:],
                            "Hunk original bytes differ")
                    cursor += 1
                    used_old += 1
                if line[:1] in (b" ", b"+"):
                    output.append(line[1:])
                    used_new += 1
                at += 1
            require((used_old, used_new) == (old_count, new_count),
                    "Hunk line counts differ")
            hunks += 1
        require(hunks > 0, "Patch file has no hunks")
        output.extend(source[cursor:])
        result[name] = b"".join(output)
    require(result.keys() == originals.keys(), "Patch file set differs")
    return result


def verify_source(source, archive, state="patched"):
    """Check every original regular file; accept only declared exact postimages.

    Also reject extra regular files/symlinks in this source-only tree. Build
    products and application records belong outside the private extraction.
    No source writes occur here; configure uses this same function.
    """
    require(state in ("original", "patched"), "Unknown source state")
    manifest, identities = load_patch_set()
    source = Path(source).resolve(strict=True)
    archive_identity = pin(archive)
    require(archive_identity["sha256"] == manifest["archive"]["sha256"],
            "Official OCCT archive differs")
    require(source.is_dir() and source.name == manifest["archive"]["root"],
            "Expected private OCCT-7_8_1 extraction")
    declared = {entry["path"]: entry for entry in manifest["files"]}
    expected_paths = set()
    differences = []
    originals = {}
    prefix = manifest["archive"]["root"] + "/"
    with tarfile.open(archive_identity["path"], "r:gz") as original:
        for member in original:
            if not member.isfile():
                require(member.isdir(), "Unexpected official archive member type")
                continue
            require(member.name.startswith(prefix), "Unexpected archive root")
            relative = member.name[len(prefix):]
            require(relative not in expected_paths, "Duplicate archive member")
            expected_paths.add(relative)
            path = source / relative
            require(path.is_file() and not path.is_symlink()
                    and path.resolve().is_relative_to(source),
                    "Missing/nonregular source member: " + relative)
            payload = original.extractfile(member).read()
            upstream_sha = sha_bytes(payload)
            entry = declared.get(relative)
            expected_sha = upstream_sha
            if entry is not None:
                require(upstream_sha == entry["before_sha256"]
                        and len(payload) == entry["before_bytes"],
                        "Declared original differs from official archive")
                originals[relative] = payload
                if state == "patched":
                    expected_sha = entry["after_sha256"]
                    differences.append(dict(entry, archive_sha256=upstream_sha))
            actual = pin(path)
            require(actual["sha256"] == expected_sha,
                    "Source differs from permitted " + state + " image: " + relative)
            if entry is not None:
                size_key = "after_bytes" if state == "patched" else "before_bytes"
                require(actual["bytes"] == entry[size_key], "Source byte count differs")
    require(originals.keys() == declared.keys(), "Declared source member absent")
    actual_paths = set()
    for path in source.rglob("*"):
        require(not path.is_symlink(), "Unexpected source symlink: " + str(path))
        if path.is_file():
            actual_paths.add(path.relative_to(source).as_posix())
    require(actual_paths == expected_paths, "Source-only file set differs from archive")
    images = patched_files(originals, Path(identities["patch"]["path"]).read_bytes())
    for name, payload in images.items():
        require(sha_bytes(payload) == declared[name]["after_sha256"]
                and len(payload) == declared[name]["after_bytes"],
                "Applied patch does not produce reviewed postimage")
    record = {"patch_set": manifest["id"], "state": state,
              "source": str(source), "archive": archive_identity,
              "archive_verified": True,
              "source_archive_files_checked": len(expected_paths),
              "source_archive_differences": differences,
              "source_file_set_exact": True, "identities": identities}
    return record, images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("apply", "verify"))
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    require(not args.report.exists(), "Use a new application/verification report path")
    require(not args.report.resolve().is_relative_to(args.source.resolve()),
            "Keep patch reports outside the source extraction")
    state = "original" if args.operation == "apply" else "patched"
    before, images = verify_source(args.source, args.archive, state)
    if args.operation == "apply":
        # All archive/tree/context/postimage checks finish before either write.
        # No repeat/repair mode: a second apply requires a fresh extraction.
        for name, payload in images.items():
            (args.source / name).write_bytes(payload)
        after, _ = verify_source(args.source, args.archive, "patched")
    else:
        after = before
    record = {"status": "passed", "operation": args.operation,
              "finished_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
              "before": before, "after": after,
              "archive_modified": False, "compiled_or_imported": False}
    with args.report.open("x") as stream:
        stream.write(json.dumps(record, indent=2) + "\n")
    print(json.dumps({"status": "passed", "report": pin(args.report)}))


if __name__ == "__main__":
    main()
