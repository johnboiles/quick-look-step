#!/usr/bin/env python3
"""Inventory a Mach-O bridge's non-system dependency closure without loading it.

The consumer should hash every returned file and bind those hashes to its build.
Explicit search directories supplement LC_RPATH; distinct existing candidates
are reported as ambiguous instead of assuming one provider. No dylib is run.
"""
import argparse
import json
from pathlib import Path
import platform
import re
import subprocess
import sys


class DependencyError(RuntimeError):
    pass


def is_system(path):
    value = str(path)
    return value == "/usr/lib" or value.startswith("/usr/lib/") or value == "/System/Library" or value.startswith("/System/Library/")


def otool(flag, path):
    result = subprocess.run(["/usr/bin/otool", flag, str(path)], capture_output=True, text=True, check=False)
    if result.returncode:
        raise DependencyError(f"otool {flag} failed for {path}: {result.stderr.strip()}")
    return result.stdout


def parse_load_commands(text):
    rpaths, identities = [], set()
    for block in re.split(r"(?m)^Load command \d+\s*$", text):
        command = re.search(r"(?m)^\s*cmd (LC_[A-Z0-9_]+)\s*$", block)
        if not command:
            continue
        kind = command.group(1)
        field = "path" if kind == "LC_RPATH" else "name" if kind == "LC_ID_DYLIB" else None
        if not field:
            continue
        value = re.search(r"(?m)^\s*" + field + r" (.*?) \(offset \d+\)\s*$", block)
        if not value:
            raise DependencyError(f"Cannot parse {kind} from otool load commands")
        if kind == "LC_RPATH":
            if value.group(1) not in rpaths:
                rpaths.append(value.group(1))
        else:
            identities.add(value.group(1))
    return rpaths, identities


def parse_dependencies(text):
    dependencies = []
    for line in text.splitlines():
        match = re.match(r"^\s+(.*?) \(compatibility version .*\)\s*$", line)
        if match and match.group(1) not in dependencies:
            dependencies.append(match.group(1))
    return dependencies


def inventory(bridge, search_dirs=(), executable_dir=None):
    bridge = Path(bridge).resolve(strict=True)
    directories = tuple(Path(p).resolve(strict=True) for p in search_dirs)
    if any(not p.is_dir() for p in directories):
        raise DependencyError("Every search-dir must be a directory")
    executable_dir = Path(executable_dir).resolve(strict=True) if executable_dir else None
    files, systems, edges, visited_contexts = set(), set(), set(), set()
    inspections = {}

    def expand_location(value, loader):
        if value == "@loader_path" or value.startswith("@loader_path/"):
            return loader.parent / value.removeprefix("@loader_path").lstrip("/")
        if value == "@executable_path" or value.startswith("@executable_path/"):
            if executable_dir is None:
                raise DependencyError(f"{loader} needs @executable_path; pass --executable-dir")
            return executable_dir / value.removeprefix("@executable_path").lstrip("/")
        if value.startswith("/"):
            return Path(value)
        raise DependencyError(f"Unsupported relative runpath/dependency {value!r} in {loader}")

    def resolve(dependency, loader, runpaths):
        if is_system(dependency):
            return "system", dependency
        if dependency.startswith("@rpath/"):
            tail = dependency.removeprefix("@rpath/")
            candidates = [p / tail for p in (*runpaths, *directories)]
        else:
            candidates = [expand_location(dependency, loader)]
        resolved = set()
        for candidate in candidates:
            if is_system(candidate):
                # System dylibs can exist only in dyld's shared cache.
                resolved.add(("system", str(candidate)))
            elif candidate.is_file():
                canonical = candidate.resolve(strict=True)
                resolved.add(("system" if is_system(canonical) else "file", str(canonical)))
        if not resolved:
            raise DependencyError(f"Unresolved dependency {dependency!r} from {loader}; searched: " + ", ".join(map(str, candidates)))
        if len(resolved) != 1:
            raise DependencyError(f"Ambiguous dependency {dependency!r} from {loader}: " + ", ".join(sorted(p for _, p in resolved)))
        return next(iter(resolved))

    def visit(path, inherited):
        path = Path(path).resolve(strict=True)
        if path not in inspections:
            local, identities = parse_load_commands(otool("-l", path))
            inspections[path] = (local, identities, parse_dependencies(otool("-L", path)))
        local, identities, dependencies = inspections[path]
        runpaths = tuple(dict.fromkeys([expand_location(p, path) for p in local] + list(inherited)))
        context = (path, runpaths)
        if context in visited_contexts:
            return
        visited_contexts.add(context)
        files.add(str(path))
        for dependency in dependencies:
            if dependency in identities:
                continue
            kind, target = resolve(dependency, path, runpaths)
            edges.add((str(path), dependency, target, kind))
            if kind == "system":
                systems.add(target)
            else:
                visit(target, runpaths)

    visit(bridge, ())
    return {"platform": "macos", "files": sorted(files), "system_dependencies": sorted(systems),
            "bridge": str(bridge), "search_directories": list(map(str, directories)),
            "resolution": "LC_RPATH plus inherited loader runpaths and explicit search dirs; distinct candidates error",
            "edges": [{"loader": a, "dependency": b, "resolved": c, "kind": d} for a, b, c, d in sorted(edges)]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bridge", type=Path)
    parser.add_argument("--search-dir", action="append", default=[], type=Path)
    parser.add_argument("--executable-dir", type=Path)
    args = parser.parse_args()
    if platform.system() != "Darwin":
        parser.error("This dependency inventory uses macOS /usr/bin/otool")
    try:
        result = inventory(args.bridge, args.search_dir, args.executable_dir)
    except (DependencyError, OSError, RecursionError) as error:
        print(json.dumps({"error": str(error), "platform": "macos"}), file=sys.stderr)
        return 1
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
