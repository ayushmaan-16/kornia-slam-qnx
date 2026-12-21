#!/usr/bin/env python3
"""Extract official Debian Bookworm QEMU packages into an isolated Linux prefix."""
import argparse
import hashlib
import json
import lzma
from pathlib import Path
import re
import subprocess
import urllib.request

SOURCES = [
    ("https://deb.debian.org/debian/", "dists/bookworm/main/binary-amd64/Packages.xz"),
    ("https://security.debian.org/debian-security/", "dists/bookworm-security/main/binary-amd64/Packages.xz"),
]


def read_index(base, index):
    print(f"Reading official package index: {base}{index}", flush=True)
    with urllib.request.urlopen(base + index, timeout=90) as response:
        text = lzma.decompress(response.read()).decode()
    packages = {}
    for paragraph in text.split("\n\n"):
        fields = {}
        for line in paragraph.splitlines():
            if line and not line.startswith(" ") and ": " in line:
                key, value = line.split(": ", 1)
                fields[key] = value
        if "Package" in fields and fields.get("Architecture") in ("amd64", "all"):
            fields["base"] = base
            packages[fields["Package"]] = fields
    return packages


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, default=Path.home()/"qnx-work/qemu-bookworm")
    parser.add_argument("--packages", nargs="+", default=["qemu-system-x86", "qemu-system-common", "qemu-system-data", "seabios"])
    args = parser.parse_args()
    if any(not re.fullmatch(r"[a-z0-9][a-z0-9+.-]*", name) for name in args.packages):
        parser.error("invalid package name")
    prefix = args.prefix.resolve()
    downloads, root = prefix/"downloads", prefix/"root"
    downloads.mkdir(parents=True, exist_ok=True)
    root.mkdir(exist_ok=True)
    packages = {}
    for base, index in SOURCES:
        for name, fields in read_index(base, index).items():
            if name not in packages or subprocess.run(["dpkg", "--compare-versions", fields["Version"], "gt", packages[name]["Version"]]).returncode == 0:
                packages[name] = fields
    manifest_path = prefix/"packages.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    for name in args.packages:
        if name not in packages:
            raise SystemExit(f"Package not found: {name}")
        info = packages[name]
        relative = Path(info["Filename"])
        if relative.is_absolute() or ".." in relative.parts:
            raise RuntimeError("unsafe package path")
        target = downloads/relative.name
        if not target.exists() or hashlib.sha256(target.read_bytes()).hexdigest() != info["SHA256"]:
            print(f"Downloading {name} {info['Version']}", flush=True)
            with urllib.request.urlopen(info["base"] + str(relative), timeout=120) as response:
                data = response.read()
            if len(data) != int(info["Size"]) or hashlib.sha256(data).hexdigest() != info["SHA256"]:
                raise RuntimeError("package size/SHA256 mismatch")
            target.write_bytes(data)
        subprocess.run(["dpkg-deb", "-x", str(target), str(root)], check=True)
        manifest[name] = {k:info[k] for k in ("Version", "SHA256", "Filename", "base")}
    manifest_path.write_text(json.dumps(manifest, indent=2)+"\n")
    print(f"Extracted packages under {root}; host packages were not replaced.", flush=True)


if __name__ == "__main__":
    main()
