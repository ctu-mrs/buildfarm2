#!/usr/bin/python3

# Resolves the branch of every package for the given variant to a commit sha, so the whole
# pipeline (deb build, coverage build, tests and the merge to release) works on the same commits,
# even when somebody pushes in the middle of it.
#
# Usage: pin_refs.py <variant> <output file>
# Output: one "<package> <sha>" line per package whose ref is a branch and could be resolved.

import os
import sys
import yaml
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "helpers"))
from ls_remote import ls_remote_heads

REPO_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
LISTS = ["mrs.yaml", "thirdparty.yaml", "nonbloom.yaml"]

def load_packages(variant):
    pkgs = {}
    for yml in LISTS:
        path = os.path.join(REPO_PATH, yml)
        if not os.path.exists(path):
            continue
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        for name, props in data.items():
            ref = props.get("git_refs", {}).get(variant)
            if ref and ref != "none":
                pkgs[name] = (props["source"], ref)
    return pkgs

def resolve(item):
    name, (url, ref) = item
    shas, error = ls_remote_heads(url, ref)
    # a missing sha means not a branch (a tag does not move) or no such branch, the clone decides
    return name, (shas or {}).get(ref), error

def main():
    if len(sys.argv) != 3:
        print(f"usage: {sys.argv[0]} <variant> <output file>")
        sys.exit(1)
    variant, out_path = sys.argv[1], sys.argv[2]

    pkgs = load_packages(variant)
    with ThreadPoolExecutor(max_workers=16) as pool:
        results = sorted(pool.map(resolve, pkgs.items()))

    # left unpinned, the clones and the merge fall back to the branch head, as before pinning;
    # failing here would stop the whole pipeline over a repository it may not even build
    for name, _, err in results:
        if err is not None:
            print(f"::warning::{sys.argv[0]}: could not resolve '{name}', using its branch head: {err}")

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w") as f:
        for name, sha, _ in results:
            if sha is not None:
                f.write(f"{name} {sha}\n")

    pinned = sum(1 for _, sha, _ in results if sha is not None)
    print(f"{sys.argv[0]}: pinned {pinned}/{len(results)} '{variant}' refs to {out_path}")

if __name__ == "__main__":
    main()
