#!/bin/bash

set -e

trap 'last_command=$current_command; current_command=$BASH_COMMAND' DEBUG
trap 'echo "$0: \"${last_command}\" command failed with exit code $?"' ERR

MY_PATH=`dirname "$0"`
MY_PATH=`( cd "$MY_PATH" && pwd )`
export REPO_PATH=$MY_PATH/..
export ARCH=$(dpkg-architecture -qDEB_HOST_ARCH)
export LOCATION=/tmp/git

# || exit: the ERR trap would print the whole script below as the failed command
python3 - << 'PYEOF' || exit $?
import os, sys, subprocess, yaml
from concurrent.futures import ThreadPoolExecutor

REPO_PATH = os.environ.get("REPO_PATH", ".")
sys.path.insert(0, os.path.join(REPO_PATH, "scripts", "helpers"))
from ls_remote import ls_remote_heads
PUSH_TOKEN = os.environ.get("PUSH_TOKEN", "")
LOCATION = os.environ.get("LOCATION", "/tmp/git")
ARCH = os.environ.get("ARCH", "amd64")
PINNED_REFS = os.environ.get("PINNED_REFS", "")

# the commits the pipeline built and tested (scripts/pin_refs.py), merged instead of the branch
# head, which may have moved on since; without the file the branch head is merged
PINNED = {}
if PINNED_REFS and os.path.exists(PINNED_REFS):
    with open(PINNED_REFS) as f:
        PINNED = dict(line.split() for line in f if line.strip())
    print(f"[fast_merge_push] Merging the {len(PINNED)} commits pinned at the start of the pipeline")

def load_packages():
    pkgs = []
    for yml in ["mrs.yaml", "thirdparty.yaml", "nonbloom.yaml"]:
        path = os.path.join(REPO_PATH, yml)
        if not os.path.exists(path):
            continue
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        for name, props in data.items():
            if ARCH not in props.get("architecture", []):
                continue
            url = props.get("source", "")
            refs = props.get("git_refs", {})
            rel = refs.get("stable")
            test = refs.get("testing")
            if rel and test and rel != "none" and test != "none":
                pkgs.append({
                    "name": name,
                    "url": url,
                    "release_branch": rel,
                    "testing_branch": test,
                })
    return pkgs

def check_branch_status(pkg):
    url = pkg["url"]
    auth_url = url.replace("https://", f"https://{PUSH_TOKEN}@") if PUSH_TOKEN else url
    rel = pkg["release_branch"]
    test = pkg["testing_branch"]

    shas, error = ls_remote_heads(auth_url, rel, test, secret=PUSH_TOKEN)
    if error is not None:
        # used to read as "nothing to merge" and silently held the package back
        print(f"::error::[fast_merge_push] {pkg['name']}: could not read its branches: {error}")
        return pkg, False, None, None, error

    rel_sha = shas.get(rel)
    head_sha = shas.get(test)
    test_sha = PINNED.get(pkg["name"], head_sha) if head_sha is not None else None
    if test_sha != head_sha:
        print(f"[fast_merge_push] {pkg['name']}: {test} moved to {head_sha[:7]} after the pipeline started, merging the pinned {test_sha[:7]}")
    needs_merge = (test_sha is not None) and (rel_sha != test_sha)
    return pkg, needs_merge, rel_sha, test_sha, None

packages = load_packages()
print(f"[fast_merge_push] Checking {len(packages)} repositories in parallel (arch: {ARCH})...")

with ThreadPoolExecutor(max_workers=16) as pool:
    results = list(pool.map(check_branch_status, packages))

to_merge = [r[:4] for r in results if r[1]]
failed = [r[0]["name"] for r in results if r[4] is not None]
already_synced = len(results) - len(to_merge) - len(failed)

print(f"[fast_merge_push] {already_synced}/{len(results)} repositories already up-to-date.")

def finish():
    # the others are merged first, then the run fails so the unread ones get noticed
    if failed:
        print(f"::error::[fast_merge_push] Could not check {len(failed)} repositories, they were not merged: {', '.join(failed)}")
        sys.exit(1)
    sys.exit(0)

if not to_merge:
    if not failed:
        print("[fast_merge_push] All repositories are up-to-date! No merges or pushes needed.")
    finish()

print(f"[fast_merge_push] {len(to_merge)} repositories need merging:")
for p, _, rel_sha, test_sha in to_merge:
    r_short = rel_sha[:7] if rel_sha else "none"
    t_short = test_sha[:7] if test_sha else "none"
    print(f"  • {p['name']}: {p['release_branch']} ({r_short}) <- {p['testing_branch']} ({t_short})")

os.makedirs(LOCATION, exist_ok=True)

for p, _, rel_sha, test_sha in to_merge:
    pkg = p["name"]
    raw_url = p["url"]
    auth_url = raw_url.replace("https://", f"https://{PUSH_TOKEN}@") if PUSH_TOKEN else raw_url
    rel = p["release_branch"]
    test = p["testing_branch"]
    pkg_dir = os.path.join(LOCATION, pkg)

    print(f"\n[fast_merge_push] Processing '{pkg}'...")
    if os.path.exists(pkg_dir):
        subprocess.run(["rm", "-rf", pkg_dir], check=True)

    clone_branch = rel if rel_sha is not None else test
    print(f"[fast_merge_push] Cloning '{clone_branch}'...")
    subprocess.run(["git", "clone", auth_url, "--branch", clone_branch, pkg_dir], check=True)
    subprocess.run(["git", "-C", pkg_dir, "config", "user.name", "cturmrsbot"], check=True)
    subprocess.run(["git", "-C", pkg_dir, "config", "user.email", "154206578+cturmrsbot@users.noreply.github.com"], check=True)
    # a force push to the testing branch after the pinning dropped the pinned commit: GitHub still
    # serves it by sha, so merging it would bring the dropped commits back into the release branch
    if subprocess.run(["git", "-C", pkg_dir, "merge-base", "--is-ancestor", test_sha, f"origin/{test}"], capture_output=True).returncode != 0:
        print(f"::warning::[fast_merge_push] {pkg}: the pinned {test_sha[:7]} is no longer in '{test}', not merging, the next run picks up the new head")
        continue

    if rel_sha is None:
        print(f"[fast_merge_push] Creating new branch '{rel}' from '{test}'...")
        subprocess.run(["git", "-C", pkg_dir, "checkout", "-b", rel, test_sha], check=True)
        subprocess.run(["git", "-C", pkg_dir, "push", "-u", "origin", rel], check=True)
    else:
        print(f"[fast_merge_push] Merging '{test}' ({test_sha[:7]}) into '{rel}'...")
        subprocess.run(["git", "-C", pkg_dir, "merge", test_sha, "-m", f"Merge {test} into {rel}"], check=True)
        print(f"[fast_merge_push] Dry-run pushing '{rel}'...")
        subprocess.run(["git", "-C", pkg_dir, "push", "--dry-run"], check=True)
        print(f"[fast_merge_push] Pushing '{rel}'...")
        subprocess.run(["git", "-C", pkg_dir, "push", "origin", rel], check=True)

print("\n[fast_merge_push] All merges completed successfully!")
finish()
PYEOF
