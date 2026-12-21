# Shared by scripts/pin_refs.py and scripts/merge_push_to_release.sh.

import subprocess
import time

ATTEMPTS = 4

def ls_remote_heads(url, *branches, secret=""):
    """Returns ({branch: sha} for the branches that exist, None), or (None, error) once every
    attempt failed. Retried: GitHub outages fail it with 503s and connection timeouts."""
    for attempt in range(1, ATTEMPTS + 1):
        res = subprocess.run(["git", "ls-remote", "--heads", url, *branches], capture_output=True, text=True)
        if res.returncode == 0:
            shas = {}
            for line in res.stdout.splitlines():
                sha, ref = line.split("\t")
                # the patterns also match e.g. refs/heads/feature/<branch>, keep exact names only
                if ref.removeprefix("refs/heads/") in branches:
                    shas[ref.removeprefix("refs/heads/")] = sha
            return shas, None
        if attempt < ATTEMPTS:
            time.sleep(5 * 2 ** (attempt - 1))
    error = " ".join(res.stderr.split())
    return None, error.replace(secret, "***") if secret else error
