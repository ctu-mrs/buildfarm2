#!/usr/bin/python3

# Restricts which packages from a cloned repository end up in the Nix overlay.
#
# usage: select_nix_packages.py <list.yaml> <entry> <cloned_repo_dir>
#
# If the yaml entry has a `nix_packages` list, every ROS package (package.xml)
# and non-ROS package (nix_package.json) in the clone whose name is not in the
# list gets a COLCON_IGNORE file, so extract_deps_json.py skips it.
# Without `nix_packages`, all packages in the repository are kept.

import json
import os
import re
import sys
import xml.etree.ElementTree as ET

import yaml


def package_name(directory, files):

    if "package.xml" in files:
        with open(os.path.join(directory, "package.xml"), "r", encoding="utf-8") as f:
            content = re.sub(r'<!\s*--[^>]*--\s*>', '', f.read(), flags=re.DOTALL).strip()
        try:
            name = ET.fromstring(content).find("name")
        except ET.ParseError:
            return None
        return name.text.strip() if name is not None and name.text else None

    if "nix_package.json" in files:
        try:
            with open(os.path.join(directory, "nix_package.json"), "r") as f:
                return json.load(f).get("name")
        except (OSError, ValueError):
            return None

    return None


def find_packages(root):
    """ Walks the tree the same way extract_deps_json.py does: name -> directory. """

    packages = {}

    for directory, dirs, files in os.walk(root):

        if ".git" in dirs:
            dirs.remove(".git")

        if "COLCON_IGNORE" in files:
            dirs[:] = []
            continue

        name = package_name(directory, files)

        if name:
            packages[name] = directory

    return packages


def main():

    if len(sys.argv) != 4:
        print("usage: select_nix_packages.py <list.yaml> <entry> <cloned_repo_dir>", file=sys.stderr)
        sys.exit(1)

    yaml_file, entry, repo_dir = sys.argv[1:]

    with open(yaml_file, "r") as f:
        data = yaml.safe_load(f)

    selected = data.get(entry, {}).get("nix_packages")

    if selected is None:
        return

    if not isinstance(selected, list) or not all(isinstance(x, str) for x in selected):
        print(f"{entry}: 'nix_packages' must be a list of package names", file=sys.stderr)
        sys.exit(1)

    selected = set(selected)

    for name, directory in find_packages(repo_dir).items():
        if name not in selected:
            open(os.path.join(directory, "COLCON_IGNORE"), "a").close()
            print(f"{entry}: excluding '{name}' from the Nix overlay")

    # every requested package must still be visible to extract_deps_json.py
    missing = selected - set(find_packages(repo_dir))

    if missing:
        print(f"{entry}: 'nix_packages' lists packages not found in the repository: {sorted(missing)}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
