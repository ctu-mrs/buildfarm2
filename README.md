# MRS Buildfarm

This package defines the Github Workflows for build MRS debian packages.

## MRS ROS packages

MRS ROS packages are defined in [mrs.yaml](./mrs.yaml).

## Third-party ROS packages

Third-party ROS packages are defined in [thirdparty.yaml](./thirdparty.yaml).

## Non-ROS packages

Non-ROS (not build by bloom) packages are defined in [nonbloom.yaml](./nonbloom.yaml).

## Workflows

Github workflows are located in [.github/workflows](.github/workflows).

## CI Script

The workflows utilize common scripts from [ci_scripts](https://github.com/ctu-mrs/ci_scripts).

## Nix overlay

Entries with `nix: true` in `mrs.yaml`, `thirdparty.yaml` and `nonbloom.yaml` are built into the [nix-mrs-overlay](https://github.com/ctu-mrs/nix-mrs-overlay) (from their `unstable` ref).
By default, every package in the repository goes in.
To build only some of them, list them in `nix_packages`:

```yaml
mrs_uav_system:
  ...
  nix: true
  nix_packages: [mrs_uav_system] # skip mrs_uav_system_full
```

The other packages in the repository get a `COLCON_IGNORE` during the overlay's `deps.json` generation (`scripts/helpers/select_nix_packages.py`).
A name that is not found in the repository fails the overlay CI.
