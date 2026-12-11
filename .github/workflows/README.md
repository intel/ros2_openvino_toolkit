# GitHub Actions Workflows & Release Runbook

This directory contains the CI, packaging, backport, and release workflows for `ros2_openvino_toolkit`.

## Workflow Overview

| Workflow | File | Triggers | Purpose |
|---|---|---|---|
| **Ubuntu-24.04-Jazzy-CI** | [ubuntu-24.04-jazzy.yml](./ubuntu-24.04-jazzy.yml) | Push / PR on `main`, `ros2_jazzy`; `workflow_dispatch` | Builds all packages, runs model-free gtests (`unittest_phase1Runtime`, `unittest_phase2Extensibility`, `unittest_phase3Ros2`), and compiles/runs an external downstream CMake consumer linking `openvino_wrapper_lib::openvino_wrapper_lib`. |
| **Code Format** | [code_format.yml](./code_format.yml) | Push / PR | Runs super-linter (`clang-format`, `flake8`, `pylint`, `yamllint`, `markdownlint`, `shellcheck`, etc.). |
| **Debian_Package** | [debian-package.yml](./debian-package.yml) | Push / PR on `main`, `ros2_jazzy`; tags `jazzy/*`; `workflow_dispatch` | Verifies `CHANGELOG.md` covers all `*/debian/changelog` versions (`extract_release_notes.py --check`), builds all 5 `.deb` packages (`make package`), and tests clean-container install + `ldd` (`make test-package`). On `<distro>/*` tags, extracts notes from `CHANGELOG.md` and publishes the `.tar.gz` bundle + `.sha256` checksum as a GitHub Release. |
| **Backport_to_Distros** | [backport-to-distros.yml](./backport-to-distros.yml) | Merged PR to `main` with `backport` / `backport:<distro>` label; `workflow_dispatch` | Cherry-picks the merged PR onto `ros2_jazzy`, `ros2_humble`, and/or `ros2_lyrical`, rewrites `ros-jazzy-` / `noble;` in modified `debian/control` and `debian/changelog`, opens backport PRs labeled `automated-backport` + `distro:<distro>`, and comments local conflict-resolution steps if any branch conflicts. |
| **Distro_Integration_Test** | [distro-integration-test.yml](./distro-integration-test.yml) | PR (`labeled`, `synchronize`, `reopened`) with `distro:humble` / `distro:jazzy` / `distro:lyrical`; `workflow_dispatch` | Runs OS-specific integration testing per distro (`ubuntu-22.04`/`ros:humble-ros-base`, `ubuntu-24.04`/`ros:jazzy-ros-base`, `ubuntu-24.04`/`ros:lyrical-ros-base`): `CHANGELOG.md` check, colcon build + model-free gtests + downstream CMake check, `.deb` build + `test_debs.sh`, and CPU `test_functional.sh` pipelines. |
| **Security_Scan** | [security-scan.yml](./security-scan.yml) | PR on `main`, `ros2_humble`, `ros2_jazzy`, `ros2_lyrical`; `workflow_dispatch` | Runs Bandit (Python SAST, failing on Medium+ severity), Trivy filesystem scanning (`vuln`, `secret`, `misconfig`), and Trivy Docker image scanning (failing on fixable `HIGH`/`CRITICAL` findings), uploading SARIF reports to GitHub Code Scanning. |

## Labels & Optional Secrets

| Label | Used By | Effect |
|---|---|---|
| `backport` | `Backport_to_Distros` | On merge to `main`, creates backport PRs for `ros2_jazzy`, `ros2_humble`, and `ros2_lyrical`. |
| `backport:jazzy` / `backport:humble` / `backport:lyrical` | `Backport_to_Distros` | On merge to `main`, creates a backport PR only for the named distro branch(es). |
| `automated-backport` | `Backport_to_Distros` | Applied automatically to generated backport PRs for easy filtering. |
| `distro:jazzy` / `distro:humble` / `distro:lyrical` | `Distro_Integration_Test` | Applied automatically to generated backport PRs (or manually to any PR) to trigger that distro's OS-specific integration suite. |
| `skip-changelog-check` | `Debian_Package` | Opts a PR out of the per-package `debian/changelog` modification check when modifying package files without cutting a Debian revision. |

**Optional repository secret `BACKPORT_TOKEN`:**
GitHub suppresses workflow triggers from PRs/labels created with the default `GITHUB_TOKEN` to prevent recursion. Configure a fine-grained PAT or GitHub App token with `contents: write` and `pull-requests: write` as secret `BACKPORT_TOKEN` so that backport PRs created by `Backport_to_Distros` automatically trigger `Distro_Integration_Test` and `Debian_Package` immediately upon creation. Without `BACKPORT_TOKEN`, trigger CI on a generated backport PR by re-applying its `distro:<distro>` label or running `Distro_Integration_Test` via `workflow_dispatch`.

---

## Step-by-Step Merge, Backport & Release Runbook

### 1. Pre-Merge Checklist (PR targeting `main`)
1. If shipping package changes, bump the version in the modified `*/debian/changelog` files (and matching `>=` pins in `*/debian/control`).
2. Add a matching `## [<version>] - YYYY-MM-DD` section at the top of the root [CHANGELOG.md](../../CHANGELOG.md).
3. Add the `backport` label (or individual `backport:<distro>` labels) to the PR if it should be promoted to distro branches upon merge.
4. Wait for **Ubuntu-24.04-Jazzy-CI** (`build`), **Debian_Package** (`package`), and **Code Format** to pass, then merge into `main`.

### 2. Generate Distro Backport PRs
- **Normal PRs:** Merging with the `backport` label automatically runs **Backport_to_Distros** and opens PRs against `ros2_jazzy`, `ros2_humble`, and `ros2_lyrical`.
- **Manual / first-time run:** In GitHub Actions, run **Backport_to_Distros** via `workflow_dispatch` (leave `commit_sha` blank to use `main` HEAD, or pass a specific merge commit SHA and PR number).
- **If a branch hits a merge conflict:** `Backport_to_Distros` still opens PRs for the non-conflicting branches and posts the exact `git cherry-pick` commands on the source PR (and job summary) to resolve the conflicting branch locally.

### 3. Validate & Merge Each Distro Backport PR
1. Check each generated PR (`[ros2_jazzy] ...`, `[ros2_humble] ...`, `[ros2_lyrical] ...`):
   - Confirm distro-specific files (`*/debian/control`, `*/debian/changelog`, `Makefile`, `.github/workflows/`) use the right ROS distro (`humble`/`jazzy`/`lyrical`) and Ubuntu suite (`jammy`/`noble`/`resolute`).
   - Confirm **Distro_Integration_Test** ran (if `BACKPORT_TOKEN` is not configured, remove and re-add the `distro:<distro>` label or run `Distro_Integration_Test` via `workflow_dispatch`).
2. Once `Distro_Integration_Test` (colcon + gtests + downstream CMake + `.deb` install + CPU functional pipelines) is green, merge each distro PR.

### 4. Tag & Publish Immutable Releases
After the distro PRs are merged, tag each distro branch with `<distro>/<version>` (matching the `## [<version>]` header in `CHANGELOG.md`):

```bash
git fetch origin
git tag jazzy/2026.5.0-3 origin/ros2_jazzy
git tag humble/2026.5.0-3 origin/ros2_humble
git tag lyrical/2026.5.0-3 origin/ros2_lyrical
git push origin jazzy/2026.5.0-3 humble/2026.5.0-3 lyrical/2026.5.0-3
```

Pushing each tag triggers that branch's **Debian_Package** `release` job, which:
1. Builds and tests all 5 `.deb` packages in a clean container.
2. Extracts the matching `## [<version>]` section from `CHANGELOG.md`.
3. Publishes the GitHub Release `<distro>/<version>` with `ros-<distro>-openvino-toolkit_<version>_amd64.tar.gz` and its `.sha256` checksum.
