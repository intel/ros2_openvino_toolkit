#!/usr/bin/env bash
# Copyright (C) 2026 Intel Corporation
#
# SPDX-License-Identifier: Apache-2.0
#
# Install the user-space drivers of the OpenVINO devices given as arguments,
# for example "CPU GPU NPU AUTO:GPU,CPU": the GPU compute runtime and the Level
# Zero loader from an Intel APT repository and the NPU driver from its GitHub
# release. Devices without a driver are ignored. Supports Ubuntu 22.04 (Humble),
# 24.04 (Jazzy) and 26.04 (Lyrical). Runs as root inside the container started
# by `make test-functional`.
set -euo pipefail

# Intel graphics PPA of Ubuntu (ppa:kobuk-team/intel-graphics), for 24.04 and later.
PPA_URL="https://ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu"
# Signing key listed on https://launchpad.net/~kobuk-team/+archive/ubuntu/intel-graphics
PPA_FINGERPRINT="0C0E6AF955CE463C03FC51574D098D70AFBE5E1F"
PPA_KEYRING="/usr/share/keyrings/kobuk-team-intel-graphics.gpg"
PPA_SOURCE_LIST="/etc/apt/sources.list.d/kobuk-team-intel-graphics.list"
# Intel graphics repository (https://dgpu-docs.intel.com), for 22.04 that the PPA does not serve.
INTEL_GPU_URL="https://repositories.intel.com/gpu/ubuntu"
INTEL_GPU_KEY_URL="https://repositories.intel.com/gpu/intel-graphics.key"
INTEL_GPU_KEYRING="/usr/share/keyrings/intel-graphics.gpg"
INTEL_GPU_SOURCE_LIST="/etc/apt/sources.list.d/intel-graphics.list"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "This script must be run as root." >&2
  exit 1
fi

gpu=0
npu=0
for device in "$@"; do
  case $device in *GPU*) gpu=1 ;; esac
  case $device in *NPU*) npu=1 ;; esac
done
if ((gpu == 0 && npu == 0)); then
  exit 0
fi

# shellcheck source=/dev/null
. /etc/os-release
# Driver sources per Ubuntu release. NPU driver versions are from
# https://github.com/intel/linux-npu-driver/releases; the archive name adds "-ubuntu<release>.tar.gz".
case $VERSION_ID in
  22.04)
    repository=intel
    # Last NPU driver release for Ubuntu 22.04; it may not support NPUs newer than Lunar Lake.
    npu_driver_version="1.26.0"
    npu_driver_build="20251125-19665715237"
    ;;
  24.04 | 26.04)
    repository=ppa
    npu_driver_version="1.39.1"
    npu_driver_build="20261119-44517102376"
    ;;
  *)
    echo "Error: no GPU / NPU driver source is defined for Ubuntu $VERSION_ID in $0." >&2
    exit 1
    ;;
esac

export DEBIAN_FRONTEND=noninteractive
apt-get -qq update
apt-get -qq install -y --no-install-recommends ca-certificates curl gnupg

gnupg_home=$(mktemp -d)
download_dir=$(mktemp -d)
trap 'rm -rf "$gnupg_home" "$download_dir"' EXIT
if [[ $repository == ppa ]]; then
  # Keep only the key with the expected fingerprint from the key server response.
  curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x$PPA_FINGERPRINT" |
    gpg --homedir "$gnupg_home" --batch --quiet --import
  gpg --homedir "$gnupg_home" --batch --export "$PPA_FINGERPRINT" > "$PPA_KEYRING"
  if [[ ! -s "$PPA_KEYRING" ]]; then
    echo "Error: the signing key $PPA_FINGERPRINT of $PPA_URL could not be retrieved." >&2
    exit 1
  fi
  echo "deb [signed-by=$PPA_KEYRING] $PPA_URL $VERSION_CODENAME main" > "$PPA_SOURCE_LIST"
else
  curl -fsSL "$INTEL_GPU_KEY_URL" | gpg --dearmor --yes -o "$INTEL_GPU_KEYRING"
  echo "deb [arch=amd64 signed-by=$INTEL_GPU_KEYRING] $INTEL_GPU_URL $VERSION_CODENAME client" > "$INTEL_GPU_SOURCE_LIST"
fi
apt-get -qq update

packages=(libze1)
if ((gpu)); then
  packages+=(intel-opencl-icd libze-intel-gpu1)
fi
if ((npu)); then
  archive="linux-npu-driver-v$npu_driver_version.$npu_driver_build-ubuntu${VERSION_ID//./}.tar.gz"
  curl -fsSL -o "$download_dir/$archive" \
    "https://github.com/intel/linux-npu-driver/releases/download/v$npu_driver_version/$archive"
  tar -xf "$download_dir/$archive" -C "$download_dir"
  packages+=("$download_dir"/intel-*.deb)
fi
apt-get -y -q install --no-install-recommends "${packages[@]}"
