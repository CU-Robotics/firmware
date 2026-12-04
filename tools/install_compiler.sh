#!/usr/bin/env bash
set -euo pipefail

# download links for arm-gnu-toolchain-15.3.rel2 (GCC 15.3.1)
TOOLCHAIN_VERSION="15.3.rel2"
BASE_URL="https://gitlab.arm.com/api/v4/projects/10698/packages/generic/gnu-toolchain/${TOOLCHAIN_VERSION}"
x86_64_Linux="${BASE_URL}/arm-gnu-toolchain-${TOOLCHAIN_VERSION}-x86_64-arm-none-eabi.tar.xz"
AArch64_Linux="${BASE_URL}/arm-gnu-toolchain-${TOOLCHAIN_VERSION}-aarch64-arm-none-eabi.tar.xz"
Arm64_MacOS="${BASE_URL}/arm-gnu-toolchain-${TOOLCHAIN_VERSION}-darwin-arm64-arm-none-eabi.tar.xz"

# where to store the compiler
OUTPUT=./tools/compiler

TAR_NAME="./arm-gnu-toolchain-${TOOLCHAIN_VERSION}.tar.xz"

# remove the old compiler
rm -rf "$OUTPUT"

# create a directory to store the compiler
mkdir -p "$OUTPUT"

# select the correct compiler URL based on the OS and architecture
DOWNLOAD_URL=""
if [[ "$(uname -s)" == "Linux" ]]; then
    if [[ "$(uname -m)" == "x86_64" ]]; then
        DOWNLOAD_URL="$x86_64_Linux"
    elif [[ "$(uname -m)" == "aarch64" ]]; then
        DOWNLOAD_URL="$AArch64_Linux"
    else
        echo "Unsupported Linux architecture: $(uname -m)" >&2
        exit 1
    fi
elif [[ "$(uname -s)" == "Darwin" ]]; then
    if [[ "$(uname -m)" == "arm64" ]]; then
        DOWNLOAD_URL="$Arm64_MacOS"
    else
        echo "Unsupported macOS architecture: $(uname -m). Arm GNU Toolchain ${TOOLCHAIN_VERSION} only provides Apple Silicon (arm64) binaries for macOS." >&2
        exit 1
    fi
else
    echo "Unsupported OS: $(uname -s)" >&2
    exit 1
fi

echo "Downloading Arm GNU Toolchain ${TOOLCHAIN_VERSION}..."
if command -v curl >/dev/null 2>&1; then
    curl -fL "$DOWNLOAD_URL" -o "$TAR_NAME"
elif command -v wget >/dev/null 2>&1; then
    wget "$DOWNLOAD_URL" -O "$TAR_NAME"
else
    echo "Neither curl nor wget is installed." >&2
    exit 1
fi

# extract the compiler
echo "Extracting the compiler..."
tar -xf "$TAR_NAME" -C "$OUTPUT"
mv "$OUTPUT"/arm-gnu-toolchain* "$OUTPUT"/arm-gnu-toolchain

# remove the downloaded tar file
echo "Cleaning up..."
rm -f "$TAR_NAME"
