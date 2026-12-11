#!/usr/bin/env bash
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
#
# Cross-compile the Windows 11 ARM64 speakerguardd v2 binaries:
#   - aurora-speaker-tuning.exe
#   - sgv2_apo.dll
#   - speakerguardd.exe
#
# Usage:
#   ./packaging/windows/build-arm64.sh [OUT_DIR]
#
# Environment:
#   LLVM_MINGW_BIN   Directory containing aarch64-w64-mingw32-clang (auto-detected if on PATH)
#   SIGN_PFX         Optional PKCS#12 test-signing certificate (signed with osslsigncode if set)
#   SIGN_PASS        Certificate password (default: empty string)

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:-$ROOT/target/windows-arm64}"
TARGET="aarch64-pc-windows-gnullvm"

if [[ -d "$HOME/.cargo/bin" ]]; then
    export PATH="$HOME/.cargo/bin:$PATH"
fi

LINKER=""
if [[ -n "${LLVM_MINGW_BIN:-}" && -x "$LLVM_MINGW_BIN/aarch64-w64-mingw32-clang" ]]; then
    LINKER="$LLVM_MINGW_BIN/aarch64-w64-mingw32-clang"
elif command -v aarch64-w64-mingw32-clang >/dev/null 2>&1; then
    LINKER="$(command -v aarch64-w64-mingw32-clang)"
else
    echo "error: aarch64-w64-mingw32-clang not found (set LLVM_MINGW_BIN or add llvm-mingw/bin to PATH)" >&2
    exit 1
fi

export CARGO_TARGET_AARCH64_PC_WINDOWS_GNULLVM_LINKER="$LINKER"
export CARGO_TARGET_AARCH64_PC_WINDOWS_GNULLVM_RUSTFLAGS="-C target-feature=+crt-static -C strip=debuginfo"

echo "Building $TARGET with linker $LINKER ..."
(
    cd "$ROOT"
    cargo build --release --target "$TARGET" \
        -p aurora-speaker-tuning \
        -p sgv2-apo \
        -p sgv2-supervisor
)

mkdir -p "$OUT"
REL="$ROOT/target/$TARGET/release"
cp -f "$REL/aurora-speaker-tuning.exe" "$OUT/aurora-speaker-tuning.exe"
cp -f "$REL/sgv2_apo.dll" "$OUT/sgv2_apo.dll"
cp -f "$REL/speakerguardd.exe" "$OUT/speakerguardd.exe"

if [[ -n "${SIGN_PFX:-}" ]] && command -v osslsigncode >/dev/null 2>&1; then
    for bin in sgv2_apo.dll speakerguardd.exe aurora-speaker-tuning.exe; do
        tmp="$OUT/${bin}.signed"
        osslsigncode sign \
            -pkcs12 "$SIGN_PFX" \
            -pass "${SIGN_PASS:-}" \
            -h sha256 \
            -n "Aurora Silicon SpeakerGuard v2" \
            -in "$OUT/$bin" \
            -out "$tmp" >/dev/null
        mv -f "$tmp" "$OUT/$bin"
    done
    echo "Signed PE32+ binaries with $SIGN_PFX"
fi

ls -lh "$OUT/aurora-speaker-tuning.exe" "$OUT/sgv2_apo.dll" "$OUT/speakerguardd.exe"
