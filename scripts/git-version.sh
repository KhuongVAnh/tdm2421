#!/bin/bash
set -e

OUT="${1:-src/core/git-version.h}"
mkdir -p "$(dirname "$OUT")"

HASH=$(git rev-parse --short=8 HEAD 2>/dev/null || true)
if [ -z "$HASH" ]; then
    HASH="00000000"
fi

cat > "$OUT" <<EOT
#pragma once
#define GIT_VERSION 0x${HASH}
EOT
