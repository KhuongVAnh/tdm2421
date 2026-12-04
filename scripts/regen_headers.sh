#!/bin/bash
# Re-generate MAVLink v2 C headers from XML definitions (requires pymavlink)
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

echo "Generating mavlink2 headers..."
rm -rf "$REPO_ROOT/firmware/libraries/mavlink2/generated"
mavgen.py --wire-protocol 2.0 --lang C \
    "$REPO_ROOT/firmware/modules/mavlink/message_definitions/v1.0/all.xml" \
    -o "$REPO_ROOT/firmware/libraries/mavlink2/generated"

"$SCRIPT_DIR/git-version.sh" "$REPO_ROOT/firmware/RemoteIDModule/src/core/git-version.h"
