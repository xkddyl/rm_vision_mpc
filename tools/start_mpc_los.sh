#!/usr/bin/env bash
# One compiled entry point; never load obsolete experimental overlays.
set -euo pipefail
exec "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/start_mpc_feedback.sh" "$@"
