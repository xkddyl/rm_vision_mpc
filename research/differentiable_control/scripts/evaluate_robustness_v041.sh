#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:---cpu}" in
    --cpu) mode=cpu; export JAX_PLATFORMS=cpu ;;
    --gpu) mode=gpu; export JAX_PLATFORMS=cuda ;;
    *) printf 'Usage: bash %s --cpu|--gpu V04_RUN [NEW_OUTPUT]\n' "$0" >&2; exit 2 ;;
esac
if [[ $# -lt 2 || $# -gt 3 ]]; then
    printf 'Usage: bash %s --cpu|--gpu V04_RUN [NEW_OUTPUT]\n' "$0" >&2
    exit 2
fi
v04_run="$2"
output="${3:-$root/runs/cartpole_robustness_v041_$(date -u +%Y%m%dT%H%M%S)_$$}"
[[ "$v04_run" = /* ]] || v04_run="$PWD/$v04_run"
[[ "$output" = /* ]] || output="$PWD/$output"
py="$root/.venv-$mode/bin/python"
[[ -x "$py" ]] || { printf 'Missing existing interpreter: %s\n' "$py" >&2; exit 1; }
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
export XLA_PYTHON_CLIENT_PREALLOCATE=false PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-$scratch/matplotlib}"
cd -- "$root"
"$py" -m pytest -q -p no:cacheprovider tests | tee "$scratch/tests.txt"
"$py" -m cartpole_robustness_v041.evaluate --v04-run "$v04_run" --output "$output" --test-record "$scratch/tests.txt"
printf 'RUN: %s\n' "$output"
