#!/usr/bin/env bash
# Run the standalone USD/asset converter from Isaac Sim 6 on Linux, without a GPU session.
set -euo pipefail
isa="${ISAAC_SIM_PATH:-$HOME/isaacsim-6.0.0}"
usd=("$isa"/extscache/omni.usd.libs-*)
converter=("$isa"/extscache/omni.kit.asset_converter-*)
if [[ ! -x "$isa/python.sh" || ! -d "${usd[0]}/pxr" || ! -d "${converter[0]}/asset_converter_native_bindings" ]]; then
    echo "Set ISAAC_SIM_PATH to your Isaac Sim 6 installation with the asset converter." >&2
    exit 1
fi
here="$(cd "$(dirname "$0")" && pwd)"
exec env -u CONDA_PREFIX PYTHONPATH="${usd[0]}:${converter[0]}" \
    LD_LIBRARY_PATH="${usd[0]}/bin:${converter[0]}/asset_converter_native_bindings/libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    "$isa/python.sh" "$here/import_coffee_visual.py" "$@"
