#!/bin/sh
# Run from the project root. The output directory must not exist.
set -eu
CLI=${1:-build/ionores-spp-toolbox/ionores-spp}
O=${2:-build/manual-tow2-if-01}
D=Sample_data/TOW2/2024/260
if [ ! -f "$CLI" ]; then
    printf '%s\n' 'Build the Toolbox first or supply its path as argument 1.' >&2
    exit 1
fi
if [ -e "$O" ]; then
    printf '%s\n' 'Choose an unused output directory as argument 2.' >&2
    exit 1
fi
DCB="$D/P1P22409_ALL.DCB.Z|$D/P1C12409_RINEX.DCB.Z|$D/P2C22409_RINEX.DCB.Z"
REF='-5054583.546192364,3275504.04270635,-2091538.224303127'
mkdir -p "$O"
"$CLI" post \
  --obs "$D/TOW200AUS_R_20242600000_01D_30S_MO.crx.gz" \
  --nav "$D/BRDC00IGS_R_20242600000_01D_MN.rnx.gz" \
  --model-mask 0x5 --navsys 0x7d --elevation 15 \
  --dcb-mode selected --dcb "$DCB" --reference-xyz "$REF" \
  --output "$O/positions.csv" --errors "$O/errors.csv" \
  --summary "$O/summary.csv" --common-epochs "$O/common.csv" \
  --plot "$O/plot.svg"
printf 'Results: %s\n' "$O"
