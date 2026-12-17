#!/usr/bin/env bash
# Builds Calliope mini 3 hexes (nRF52833) against this checkout of codal-microbit-v2.
#
# codal-microbit-v2 is a CODAL target: it only compiles inside a CODAL application. This
# script keeps such an application (calliope-edu/microbit-v2-samples, branch `calliope`, as
# the CI workflow "Build Samples" uses) in build directories of its own on WSL's native disk
# (fast, no clock skew), one set per checkout, copies this checkout in as
# libraries/codal-microbit-v2 and builds there. codal-core, codal-nrf52 and
# codal-microbit-nrf5sdk are cloned as target-locked.json pins them.
#
# Run it from the repository root on Windows:   wsl.exe -e bash -lc 'bash .obeya/build.sh [variant]'
# (or inside WSL:                               bash .obeya/build.sh [variant])
#
# Variants:
#   default        the samples as they are (out_of_box_experience, codal.json), as in CI
#   ble            the BLE sample (codal.ble.json, ble_test()), as in CI
#   all            default, then ble: the check before every handover
#   main [FILE]    FILE (a .cpp; default .obeya/main.cpp) as the program's only source, with the
#                  samples' codal.json: a program that tells over serial what it does
# Options (after the variant):
#   --clean        delete the build output first (do this after a header changed a layout)
#
# Output: build/obeya/<variant>/MICROBIT.hex in the checkout (git ignores build/).
set -euo pipefail
export PATH="$HOME/.local/bin:$PATH"

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
KEY="$(printf '%s' "$REPO" | md5sum | cut -c1-12)"
BASE="${CODAL_SAMPLES_DIR:-$HOME/.cache/obeya-codal/$KEY}"
SAMPLES_URL="https://github.com/calliope-edu/microbit-v2-samples"
SAMPLES_REF="${CODAL_SAMPLES_REF:-calliope}"

for tool in arm-none-eabi-gcc cmake make python3 git rsync; do
  command -v "$tool" >/dev/null || { echo "missing in WSL: $tool" >&2; exit 1; }
done

build_variant() {
  local variant="$1" main="${2:-}" clean="${3:-0}"
  local work="$BASE/$variant"
  local out="$REPO/build/obeya/$variant"
  echo "== codal-microbit-v2 from $REPO: '$variant' in $work"

  if [ ! -d "$work/.git" ]; then
    mkdir -p "$BASE"
    git clone --quiet --depth 1 -b "$SAMPLES_REF" "$SAMPLES_URL" "$work"
    (
      cd "$work"
      if [ "$variant" = ble ]; then
        rm codal.json
        mv codal.ble.json codal.json
        sed -i 's/out_of_box_experience()/ble_test()/' source/main.cpp
      fi
      # As in CI: build with target-locked.json, not in developer mode.
      python3 - <<'EOF'
import pathlib
f = pathlib.Path('codal.json')
f.write_text(f.read_text().replace(',\n        "dev": true', ''))
EOF
    )
  fi

  if [ -n "$main" ]; then
    case "$main" in /*) ;; *) main="$REPO/$main" ;; esac
    [ -f "$main" ] || { echo "no program at $main" >&2; exit 1; }
    rm -rf "$work/source"
    mkdir -p "$work/source"
    cp -p "$main" "$work/source/main.cpp"
    echo "== program: $main"
  fi

  # This checkout stands in for the target the samples would clone (mtimes kept, so the
  # build stays incremental).
  mkdir -p "$work/libraries/codal-microbit-v2"
  rsync -a --delete --exclude .git --exclude build --exclude libraries \
    "$REPO/" "$work/libraries/codal-microbit-v2/"

  [ "$clean" = 1 ] && rm -rf "$work/build"
  rm -f "$work/MICROBIT.hex" "$work/MICROBIT.bin"
  (cd "$work" && python3 build.py -j "$(nproc)")
  [ -f "$work/MICROBIT.hex" ] || { echo "BUILD FAILED: no MICROBIT.hex" >&2; exit 1; }

  mkdir -p "$out"
  cp "$work/MICROBIT.hex" "$out/MICROBIT.hex"
  arm-none-eabi-size "$work/build/MICROBIT"
  echo "hex: $out/MICROBIT.hex ($(stat -c%s "$out/MICROBIT.hex") bytes)"
}

variant="${1:-default}"; shift || true
main=""
if [ "$variant" = main ]; then
  main=".obeya/main.cpp"
  if [ $# -gt 0 ] && [ "$1" != --clean ]; then main="$1"; shift; fi
fi
clean=0
[ "${1:-}" = --clean ] && clean=1

case "$variant" in
  default|ble) build_variant "$variant" "" "$clean" ;;
  all) build_variant default "" "$clean"; build_variant ble "" "$clean" ;;
  main) build_variant main "$main" "$clean" ;;
  *) echo "usage: $0 [default|ble|all|main [FILE]] [--clean]" >&2; exit 2 ;;
esac
