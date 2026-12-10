#!/usr/bin/env bash
set -euo pipefail

if [[ ${1:-} == --help ]]; then
    cat <<'HELP'
Usage: scripts/build.sh [--debug]

Build the DualCam app using an already configured and built K230 SDK.
SDK_ROOT defaults to the rtos_k230 directory next to the project.
JOBS defaults to 2. --debug keeps symbols and maps source paths back to app/.
Output: build/dualcam_pipeline.elf or build/dualcam_pipeline_debug.elf
HELP
    exit 0
fi
if (( $# > 1 )) || [[ -n ${1:-} && $1 != --debug ]]; then
    printf 'Usage: %s [--debug]\n' "$0" >&2
    exit 2
fi

project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
sdk_root=${SDK_ROOT:-"$project_root/../rtos_k230"}
if [[ ! -d "$sdk_root" ]]; then
    printf 'SDK directory not found: %s\n' "$sdk_root" >&2
    exit 1
fi
sdk_root=$(cd -- "$sdk_root" && pwd -P)
sdk_examples="$sdk_root/src/rtsmart/examples"
if [[ ! -f "$sdk_root/.config" || ! -f "$sdk_root/include/generated/autoconf.h" ||
      ! -f "$sdk_examples/mkenv.mk" || ! -d "$sdk_examples/mpp" ]]; then
    printf 'Configure and build the RT-Smart SDK first: %s\n' "$sdk_root" >&2
    exit 1
fi

# Staging one level under mpp keeps the SDK Makefile's ../../mkenv.mk working.
stage=$(mktemp -d "$sdk_examples/mpp/.dualcam-pipeline.XXXXXXXX")
pending_elf=
cleanup()
{
    rm -rf -- "$stage"
    if [[ -n "$pending_elf" ]]; then rm -f -- "$pending_elf"; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cp -- "$project_root/app/Makefile" "$project_root/app/"*.{cpp,hpp} "$stage/"
elf_name=dualcam_pipeline.elf
make_args=()
if [[ ${1:-} == --debug ]]; then
    elf_name=dualcam_pipeline_debug.elf
    make_args+=("DEBUG_SOURCE_DIR=$project_root/app" "STRIP=:")
fi

# Keep objects and the linked ELF out of the SDK's ordinary output directories.
make -C "$stage" -j"${JOBS:-2}" \
    "DIR=dualcam_pipeline" "BUILD=$stage/obj" "BIN=$stage/$elf_name" \
    "${make_args[@]}" all

# Publish only after make succeeds, so a failed build leaves the previous ELF usable.
output_dir="$project_root/build"
mkdir -p -- "$output_dir"
pending_elf=$(mktemp "$output_dir/.$elf_name.XXXXXXXX")
install -m 755 -- "$stage/$elf_name" "$pending_elf"
mv -fT -- "$pending_elf" "$output_dir/$elf_name"
printf 'ELF: %s/%s\n' "$output_dir" "$elf_name"
