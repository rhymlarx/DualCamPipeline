#!/usr/bin/env bash
set -euo pipefail

if [[ ${1:-} == --help ]]; then
    cat <<'HELP'
Usage: scripts/build.sh [--debug]

Sync app/ to the SDK's examples/mpp/dualcam_app/ and build there.
The SDK must already be configured and built. Edit sources in app/.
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

# The SDK Makefile expects ../../mkenv.mk from this directory.
sdk_app="$sdk_examples/mpp/dualcam_app"
if [[ -L "$sdk_app" ]]; then
    printf 'The SDK sync directory must not be a symbolic link: %s\n' "$sdk_app" >&2
    exit 1
fi
mkdir -p -- "$sdk_app"

# Serialize sync and make for this directory, including builds from other shells.
exec 9<"$sdk_app"
flock 9

# Claim an empty directory on first use. Do not overwrite an existing SDK app.
marker="$sdk_app/.dualcam-sync"
if [[ ! -f "$marker" ]]; then
    if [[ -n $(find "$sdk_app" -mindepth 1 -maxdepth 1 -print -quit) ]]; then
        printf 'Refusing to mirror into an unmanaged directory: %s\n' "$sdk_app" >&2
        exit 1
    fi
    touch -- "$marker"
fi
rsync -a --checksum --delete --exclude='/.dualcam-sync' -- "$project_root/app/" "$sdk_app/"

output_dir="$project_root/build"
mkdir -p -- "$output_dir"
stage=$(mktemp -d "$output_dir/.dualcam-build.XXXXXXXX")
cleanup()
{
    rm -rf -- "$stage"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

elf_name=dualcam_pipeline.elf
make_args=()
if [[ ${1:-} == --debug ]]; then
    elf_name=dualcam_pipeline_debug.elf
    make_args+=("DEBUG_SOURCE_DIR=$project_root/app" "STRIP=:")
fi

# Keep objects and the linked ELF out of the SDK's ordinary output directories.
make -C "$sdk_app" -j"${JOBS:-2}" \
    "DIR=dualcam_pipeline" "BUILD=$stage/obj" "BIN=$stage/$elf_name" \
    "${make_args[@]}" all

# Publish only after make succeeds, so a failed build leaves the previous ELF usable.
mv -fT -- "$stage/$elf_name" "$output_dir/$elf_name"
printf 'ELF: %s/%s\n' "$output_dir" "$elf_name"
