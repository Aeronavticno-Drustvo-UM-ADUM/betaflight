#!/usr/bin/env bash
# Build Betaflight targets: firmware in the inav-build Docker image, SITL with the host gcc.
set -euo pipefail

IMAGE="inav-build"
ARM_GCC_VERSION="10.3.1"

# Print usage and exit.
usage() {
    cat <<EOF
Usage: ./build.sh <TARGET> [make args...]

  ./build.sh SATELLITEBOARD             build one target (hex in obj/)
  ./build.sh SATELLITEBOARD DEBUG=GDB   extra arguments go to make
  ./build.sh SITL                       SITL with the host gcc (no Docker)
  ./build.sh clean_SATELLITEBOARD       clean one target
  ./build.sh targets                    list valid targets

Environment: JOBS=<n> parallel jobs (default: all cores).
EOF
    exit 1
}

# Run make in the Docker image; -it only when there is a terminal (agents have none).
run_docker_make() {
    local tty_flags=()
    if [[ -t 0 && -t 1 ]]; then
        tty_flags=(-it)
    fi
    docker run --rm "${tty_flags[@]}" --entrypoint make \
        -v "$PWD":/src -w /src "$IMAGE" \
        GCC_REQUIRED_VERSION="$ARM_GCC_VERSION" "$@"
}

# Stop with a hint when the Docker image is missing (it is built in the INAV fork).
require_image() {
    if [[ -z "$(docker images -q "$IMAGE")" ]]; then
        echo "*** Docker image '$IMAGE' not found. Build it in the INAV fork: (cd ../inav && ./build.sh valid_targets)"
        exit 1
    fi
}

# List the newest build outputs of one target.
show_outputs() {
    local target="$1"
    echo -e "\n*** Built:"
    local newest_hex
    newest_hex="$(ls -t obj/betaflight_*_"${target}"_*.hex 2>/dev/null | head -1)"
    for output in "$newest_hex" obj/main/betaflight_"${target}".elf; do
        if [[ -f "$output" ]]; then
            stat -c "%n (%.19y)" "$output"
        fi
    done
}

if [[ $# -eq 0 ]]; then
    usage
fi

cd "$(dirname "$0")"
TARGET="$1"
shift
JOBS="${JOBS:-$(nproc)}"

case "$TARGET" in
    -h|--help|help)
        usage
        ;;
    targets)
        require_image
        run_docker_make targets
        ;;
    clean_*)
        require_image
        run_docker_make TARGET="${TARGET#clean_}" clean "$@"
        ;;
    SITL)
        # The dummy GCC versions skip the Makefile's ARM toolchain check
        make TARGET=SITL GCC_VERSION=none GCC_REQUIRED_VERSION=none -j"$JOBS" "$@"
        show_outputs SITL
        ;;
    *)
        require_image
        echo "*** Building $TARGET"
        run_docker_make TARGET="$TARGET" -j"$JOBS" "$@"
        show_outputs "$TARGET"
        ;;
esac
