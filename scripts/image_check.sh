#!/usr/bin/env bash
# AI-generated (Claude, Anthropic).
# Prompt:
#   #304: before make launch, and in make doctor, warn (never fail) when the local dev image was
#   built from a different docker/Dockerfile + docker/setup-user.sh than origin/dev, the files CI
#   hashes for its image. The image carries the hash of the files it was built from in the label
#   positronic.image-inputs (compose.yaml, set by the Makefile). Runs on the host.
#
# Usage: scripts/image_check.sh [image] [ref]. Default positronic-dev:jazzy and origin/dev.
# Prints one line, [ok] or [warn], and always exits 0: a stale image is worth knowing about, not
# a reason to stop a run. origin/dev is the one of your last git fetch.
set -u

image="${1:-positronic-dev:${ROS_DISTRO:-jazzy}}"
ref="${2:-origin/dev}"
name="dev image"

warn() { printf '  \033[33m[warn]\033[0m %-22s %s\n' "$name" "$1"; exit 0; }

if ! git rev-parse --verify --quiet "$ref" > /dev/null; then
  warn "no $ref here (git fetch origin), image not checked"
fi
# The same bytes, in the same order, as POSITRONIC_IMAGE_INPUTS in the Makefile.
set -o pipefail
if ! want=$({ git show "$ref:docker/Dockerfile" && git show "$ref:docker/setup-user.sh"; } \
    2> /dev/null | sha256sum | cut -c1-16); then
  warn "can't read docker/Dockerfile and docker/setup-user.sh of $ref, image not checked"
fi

if ! have=$(docker image inspect --format '{{ index .Config.Labels "positronic.image-inputs" }}' \
    "$image" 2> /dev/null); then
  warn "no image $image yet: make image"
fi
if [ -z "$have" ] || [ "$have" = "<no value>" ]; then
  warn "$image has no record of its Dockerfile (built outside make, or before #304): make image"
fi
if [ "$have" != "$want" ]; then
  warn "$image was built from another docker/Dockerfile or docker/setup-user.sh than $ref: make image"
fi
printf '  \033[32m[ok]\033[0m   %-22s %s\n' "$name" "built from the docker/ of $ref"
