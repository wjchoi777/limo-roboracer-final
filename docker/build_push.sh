#!/usr/bin/env bash
set -euo pipefail

IMAGE="${IMAGE:-wj7777/limo_race:latest}"
PLATFORM="${PLATFORM:-linux/arm64}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<USAGE
build_push.sh - build the race image for the LIMO (arm64) and push it to Docker Hub

usage: build_push.sh [--no-push] [--image NAME] [--platform P] [--help]

  --no-push        build and load locally, skip the push
  --image NAME     target image (default $IMAGE)
  --platform P     target platform (default $PLATFORM)

Needs buildx plus QEMU/binfmt for arm64 emulation on an amd64 host, and
'docker login' for the push. The repository must be made public once in the
Docker Hub web UI; the CLI cannot set that.
USAGE
}

PUSH=1
while [ $# -gt 0 ]; do
  case "$1" in
    --no-push) PUSH=0; shift ;;
    --image) IMAGE="$2"; shift 2 ;;
    --platform) PLATFORM="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

echo "image=$IMAGE platform=$PLATFORM host=$(uname -m) hostname=$(hostname)"

if ! docker buildx version >/dev/null 2>&1; then
  echo "docker buildx is not available" >&2
  exit 1
fi

echo "== base image architecture =="
docker manifest inspect -v yspark98/limo1_humble 2>/dev/null \
  | grep -iE '"(architecture|os)"' | sort -u || echo "  (manifest unavailable)"

echo "== build =="
docker buildx build \
  --platform "$PLATFORM" \
  --load \
  -t "$IMAGE" \
  -f "$HERE/Dockerfile" \
  "$HERE"

echo "== image =="
docker image inspect "$IMAGE" --format '{{.Architecture}}/{{.Os}} size={{.Size}} bytes' || true
docker images --format '{{.Repository}}:{{.Tag}}\t{{.Size}}' | grep -F "${IMAGE}" || true

if [ "$PUSH" -eq 1 ]; then
  echo "== push =="
  if ! docker push "$IMAGE"; then
    echo "push failed - run 'docker login' and retry 'docker push $IMAGE'" >&2
    exit 1
  fi
  echo "pushed $IMAGE"
else
  echo "push skipped (--no-push)"
fi

echo "final size: $(docker images --format '{{.Size}}' --filter "reference=$IMAGE" | head -1)"
