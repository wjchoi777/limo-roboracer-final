#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
export GIT_TERMINAL_PROMPT=0

usage() {
  cat <<USAGE
push_robot_logs.sh - commit real-car run logs (and optionally a map) to the robot-logs branch and push

usage: push_robot_logs.sh [--map NAME]... [--logs GLOB]... [--branch robot-logs] [--remote origin]
                          [--message TEXT] [--token-env GITHUB_PAT] [--no-push] [--dry-run] [--help]

  --map NAME        also copy real/race/maps/NAME (map.pgm/yaml, pbstream, start pose, path)
  --logs GLOB       log directories to copy, relative to the repo (default logs/PRO_* logs/LIMO1_*)
  --branch B        target branch (default robot-logs on the final repository); it never touches the code branch
  --remote R        remote to push to (default origin = https://github.com/wjchoi777/limo-roboracer-final.git)
  --message TEXT    commit subject (default: host, date and the source commit)
  --token-env VAR   environment variable holding a GitHub token for a private https remote (default GITHUB_PAT);
                    unset = git's normal authentication (a configured helper, otherwise failure, never a prompt)
  --no-push         commit locally only
  --dry-run         list what would be copied and stop

Bags (*.db3, *_bag/, logs/bags) are never copied. CSV files are added even though .gitignore
excludes them from the code branch. The copy lands under <hostname>/<log dir>/ together with a
MANIFEST file naming the source commit, so the analysis side knows which code produced the run.
A commit whose push failed is kept on the local branch and pushed by the next run. The token is
used only on the push command line; nothing is written to git config or a credential store.
USAGE
}

BRANCH=robot-logs; REMOTE=origin; PUSH=1; DRY=0; MESSAGE=""; TOKEN_ENV=GITHUB_PAT
MAPS=(); GLOBS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --map) MAPS+=("$2"); shift 2 ;;
    --logs) GLOBS+=("$2"); shift 2 ;;
    --branch) BRANCH="$2"; shift 2 ;;
    --remote) REMOTE="$2"; shift 2 ;;
    --message) MESSAGE="$2"; shift 2 ;;
    --token-env) TOKEN_ENV="$2"; shift 2 ;;
    --no-push) PUSH=0; shift ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done
[ ${#GLOBS[@]} -gt 0 ] || GLOBS=('logs/PRO_*' 'logs/LIMO1_*')
[[ "$BRANCH" =~ ^[A-Za-z0-9][A-Za-z0-9._/-]*$ ]] || { echo "bad branch name: $BRANCH" >&2; exit 2; }

if ! git -C "$REPO" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git config --global --add safe.directory "$REPO" 2>/dev/null || true
  git -C "$REPO" rev-parse --is-inside-work-tree >/dev/null
fi
SRC_HEAD="$(git -C "$REPO" rev-parse HEAD)"
SRC_DESC="$(git -C "$REPO" describe --tags --always --dirty 2>/dev/null || echo "$SRC_HEAD")"
HOST="$(hostname 2>/dev/null || echo unknown-host)"
STAMP="$(date +%Y%m%d_%H%M%S)"

DIRS=()
shopt -s nullglob
for g in "${GLOBS[@]}"; do
  for d in "$REPO"/$g; do
    [ -d "$d" ] && DIRS+=("$d")
  done
done
shopt -u nullglob
MAP_DIRS=()
for m in "${MAPS[@]}"; do
  md="$REPO/real/race/maps/$m"
  [ -d "$md" ] || { echo "no map directory $md" >&2; exit 1; }
  MAP_DIRS+=("$md")
done
if [ ${#DIRS[@]} -eq 0 ] && [ ${#MAP_DIRS[@]} -eq 0 ]; then
  echo "nothing to push: no directory matches ${GLOBS[*]} and no --map given" >&2
  exit 1
fi

echo "source: $REPO @ $SRC_DESC ($SRC_HEAD)"
echo "target: $REMOTE/$BRANCH under $HOST/"
for d in "${DIRS[@]}"; do echo "  log  $(basename "$d")  ($(du -sh --exclude='*.db3' "$d" 2>/dev/null | cut -f1))"; done
for d in "${MAP_DIRS[@]}"; do echo "  map  $(basename "$d")"; done
if [ "$DRY" -eq 1 ]; then echo "dry run, nothing copied"; exit 0; fi

WT="$(mktemp -d "${TMPDIR:-/tmp}/robot-logs-wt.XXXXXX")"
cleanup() {
  git -C "$REPO" worktree remove --force "$WT" >/dev/null 2>&1 || rm -rf "$WT"
  git -C "$REPO" worktree prune >/dev/null 2>&1 || true
}
trap cleanup EXIT

git -C "$REPO" fetch -q "$REMOTE" "$BRANCH" >/dev/null 2>&1 || true
rmdir "$WT"
if git -C "$REPO" show-ref --verify --quiet "refs/heads/$BRANCH"; then
  git -C "$REPO" worktree add -q "$WT" "$BRANCH"
elif git -C "$REPO" show-ref --verify --quiet "refs/remotes/$REMOTE/$BRANCH"; then
  git -C "$REPO" worktree add -q -b "$BRANCH" "$WT" "$REMOTE/$BRANCH"
else
  git -C "$REPO" worktree add -q --detach "$WT"
  git -C "$WT" checkout -q --orphan "$BRANCH"
  git -C "$WT" rm -rfq . >/dev/null 2>&1 || true
  find "$WT" -mindepth 1 -maxdepth 1 ! -name .git -exec rm -rf {} +
fi

copy_tree() {
  local src="$1" dest="$2"
  mkdir -p "$dest"
  tar -C "$(dirname "$src")" --exclude='*.db3' --exclude='*.db3-*' --exclude='*_bag' \
      --exclude='bags' --exclude='__pycache__' -cf - "$(basename "$src")" | tar -C "$dest" -xf -
}
for d in "${DIRS[@]}"; do copy_tree "$d" "$WT/$HOST"; done
for d in "${MAP_DIRS[@]}"; do copy_tree "$d" "$WT/$HOST/maps"; done
git -C "$WT" add -A -f .
NEW_CONTENT=1
if git -C "$WT" diff --cached --quiet; then
  echo "nothing new to commit on $BRANCH"
  NEW_CONTENT=0
fi
if [ "$NEW_CONTENT" -eq 1 ]; then
{
  echo "host=$HOST"
  echo "date=$(date -Is)"
  echo "source_commit=$SRC_HEAD"
  echo "source_describe=$SRC_DESC"
  echo "source_branch=$(git -C "$REPO" rev-parse --abbrev-ref HEAD 2>/dev/null || echo detached)"
  echo "source_status:"
  git -C "$REPO" status --short 2>/dev/null | head -50 | sed 's/^/  /'
  echo "copied:"
  for d in "${DIRS[@]}" "${MAP_DIRS[@]}"; do echo "  $(basename "$d")"; done
} > "$WT/$HOST/MANIFEST_$STAMP.txt"
git -C "$WT" add -f "$WT/$HOST/MANIFEST_$STAMP.txt"
[ -n "$MESSAGE" ] || MESSAGE="robot logs from $HOST $STAMP (source $SRC_DESC)"
git -C "$WT" -c user.name="${GIT_AUTHOR_NAME:-limo-robot}" -c user.email="${GIT_AUTHOR_EMAIL:-robot@limo.local}" \
    commit -q -m "$MESSAGE"
echo "committed $(git -C "$WT" rev-parse --short HEAD) on $BRANCH"
fi

if [ "$PUSH" -eq 0 ]; then echo "push skipped (--no-push)"; exit 0; fi
LOCAL_SHA="$(git -C "$WT" rev-parse HEAD)"
REMOTE_SHA="$( (git -C "$REPO" ls-remote --heads "$REMOTE" "refs/heads/$BRANCH" 2>/dev/null || true) | awk '{print $1}')"
if [ "$REMOTE_SHA" = "$LOCAL_SHA" ]; then
  echo "$REMOTE/$BRANCH is already at $(git -C "$WT" rev-parse --short HEAD), nothing to push"
  exit 0
fi
URL="$(git -C "$REPO" remote get-url "$REMOTE")"
TOKEN="${!TOKEN_ENV:-}"
if [ -n "$TOKEN" ] && [[ "$URL" =~ ^https://github\.com/([^/]+)/(.+)$ ]]; then
  URL="https://${BASH_REMATCH[1]}:${TOKEN}@github.com/${BASH_REMATCH[2]}"
fi
ERR="$(mktemp "${TMPDIR:-/tmp}/push_robot_logs.XXXXXX")"
if git -C "$WT" push -q "$URL" "HEAD:refs/heads/$BRANCH" 2>"$ERR"; then
  echo "pushed $BRANCH to $REMOTE ($(git -C "$WT" rev-parse --short HEAD))"
  rm -f "$ERR"
else
  sed "s#${TOKEN:-__none__}#<token>#g" "$ERR" >&2
  rm -f "$ERR"
  echo "push failed; the commit is kept on local branch $BRANCH and the next run pushes it. Set $TOKEN_ENV for a private https remote." >&2
  exit 1
fi
