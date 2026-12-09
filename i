#!/usr/bin/env bash
set -uo pipefail

I_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
I_MARK='# limo-roboracer-final sc.sh'
case "$I_REPO" in
  "$HOME"/*) I_LINE="source ~${I_REPO#$HOME}/sc.sh" ;;
  *) I_LINE="source $I_REPO/sc.sh" ;;
esac
I_RC="$HOME/.bashrc"

if [ ! -f "$I_REPO/sc.sh" ]; then
  printf 'i 실패: %s 가 없다. 클론이 끝난 폴더에서 실행한다\n' "$I_REPO/sc.sh" >&2
  exit 1
fi

if grep -Fq "$I_MARK" "$I_RC" 2>/dev/null; then
  printf '== i  ~/.bashrc 에 이미 들어 있다: %s\n' "$I_LINE"
else
  { printf '\n%s\n%s\n' "$I_MARK" "$I_LINE"; } >> "$I_RC" \
    || { printf 'i 실패: %s 에 한 줄을 추가할 수 없다\n' "$I_RC" >&2; exit 1; }
  printf '== i  ~/.bashrc 에 한 줄 추가: %s\n' "$I_LINE"
fi
printf '== i  새 터미널은 바로 된다. 이미 열려 있는 터미널에서는 한 번만: source ~/.bashrc\n'

source "$I_REPO/sc.sh" || { printf 'i 실패: sc.sh 를 읽을 수 없다\n' >&2; exit 1; }
sp "$@"
