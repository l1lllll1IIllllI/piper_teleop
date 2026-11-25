#!/usr/bin/env bash
# MuJoCo Menagerie 의 AgileX PiPER 모델 (MJCF + mesh, 약 40 MB) 을 third_party/ 에 받는다.
# 출처: https://github.com/google-deepmind/mujoco_menagerie (agilex_piper). 라이선스는 받은 폴더의 LICENSE 참고.
# third_party/ 는 .gitignore 에 있어 저장소에 올라가지 않는다.
set -euo pipefail
cd "$(dirname "$0")/.."
DEST=third_party/mujoco_menagerie
if [ -f "$DEST/agilex_piper/piper.xml" ]; then echo "이미 있음: $DEST/agilex_piper"; exit 0; fi
mkdir -p third_party
TMP=$(mktemp -d)
git clone -q --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie "$TMP/m"
git -C "$TMP/m" sparse-checkout set agilex_piper
mkdir -p "$DEST"
cp -r "$TMP/m/agilex_piper" "$DEST/"
git -C "$TMP/m" rev-parse HEAD > "$DEST/COMMIT"
rm -rf "$TMP"
echo "받음: $DEST/agilex_piper (commit $(cat "$DEST/COMMIT"))"
