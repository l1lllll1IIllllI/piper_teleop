#!/usr/bin/env bash
# Xavier 오프라인 설치 (인터넷 없음). 묶음 폴더 안에서 실행: bash install_xavier.sh
# 하는 일: (1) 묶음 무결성 확인 (2) 사용자 영역 venv 없이 --user 로 휠 설치 (시스템 파이썬 3.8 그대로) (3) 점검 스크립트 실행.
# 하지 않는 일: apt 설치, CAN 활성화, 팔 구동. 시스템 설정을 바꾸지 않는다.
set -euo pipefail
cd "$(dirname "$0")"
echo "== 1. 무결성 (MANIFEST.sha256)"
grep -v ' MANIFEST.sha256$' MANIFEST.sha256 | sha256sum -c --quiet && echo "ok"
echo "== 2. 환경"
uname -m; python3 --version; cat /etc/nv_tegra_release 2>/dev/null | head -1 || true
PYV=$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])')
if [ "$PYV" != "3.8" ]; then echo "경고: Python $PYV (휠은 cp38 용)"; fi
echo "== 3. 휠 설치 (오프라인, --user)"
python3 -m pip install --user --no-index --find-links wheels numpy==1.24.4 python-can piper_sdk
echo "== 4. 점검"
python3 verify_xavier.py
echo "끝. CAN 활성화·팔 상태 읽기는 BUNDLE_README.md 의 현장 순서대로 (사람이 확인하며 진행)."
