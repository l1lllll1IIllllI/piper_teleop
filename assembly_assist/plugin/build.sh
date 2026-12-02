#!/bin/bash
# 나사 형상 SDF 플러그인 (thread_sdf.c) 을 빌드한다. MuJoCo 는 teleop_env 에 설치된 것을 쓴다 (다른 환경이면 PY 를 바꾼다).
#   사용: bash assembly_assist/plugin/build.sh
set -e
cd "$(dirname "$0")"
PY=${PY:-$HOME/teleop_env/bin/python}
M=$($PY -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
LIB=$(ls "$M"/libmujoco.so.* | head -1)
gcc -O2 -fPIC -shared -Wall -I"$M/include" thread_sdf.c -o libthread_sdf.so -L"$M" -l:"$(basename "$LIB")" -Wl,-rpath,"$M" -lm
ls -la libthread_sdf.so
