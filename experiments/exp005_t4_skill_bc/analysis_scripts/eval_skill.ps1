# exp005 기술 정책(SkillRunner) T4 평가 실행기 — 터미널 창에서 실시간 출력(-u). 어블레이션 규약(ablation_protocol.json / input_ablation_protocol.json)의
# 실행 규약(열린 고리 8 스텝, 그리퍼 3 값, done_lift 0.015)과 T4·전문가 인자를 고정하고 run 폴더·tag·시드만 바꾼다.
# 사용: powershell -ExecutionPolicy Bypass -File eval_skill.ps1 -Run diffusion_noTau_h10st10_c16_s0 -Tag val_skill_notaus0_ddim50_exec8_snap_lift15 -N 24 -Seed0 500000
#   -Ddim 50 (기본, diffusion 추론 스텝; mlp/act 는 -Ddim 0 → infer_kw 없음)
#   -TauCap 1.2 (기본, 2026-11-02 채택: 손목 토크 CBF — safety_protocol.json). 필터 없는 실행(2026-11-02 이전 결과 재현)은 -TauCap 0.
param(
    [Parameter(Mandatory = $true)][string]$Run,
    [Parameter(Mandatory = $true)][string]$Tag,
    [int]$N = 48, [int]$Seed0 = 0, [int]$Ddim = 50, [int]$Procs = 12,
    [double]$FCap = 0, [double]$Gamma = 1.0,       # 안전층 (safety_protocol.json): FCap > 0 이면 hand_force_cbf (둘 다 > 0 이면 both) — val 0/24 로 제외된 설정, 진단용
    [double]$TauCap = 1.2                          # TauCap > 0 이면 wrist_torque_cbf. 기본 1.2 = 채택 설정 (held-out 비용 없음, val·dev 손상 3 → 0)
)
$root = "C:\Users\PC\Desktop\Claude\casil"
Set-Location $root
$env:PYTHONIOENCODING = "utf-8"
# 워커(12 프로세스)마다 OpenBLAS/OMP 가 코어 수만큼 스레드를 만들어, 평가 여러 개를 동시에 돌리면 "OpenBLAS error: Memory allocation still failed" 로 워커가 죽음
# (2026-11-01 16:25, 72 프로세스 × 24 스레드). 프로세스당 1 스레드로 고정 (SkillRunner 의 torch 스레드도 이미 1).
$env:OPENBLAS_NUM_THREADS = "1"; $env:OMP_NUM_THREADS = "1"; $env:MKL_NUM_THREADS = "1"
$expert = '{"tip_bias_k": 1.5, "tip_bias_after": 6, "insert_time": 25}'
$pol = @{ ckpt = "experiments/exp005_t4_skill_bc/$Run/model.pt"; ens = 0.0; execute = 8; grip_modes = @(0.0, 0.012, 0.035); done_lift = 0.015 }
if ($Ddim -gt 0) { $pol["infer_kw"] = @{ ddim_steps = $Ddim } }
if ($FCap -gt 0 -and $TauCap -gt 0) { $pol["safety"] = @{ kind = "both"; f_cap = $FCap; gamma = $Gamma; tau_cap = $TauCap } }
elseif ($FCap -gt 0) { $pol["safety"] = @{ kind = "hand_force_cbf"; f_cap = $FCap; gamma = $Gamma } }
elseif ($TauCap -gt 0) { $pol["safety"] = @{ kind = "wrist_torque_cbf"; tau_cap = $TauCap; gamma = $Gamma } }
$t4 = @{ near_q6_start = @{ R = -0.25 }; near_search_prior = @{ R = @(0.0026, 0.0032); L = @(0.0024, -0.0079) }; near_tip_bias_max = @{ R = 0.005 }; skill_policy = $pol }
$t4json = $t4 | ConvertTo-Json -Compress -Depth 6
Write-Host "run=$Run tag=$Tag n=$N seed0=$Seed0 ddim=$Ddim fcap=$FCap taucap=$TauCap gamma=$Gamma"
Write-Host "t4_kw=$t4json"
# 네이티브 exe 에 JSON 을 넘길 때 안쪽 " 는 \" 로 (Windows 인자 규칙)
$eq = $expert.Replace('"', '\"'); $tq = $t4json.Replace('"', '\"')
& "$root\.venv\Scripts\python.exe" -u scripts\eval_t4.py --n $N --seed0 $Seed0 --procs $Procs --supply pick --perception camera --tag $Tag --expert_kw "$eq" --t4_kw "$tq"
