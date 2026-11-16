# exp005 학습·평가 실시간 모니터 (터미널 창용). 사용: powershell -ExecutionPolicy Bypass -File watch_runs.ps1 [-Every 15]
# GPU, 실행 중인 python(학습 run / 평가 tag), 학습 폴더 완료 여부(val L1), results/t4 평가 폴더 성공 수, 백그라운드 출력 마지막 줄.
param([int]$Every = 15, [string]$TrainFilter = "diffusion_no*", [string]$EvalFilter = "*skill_no*")
$root = "C:\Users\PC\Desktop\Claude\casil"
$tasks = "C:\Users\PC\AppData\Local\Temp\claude\C--Users-PC-Desktop-Claude\2c91c55c-1007-4090-bcc1-0a3821fefc38\tasks"
while ($true) {
    Clear-Host
    Write-Host ("=== {0}   ({1} s 마다 갱신, Ctrl-C 종료)" -f (Get-Date -Format "HH:mm:ss"), $Every) -ForegroundColor Cyan
    Write-Host "--- GPU (util, used, total)" -ForegroundColor Yellow
    nvidia-smi --query-gpu=utilization.gpu,memory.used,memory.total --format=csv,noheader
    Write-Host "--- 실행 중 python" -ForegroundColor Yellow
    $procs = Get-CimInstance Win32_Process -Filter "Name='python.exe'"
    $seen = @{}                                  # .venv 의 python.exe 는 실제 인터프리터를 같은 인자로 다시 띄우므로 이름으로 중복 제거
    foreach ($p in $procs) {
        $c = $p.CommandLine
        $t0 = $p.CreationDate.ToString("HH:mm")
        if ($c -match "train_skill_bc.py --run (\S+)") { $seen["학습  " + $Matches[1]] = $t0 }
        elseif ($c -match "eval_t4.py .*--tag (\S+)") { $seen["평가  " + $Matches[1]] = $t0 }
    }
    "  python 프로세스 {0} 개 (워커 포함)" -f @($procs).Count
    foreach ($k in ($seen.Keys | Sort-Object)) { "  {0,-50} 시작 {1}" -f $k, $seen[$k] }
    if ($seen.Count -eq 0) { "  (없음)" }
    Write-Host "--- 학습 폴더 experiments/exp005_t4_skill_bc/$TrainFilter" -ForegroundColor Yellow
    Get-ChildItem "$root\experiments\exp005_t4_skill_bc" -Directory -Filter $TrainFilter | Sort-Object Name | ForEach-Object {
        $lg = Join-Path $_.FullName "train_log.json"
        if (Test-Path $lg) {
            $j = Get-Content $lg -Raw -Encoding UTF8 | ConvertFrom-Json
            "  완료  {0,-36} epoch {1}  val L1 {2:N4}" -f $_.Name, $j[-1].epoch, $j[-1].val_l1
        } else { "  진행  {0}" -f $_.Name }
    }
    Write-Host "--- 평가 폴더 results/t4/$EvalFilter" -ForegroundColor Yellow
    Get-ChildItem "$root\results\t4" -Directory -Filter $EvalFilter | Sort-Object Name | ForEach-Object {
        $s = Join-Path $_.FullName "summary.json"
        if (Test-Path $s) {
            $j = Get-Content $s -Raw -Encoding UTF8 | ConvertFrom-Json
            "  완료  {0,-70} 성공 {1}/{2}  손상 {3}  {4:N0} s" -f $_.Name, $j.success, $j.n, $j.damaged, $j.wall_s
        } else { "  진행  {0}" -f $_.Name }
    }
    Write-Host "--- 백그라운드 출력 마지막 줄 (python 출력은 버퍼링되어 끝날 때 한 번에 나옴)" -ForegroundColor Yellow
    Get-ChildItem $tasks -Filter "*.output" -ErrorAction SilentlyContinue | Sort-Object LastWriteTime -Descending | Select-Object -First 8 | ForEach-Object {
        $t = Get-Content $_.FullName -Tail 1 -Encoding UTF8 -ErrorAction SilentlyContinue
        "  {0}  {1}" -f $_.LastWriteTime.ToString("HH:mm"), $t
    }
    Start-Sleep -Seconds $Every
}
