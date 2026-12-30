# PLATOON-X - journal evidence campaigns for the link-aware envelope + range-sensor fallback.
# Run from the project root inside chrono_env:
#     powershell -ExecutionPolicy Bypass -File run_journal_campaigns.ps1                 # all parts
#     powershell -ExecutionPolicy Bypass -File run_journal_campaigns.ps1 -Parts A,B      # chosen parts
# Every part writes its own CSV (never overwrites another) and the console is logged to journal_logs\.
# Seeds: 101-120 = design seeds (used ONLY for the parameter sweeps, part C);
#        301-350 = FRESH seeds never looked at during design (parts A, B, D, E, F).
# Approx. runs: A 480 | B 200 | C 480 | D 400 | E 240 | F 240  (~2,040 total at --jobs 8)

param([string[]]$Parts = @('A','B','C','D','E','F'), [int]$Jobs = 8)

# With "powershell -File", "-Parts A,B,E" arrives as ONE string "A,B,E" -> split it ourselves.
$Parts = @(($Parts -join ',').Split(',') | ForEach-Object { $_.Trim().ToUpper() } | Where-Object { $_ -ne '' })
$valid = @('A','B','C','D','E','F')
$bad = @($Parts | Where-Object { $valid -notcontains $_ })
if ($bad.Count -gt 0 -or $Parts.Count -eq 0) {
    Write-Host "Unknown part(s): $($bad -join ', ')   Use letters from: A B C D E F   e.g. -Parts A,B,E" -ForegroundColor Red
    exit 1
}
Write-Host "Running parts: $($Parts -join ', ')   (jobs = $Jobs)" -ForegroundColor Green

# --- environment guard: the active python MUST be able to import pychrono.vehicle (i.e. the
#     chrono_env conda env). If this script is launched with "powershell -File ...", that new
#     window may start in conda 'base' (no pychrono); run it from your activated chrono_env shell.
$pyexe = (python -c "import sys; print(sys.executable)" 2>$null)
$okChrono = $false
python -c "import pychrono.vehicle" 2>$null; if ($LASTEXITCODE -eq 0) { $okChrono = $true }
if (-not $okChrono) {
    Write-Host "`nSTOP: this python cannot import pychrono.vehicle -> wrong environment." -ForegroundColor Red
    Write-Host "  python in use: $pyexe" -ForegroundColor Red
    Write-Host "  Fix: run the script INSIDE your activated chrono_env shell, not with 'powershell -File':" -ForegroundColor Yellow
    Write-Host "       conda activate chrono_env" -ForegroundColor Yellow
    Write-Host "       Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass -Force" -ForegroundColor Yellow
    Write-Host "       .\run_journal_campaigns.ps1 -Parts A,B,E" -ForegroundColor Yellow
    exit 1
}
Write-Host "python OK (pychrono importable): $pyexe" -ForegroundColor Green

New-Item -ItemType Directory -Force -Path journal_logs | Out-Null
$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
Start-Transcript -Path "journal_logs\journal_$stamp.txt" -Append | Out-Null

function Run($label, $argline) {
    Write-Host "`n#### [$label] python chrono_envelope_study.py $argline" -ForegroundColor Cyan
    $s = Get-Date
    Invoke-Expression "python chrono_envelope_study.py $argline --jobs $Jobs"
    Write-Host ("#### [$label] done in {0:N0} min  (finished {1:HH:mm})" -f ((Get-Date) - $s).TotalMinutes, (Get-Date)) -ForegroundColor Cyan
}

$t0 = Get-Date
python link_envelope.py; python acc_fallback.py; python jitter_channel.py   # self-tests first

if ($Parts -contains 'A') {   # A. FRESH-SEED confirmation of the main result (closes the seed-contamination note)
    Run "A1 stress fresh"        "--campaign stress       --seeds 50 --seed-start 301 --arms 4"
    Run "A2 stress-early fresh"  "--campaign stress-early --seeds 50 --seed-start 301 --arms 4"
    Run "A3 blackout fresh"      "--campaign blackout     --seeds 20 --seed-start 301 --arms 4"
}
if ($Parts -contains 'B') {   # B. NO-HARM in normal driving: fallback must never switch on (fb% = 0)
    Run "B1 normal no-harm"      "--campaign normal --seeds 20 --seed-start 301 --arms-list adaptive+dc+env+acc"
}
if ($Parts -contains 'C') {   # C. SENSITIVITY of the hand-set parameters (design seeds 101-120)
    Run "C1 sweep FB_ON"         "--campaign stress     --seeds 20 --arms-list adaptive+dc+env+acc --sweep C6.FB_ON=0.3,0.5,0.8"
    Run "C2 sweep V_CAP stress"  "--campaign stress     --seeds 20 --arms-list adaptive+dc+env+acc --sweep LE.V_CAP_FRAC.CRITICAL=0.65,0.75,0.85"
    Run "C3 sweep V_CAP hidelay" "--campaign high-delay --seeds 20 --arms-list adaptive+dc+env+acc --sweep LE.V_CAP_FRAC.CRITICAL=0.65,0.75,0.85"
    Run "C4 sweep A_MAX crit"    "--campaign stress     --seeds 20 --arms-list adaptive+dc+env+acc --sweep LE.A_MAX.CRITICAL=0.3,0.5,1.0"
    Run "C5 sweep TAU_FF"        "--campaign stress     --seeds 20 --arms-list adaptive+dc+env+acc --sweep LE.TAU_FF=0.15,0.30,0.60"
    Run "C6 sweep tracker ALPHA" "--campaign stress     --seeds 20 --arms-list adaptive+dc+env+acc --sweep AF.ALPHA=0.4,0.6,0.8"
}
if ($Parts -contains 'D') {   # D. OTHER CONTROLLERS under the same layers (fresh seeds)
    Run "D1 DMPC stress"         "--campaign stress   --seeds 30 --seed-start 301 --arms 4 --controller dmpc"
    Run "D2 DMPC blackout"       "--campaign blackout --seeds 20 --seed-start 301 --arms 4 --controller dmpc"
    Run "D3 consensus stress"    "--campaign stress   --seeds 30 --seed-start 301 --arms 4 --controller consensus"
    Run "D4 consensus blackout"  "--campaign blackout --seeds 20 --seed-start 301 --arms 4 --controller consensus"
}
if ($Parts -contains 'E') {   # E. JITTER (objective 1): per-packet delay spread 50/100/200 ms
    Run "E1 jitter"              "--campaign jitter --seeds 20 --seed-start 301 --arms 4"
}
if ($Parts -contains 'F') {   # F. SENSOR ROBUSTNESS of the fallback (fresh seeds, stress)
    $arms = "--arms-list adaptive+dc+acc,adaptive+dc+env+acc"
    Run "F1 sensor noise 15cm"   "--campaign stress --seeds 20 --seed-start 301 $arms --set C6.SENSOR_KW.noise_std=0.15 --tag sens-noise15cm"
    Run "F2 sensor dropout 20%"  "--campaign stress --seeds 20 --seed-start 301 $arms --set C6.SENSOR_KW.dropout_prob=0.20 --tag sens-drop20"
    Run "F3 sensor blind bursts" "--campaign stress --seeds 20 --seed-start 301 $arms --set C6.SENSOR_BURST_RATE=0.2 --tag sens-burst0.2x0.5s"
    Run "F4 sensor all combined" "--campaign stress --seeds 20 --seed-start 301 $arms --set C6.SENSOR_KW.noise_std=0.15 --set C6.SENSOR_KW.dropout_prob=0.20 --set C6.SENSOR_BURST_RATE=0.2 --tag sens-worst"
}

Write-Host ("`nALL DONE in {0:N1} h" -f ((Get-Date) - $t0).TotalHours) -ForegroundColor Green
Stop-Transcript | Out-Null
