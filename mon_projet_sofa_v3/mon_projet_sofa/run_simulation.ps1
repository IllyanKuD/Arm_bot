<#
  Lance la simulation SOFA du SO-ARM101.

      .\run_simulation.ps1                 # démo automatique
      .\run_simulation.ps1 angles          # suit scripts\angles.txt (servo en position)
      .\run_simulation.ps1 torques         # applique scripts\torques.txt (couples N.m)
      .\run_simulation.ps1 kinematic       # affiche angles.txt sans physique
      .\run_simulation.ps1 twin            # jumeau numérique (so101_bridge.py sur le PC du robot)
      .\run_simulation.ps1 demo -Python   # lancement direct par Python (vue parfois vide)

  Si PowerShell refuse d'exécuter le script :
      powershell -ExecutionPolicy Bypass -File .\run_simulation.ps1 demo
#>
param(
    [ValidateSet("demo", "angles", "torques", "kinematic", "twin")]
    [string]$Mode = "demo",
    [switch]$Python
)
$ErrorActionPreference = "Stop"

# Récupère les variables enregistrées par setup_windows.ps1 (utile si ce terminal était déjà ouvert)
foreach ($name in @("SOFA_ROOT", "PYTHONPATH")) {
    $v = [Environment]::GetEnvironmentVariable($name, "User")
    if ($v) { Set-Item -Path "env:$name" -Value $v }
}
$env:Path = [Environment]::GetEnvironmentVariable("Path", "User") + ";" +
            [Environment]::GetEnvironmentVariable("Path", "Machine")

if (-not $env:SOFA_ROOT) {
    Write-Host "SOFA_ROOT n'est pas défini : lancez d'abord .\setup_windows.ps1" -ForegroundColor Red
    exit 1
}

$ScriptsDir = Join-Path $PSScriptRoot "scripts"
Push-Location $ScriptsDir
try {
    if (-not $Python) {
        $env:SO101_MODE = $Mode
        & (Join-Path $env:SOFA_ROOT "bin\runSofa.exe") -l SofaPython3 -g imgui so101_scene.py
    } else {
        $pyExe = $null
        if (Get-Command py -ErrorAction SilentlyContinue) {
            try { $pyExe = (& py -3.12 -c "import sys; print(sys.executable)" 2>$null).Trim() } catch { }
        }
        if (-not $pyExe) { $pyExe = "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" }
        if (-not (Test-Path $pyExe)) {
            Write-Host "Python 3.12 introuvable : lancez d'abord .\setup_windows.ps1" -ForegroundColor Red
            exit 1
        }
        & $pyExe so101_scene.py $Mode
    }
} finally {
    Pop-Location
}
