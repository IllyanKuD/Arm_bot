<#
  Installation de l'environnement pour la simulation SO-ARM101 (Windows 10/11).

  Lancer dans PowerShell, depuis le dossier mon_projet_sofa :
      powershell -ExecutionPolicy Bypass -File .\setup_windows.ps1

  Options :
      -SofaDir  "D:\SOFA"            dossier où télécharger/décompresser SOFA (défaut C:\SOFA)
      -SofaRoot "D:\SOFA\SOFA_v26.06.00_Win64"   utiliser un SOFA déjà décompressé
      -SofaVersion "v26.06.00"

  Ce que fait le script (aucun droit administrateur requis) :
      1. installe Python 3.12 (version imposée par les binaires SOFA) via winget si besoin
      2. installe Microsoft Visual C++ 2015-2022 Redistributable (x64)
      3. installe numpy et scipy pour Python 3.12
      4. télécharge et décompresse SOFA si besoin
      5. définit SOFA_ROOT, PYTHONPATH et PATH pour votre utilisateur
      6. lance les tests (cinématique + SOFA sans fenêtre)
#>
param(
    [string]$SofaDir = "C:\SOFA",
    [string]$SofaRoot = "",
    [string]$SofaVersion = "v26.06.00"
)

$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"   # Invoke-WebRequest beaucoup plus rapide

function Step($msg) { Write-Host "`n=== $msg ===" -ForegroundColor Cyan }
function Ok($msg)   { Write-Host "  [OK] $msg" -ForegroundColor Green }
function Warn($msg) { Write-Host "  [!]  $msg" -ForegroundColor Yellow }
function Fail($msg) { Write-Host "  [X]  $msg" -ForegroundColor Red; exit 1 }

function Refresh-Path {
    $env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" +
                [Environment]::GetEnvironmentVariable("Path", "User")
}

function Find-Python312 {
    # 1) lanceur "py" officiel
    if (Get-Command py -ErrorAction SilentlyContinue) {
        try {
            $exe = & py -3.12 -c "import sys; print(sys.executable)" 2>$null
            if ($LASTEXITCODE -eq 0 -and $exe -and (Test-Path $exe)) { return $exe.Trim() }
        } catch { }
    }
    # 2) emplacements habituels
    $candidates = @(
        "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe",
        "$env:ProgramFiles\Python312\python.exe"
    )
    foreach ($c in $candidates) { if (Test-Path $c) { return $c } }
    return $null
}

$ProjectDir = $PSScriptRoot
$ScriptsDir = Join-Path $ProjectDir "scripts"

# --------------------------------------------------------------------------
Step "0/6 Vérifications"
if (-not (Test-Path (Join-Path $ScriptsDir "so101_scene.py"))) {
    Fail "Lancez ce script depuis le dossier mon_projet_sofa (scripts\so101_scene.py introuvable)."
}
if ($ProjectDir -match '[^\x00-\x7F]') {
    Warn "Le chemin du projet contient des caractères accentués : $ProjectDir"
    Warn "SOFA peut ne pas trouver les meshes. Déplacez le projet, par ex. dans C:\Projets\mon_projet_sofa"
} else { Ok "Chemin du projet : $ProjectDir" }
$hasWinget = [bool](Get-Command winget -ErrorAction SilentlyContinue)
if ($hasWinget) { Ok "winget disponible" } else { Warn "winget absent : les installations automatiques seront ignorées" }

# --------------------------------------------------------------------------
Step "1/6 Python 3.12"
$Python = Find-Python312
if (-not $Python) {
    if (-not $hasWinget) {
        Fail "Installez Python 3.12 (64 bits) depuis https://www.python.org/downloads/ puis relancez ce script."
    }
    Write-Host "  Installation de Python 3.12 via winget..."
    winget install -e --id Python.Python.3.12 --scope user --accept-package-agreements --accept-source-agreements
    Refresh-Path
    $Python = Find-Python312
    if (-not $Python) { Fail "Python 3.12 introuvable après installation. Fermez/rouvrez PowerShell et relancez." }
}
Ok "Python 3.12 : $Python"

# --------------------------------------------------------------------------
Step "2/6 Visual C++ Redistributable 2015-2022 (x64)"
if ($hasWinget) {
    winget install -e --id Microsoft.VCRedist.2015+.x64 --accept-package-agreements --accept-source-agreements | Out-Host
    Ok "Visual C++ Redistributable installé (ou déjà présent)"
} else {
    Warn "Installez-le à la main : https://aka.ms/vs/17/release/vc_redist.x64.exe"
}

# --------------------------------------------------------------------------
Step "3/6 Paquets Python (numpy, scipy)"
& $Python -m pip install --upgrade pip --quiet
& $Python -m pip install numpy scipy --quiet
if ($LASTEXITCODE -ne 0) { Fail "pip install a échoué" }
Ok "numpy et scipy installés"

# --------------------------------------------------------------------------
Step "4/6 SOFA $SofaVersion"
function Find-SofaRoot($dir) {
    if (-not (Test-Path $dir)) { return $null }
    $hit = Get-ChildItem -Path $dir -Recurse -Filter "runSofa.exe" -ErrorAction SilentlyContinue |
           Select-Object -First 1
    if ($hit) { return (Split-Path (Split-Path $hit.FullName -Parent) -Parent) }
    return $null
}

if ($SofaRoot -and (Test-Path $SofaRoot)) {
    $SofaRoot = (Resolve-Path $SofaRoot).Path
} else {
    $SofaRoot = $null
    if ($env:SOFA_ROOT -and (Test-Path (Join-Path $env:SOFA_ROOT "bin"))) { $SofaRoot = $env:SOFA_ROOT }
    if (-not $SofaRoot) { $SofaRoot = Find-SofaRoot $SofaDir }
}

if (-not $SofaRoot) {
    New-Item -ItemType Directory -Force -Path $SofaDir | Out-Null
    $zipName = "SOFA_" + $SofaVersion + "_Win64.zip"
    $url = "https://github.com/sofa-framework/sofa/releases/download/$SofaVersion/$zipName"
    $zip = Join-Path $SofaDir $zipName
    Write-Host "  Téléchargement de $url (plusieurs centaines de Mo)..."
    try {
        Invoke-WebRequest -Uri $url -OutFile $zip -UseBasicParsing
    } catch {
        Warn "Téléchargement automatique impossible ($($_.Exception.Message))."
        Warn "Téléchargez le fichier Windows (Win64 .zip) ici :"
        Warn "  https://github.com/sofa-framework/sofa/releases/tag/$SofaVersion"
        Warn "décompressez-le dans $SofaDir puis relancez ce script."
        exit 1
    }
    Write-Host "  Décompression..."
    Expand-Archive -Path $zip -DestinationPath $SofaDir -Force
    Remove-Item $zip
    $SofaRoot = Find-SofaRoot $SofaDir
    if (-not $SofaRoot) { Fail "runSofa.exe introuvable dans $SofaDir après décompression." }
}
Ok "SOFA_ROOT = $SofaRoot"

$site = Get-ChildItem -Path $SofaRoot -Recurse -Directory -Filter "site-packages" -ErrorAction SilentlyContinue |
        Where-Object { Test-Path (Join-Path $_.FullName "Sofa") } | Select-Object -First 1
if (-not $site) { Fail "Module Python de SOFA (SofaPython3\...\site-packages\Sofa) introuvable dans $SofaRoot" }
$SitePackages = $site.FullName
Ok "SofaPython3 : $SitePackages"

# --------------------------------------------------------------------------
Step "5/6 Variables d'environnement (utilisateur)"
[Environment]::SetEnvironmentVariable("SOFA_ROOT", $SofaRoot, "User")

$pp = [Environment]::GetEnvironmentVariable("PYTHONPATH", "User")
$ppItems = @()
if ($pp) { $ppItems = $pp.Split(";") | Where-Object { $_ -and ($_ -notmatch "SofaPython3") } }
$ppNew = (@($SitePackages) + $ppItems) -join ";"
[Environment]::SetEnvironmentVariable("PYTHONPATH", $ppNew, "User")

$userPath = [Environment]::GetEnvironmentVariable("Path", "User")
$sofaBin = Join-Path $SofaRoot "bin"
$pathItems = @()
if ($userPath) { $pathItems = $userPath.Split(";") | Where-Object { $_ -and ($_ -notmatch "SOFA_v") } }
$pathNew = (@($sofaBin) + $pathItems) -join ";"
[Environment]::SetEnvironmentVariable("Path", $pathNew, "User")

# pour la session en cours
$env:SOFA_ROOT = $SofaRoot
$env:PYTHONPATH = $ppNew
Refresh-Path
Ok "SOFA_ROOT, PYTHONPATH et PATH enregistrés (valables dans les nouveaux terminaux)"

# --------------------------------------------------------------------------
Step "6/6 Tests"
Push-Location $ScriptsDir
try {
    & $Python so101_kinematics.py
    if ($LASTEXITCODE -ne 0) { Fail "Le test de cinématique a échoué" }
    Ok "Cinématique"
    & $Python test_headless.py
    if ($LASTEXITCODE -ne 0) { Fail "Le test SOFA a échoué (voir messages ci-dessus et README_WINDOWS.md)" }
} finally {
    Pop-Location
}

Write-Host "`nInstallation terminée. Pour lancer la simulation :" -ForegroundColor Green
Write-Host "    .\run_simulation.ps1            (démo)"
Write-Host "    .\run_simulation.ps1 angles     (suit scripts\angles.txt)"
