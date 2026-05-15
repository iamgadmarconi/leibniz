$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$Venv = Join-Path $Root ".venv"
$Python = Join-Path $Venv "Scripts\python.exe"

$BootstrapPython = $env:OREKIT_EXPORTER_PYTHON
if ([string]::IsNullOrWhiteSpace($BootstrapPython)) {
    $Pyenv313 = Join-Path $env:USERPROFILE ".pyenv\pyenv-win\versions\3.13.2\python.exe"
    if (Test-Path $Pyenv313) {
        $BootstrapPython = $Pyenv313
    } else {
        $BootstrapPython = "python"
    }
}

if (!(Test-Path $Python)) {
    & $BootstrapPython -m venv $Venv
    if ($LASTEXITCODE -ne 0) { throw "Failed to create virtual environment with $BootstrapPython" }
}

& $Python -m pip install --upgrade pip
if ($LASTEXITCODE -ne 0) { throw "Failed to upgrade pip" }
& $Python -m pip install -r (Join-Path $Root "requirements.txt")
if ($LASTEXITCODE -ne 0) { throw "Failed to install Orekit exporter requirements" }

Write-Host "Orekit exporter environment is ready: $Python"
