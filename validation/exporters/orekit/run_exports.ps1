$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$Python = Join-Path $Root ".venv\Scripts\python.exe"

if (!(Test-Path $Python)) {
    throw "Missing virtual environment. Run .\setup.ps1 first."
}

$ExportScript = Join-Path $Root "export_orekit_baselines.py"
$OutputDir = Join-Path $Root "exports"
& $Python $ExportScript --output-dir $OutputDir
if ($LASTEXITCODE -ne 0) { throw "Orekit baseline export failed" }
