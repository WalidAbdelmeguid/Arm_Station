[CmdletBinding()]
param(
    [ValidateRange(1024, 65535)][int]$Port = 8126,
    [switch]$Install
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$python = Join-Path $root 'venv\Scripts\python.exe'
$web = Join-Path $root 'station\web'
Push-Location $root
try {
    if (-not (Test-Path -LiteralPath $python)) {
        py -3.12 -m venv venv
        if ($LASTEXITCODE -ne 0) { throw 'Could not create the Python 3.12 environment.' }
    }
    & $python -c 'import cv2, fastapi, mediapipe, numpy, pydantic, scipy, serial, ultralytics, uvicorn'
    if ($Install -or $LASTEXITCODE -ne 0) {
        & $python -m pip install -r requirements.txt
        if ($LASTEXITCODE -ne 0) { throw 'Could not install the station backend.' }
    }
    Push-Location $web
    try {
        if ($Install -or -not (Test-Path -LiteralPath '.\node_modules')) {
            npm.cmd ci
            if ($LASTEXITCODE -ne 0) { throw 'Could not install the station frontend.' }
        }
        npm.cmd run build
        if ($LASTEXITCODE -ne 0) { throw 'The station frontend did not build.' }
    } finally { Pop-Location }
    Write-Host "Arm Station will be available at http://127.0.0.1:$Port. Press Ctrl+C to stop."
    & $python -m uvicorn robotics_arm.station.api:app --host 127.0.0.1 --port $Port
} finally { Pop-Location }
