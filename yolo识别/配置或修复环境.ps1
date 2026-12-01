$ErrorActionPreference = 'Stop'
$yoloRoot = $PSScriptRoot
$pythonBase = Join-Path $yoloRoot 'Python310\python.exe'
$python = Join-Path $yoloRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $pythonBase)) {
    throw 'Missing local Python310 runtime. Restore this folder from the prepared project copy.'
}
$env:PYTHONUTF8 = '1'
$env:PIP_CACHE_DIR = Join-Path $yoloRoot 'pip-cache'
& $pythonBase -m venv (Join-Path $yoloRoot '.venv')
if ($LASTEXITCODE -ne 0) { throw 'Virtual environment creation failed' }
$torchWheel = Join-Path $yoloRoot 'pip-cache\wheels\torch-2.10.0+cu128-cp310-cp310-win_amd64.whl'
$visionWheel = Join-Path $yoloRoot 'pip-cache\wheels\torchvision-0.25.0+cu128-cp310-cp310-win_amd64.whl'
if ((Test-Path -LiteralPath $torchWheel) -and (Test-Path -LiteralPath $visionWheel)) {
    if ((Get-FileHash -LiteralPath $torchWheel -Algorithm SHA256).Hash.ToLower() -ne '14d2831b9292c3a9b0d80116451315a08ffe8db745d403d06000bc47165b1f9e') { throw 'Cached torch checksum mismatch' }
    if ((Get-FileHash -LiteralPath $visionWheel -Algorithm SHA256).Hash.ToLower() -ne 'cef372be1a78856000cd04b72e5d738a0d851022c68b6900cbbd61dc91c25f79') { throw 'Cached torchvision checksum mismatch' }
    & $python -m pip install $torchWheel $visionWheel --index-url https://pypi.org/simple
} else {
    & $python -m pip install torch==2.10.0 torchvision==0.25.0 --index-url https://download.pytorch.org/whl/cu128
}
if ($LASTEXITCODE -ne 0) { throw 'PyTorch installation failed' }
$lockFile = Join-Path $yoloRoot 'requirements-lock.txt'
if (Test-Path -LiteralPath $lockFile) {
    & $python -m pip install --requirement $lockFile --index-url https://pypi.org/simple
} else {
    & $python -m pip install ultralytics==8.4.220 --index-url https://pypi.org/simple
}
if ($LASTEXITCODE -ne 0) { throw 'Ultralytics installation failed' }
& $python -m pip check
if ($LASTEXITCODE -ne 0) { throw 'Dependency check failed' }
& $python -X utf8 (Join-Path $yoloRoot 'verify_environment.py')
if ($LASTEXITCODE -ne 0) { throw 'Inference verification failed' }
