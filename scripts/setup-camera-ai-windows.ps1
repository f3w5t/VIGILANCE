[CmdletBinding()]
param(
    [Parameter(Mandatory = $false)]
    [string]$ModelPath,
    [Parameter(Mandatory = $false)]
    [string]$LabelsPath,
    [Parameter(Mandatory = $false)]
    [double]$Confidence = 0.5
)

$ErrorActionPreference = 'Stop'
$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$Python = Join-Path $ProjectRoot 'python\.venv\Scripts\python.exe'
$Requirements = Join-Path $ProjectRoot 'python\requirements-camera.txt'

if (-not (Test-Path $Python)) {
    Write-Host 'Creating the project Python virtual environment...'
    py -3 -m venv (Join-Path $ProjectRoot 'python\.venv')
}
if (-not (Test-Path $Python)) {
    throw 'Python virtual environment was not created. Install Python 3.10+ and rerun this script.'
}

Write-Host 'Installing optional NumPy + ONNX Runtime into the project virtual environment...'
& $Python -m pip install --upgrade pip
if ($LASTEXITCODE -ne 0) { throw 'pip upgrade failed.' }
& $Python -m pip install -r $Requirements
if ($LASTEXITCODE -ne 0) { throw 'Camera runtime installation failed.' }

& $Python -c "import numpy, onnxruntime; print('NumPy:', numpy.__version__); print('ONNX Runtime:', onnxruntime.__version__)"
if ($LASTEXITCODE -ne 0) { throw 'Camera runtime import check failed.' }

if ($ModelPath) {
    $ResolvedModel = (Resolve-Path -LiteralPath $ModelPath).Path
    if ([IO.Path]::GetExtension($ResolvedModel) -ne '.onnx') {
        throw 'ModelPath must point to an ONNX (.onnx) file.'
    }
    $env:COLLISION_RADAR_CAMERA_MODEL = $ResolvedModel
    [Environment]::SetEnvironmentVariable('COLLISION_RADAR_CAMERA_MODEL', $ResolvedModel, 'User')
}

if ($LabelsPath) {
    $ResolvedLabels = (Resolve-Path -LiteralPath $LabelsPath).Path
    $env:COLLISION_RADAR_CAMERA_LABELS = $ResolvedLabels
    [Environment]::SetEnvironmentVariable('COLLISION_RADAR_CAMERA_LABELS', $ResolvedLabels, 'User')
}

if ($Confidence -lt 0.05 -or $Confidence -gt 0.99) {
    throw 'Confidence must be between 0.05 and 0.99.'
}
$ConfidenceText = $Confidence.ToString([Globalization.CultureInfo]::InvariantCulture)
$env:COLLISION_RADAR_CAMERA_CONFIDENCE = $ConfidenceText
[Environment]::SetEnvironmentVariable('COLLISION_RADAR_CAMERA_CONFIDENCE', $ConfidenceText, 'User')

if (-not $ModelPath) {
    Write-Warning 'Runtime installed, but no model weights were supplied. Camera AI remains unavailable / preview-only.'
    Write-Host 'Run again with -ModelPath C:\path\to\detector.onnx (and optionally -LabelsPath C:\path\to\labels.txt).'
} else {
    Write-Host "ONNX model configured: $ResolvedModel"
    Write-Host 'Restart dev:all so the backend/Python worker inherits the new environment.'
    Write-Warning 'The model must export one of the supported output layouts. Image-space boxes alone are not metric obstacle positions.'
}
