$ErrorActionPreference = 'Stop'

$Version = '3.12.10'
$ArchiveName = "python-$Version-embed-amd64.zip"
$DownloadUrl = "https://www.python.org/ftp/python/$Version/$ArchiveName"
$BuildDirectory = Join-Path $PSScriptRoot '..\build'
$RuntimeDirectory = Join-Path $BuildDirectory 'python-runtime'
$ArchivePath = Join-Path $BuildDirectory $ArchiveName
$PythonPathFile = Join-Path $RuntimeDirectory "python$($Version.Split('.')[0])$($Version.Split('.')[1])._pth"

New-Item -ItemType Directory -Force -Path $BuildDirectory | Out-Null
if (-not (Test-Path -LiteralPath (Join-Path $RuntimeDirectory 'python.exe'))) {
  Write-Host "Downloading Python $Version embeddable runtime..."
  Invoke-WebRequest -Uri $DownloadUrl -OutFile $ArchivePath
  if (Test-Path -LiteralPath $RuntimeDirectory) {
    Remove-Item -LiteralPath $RuntimeDirectory -Recurse -Force
  }
  New-Item -ItemType Directory -Force -Path $RuntimeDirectory | Out-Null
  Expand-Archive -LiteralPath $ArchivePath -DestinationPath $RuntimeDirectory -Force
}

if (-not (Test-Path -LiteralPath $PythonPathFile)) {
  throw "Expected Python runtime configuration was not found: $PythonPathFile"
}
$PathConfig = Get-Content -LiteralPath $PythonPathFile -Raw
if ($PathConfig -notmatch '(?m)^import site\s*$') {
  $PathConfig = $PathConfig -replace '(?m)^#import site\s*$', 'import site'
}
if ($PathConfig -notmatch '(?m)^\.\.\\python\s*$') {
  $PathConfig = $PathConfig.TrimEnd("`r", "`n") + "`r`n..\python`r`n"
}
Set-Content -LiteralPath $PythonPathFile -Value $PathConfig -NoNewline -Encoding ASCII

Remove-Item -LiteralPath $ArchivePath -Force -ErrorAction SilentlyContinue
Write-Host "Python runtime ready at $RuntimeDirectory"
