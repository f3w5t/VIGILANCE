$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing

$BrandingDirectory = Join-Path $PSScriptRoot '..\branding\assets'
$SourcePath = Join-Path $BrandingDirectory 'Neon Radar Shield Car Icon.png'
$PublicBrandingDirectory = Join-Path $PSScriptRoot '..\public\branding'
$BuildDirectory = Join-Path $PSScriptRoot '..\build'
$IconPath = Join-Path $BuildDirectory 'app.ico'
if (-not (Test-Path -LiteralPath $SourcePath)) {
  throw "VIGILANCE icon source was not found: $SourcePath"
}
New-Item -ItemType Directory -Force -Path $BrandingDirectory, $PublicBrandingDirectory | Out-Null
New-Item -ItemType Directory -Force -Path $BuildDirectory | Out-Null

$Sizes = @(16, 24, 32, 48, 64, 128, 256)
$Frames = New-Object 'System.Collections.Generic.List[object]'
$SourceImage = [System.Drawing.Image]::FromFile($SourcePath)
try {
  foreach ($Size in $Sizes) {
    $Bitmap = [System.Drawing.Bitmap]::new($Size, $Size, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
    $Graphics = [System.Drawing.Graphics]::FromImage($Bitmap)
    $PngStream = New-Object System.IO.MemoryStream
    try {
      $Graphics.Clear([System.Drawing.Color]::Transparent)
      $Graphics.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
      $Graphics.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
      $Graphics.PixelOffsetMode = [System.Drawing.Drawing2D.PixelOffsetMode]::HighQuality

      $Scale = [Math]::Min($Size / $SourceImage.Width, $Size / $SourceImage.Height)
      $DrawWidth = [Math]::Max(1, [int][Math]::Round($SourceImage.Width * $Scale))
      $DrawHeight = [Math]::Max(1, [int][Math]::Round($SourceImage.Height * $Scale))
      $Graphics.DrawImage($SourceImage, [int](($Size - $DrawWidth) / 2), [int](($Size - $DrawHeight) / 2), $DrawWidth, $DrawHeight)

      $Bitmap.Save($PngStream, [System.Drawing.Imaging.ImageFormat]::Png)
      $PngBytes = [byte[]]$PngStream.ToArray()
      [System.IO.File]::WriteAllBytes((Join-Path $BrandingDirectory "vigilance-mark-$Size.png"), $PngBytes)
      if ($Size -eq 32) {
        [System.IO.File]::WriteAllBytes((Join-Path $PublicBrandingDirectory 'vigilance-mark-32.png'), $PngBytes)
      }
      if ($Size -eq 64) {
        [System.IO.File]::WriteAllBytes((Join-Path $PublicBrandingDirectory 'vigilance-mark-64.png'), $PngBytes)
      }
      $Frames.Add([pscustomobject]@{ Size = $Size; Bytes = $PngBytes })
    }
    finally {
      $PngStream.Dispose()
      $Graphics.Dispose()
      $Bitmap.Dispose()
    }
  }
}
finally {
  $SourceImage.Dispose()
}

$IconStream = [System.IO.MemoryStream]::new()
$IconWriter = [System.IO.BinaryWriter]::new($IconStream)
try {
  $IconWriter.Write([UInt16]0)
  $IconWriter.Write([UInt16]1)
  $IconWriter.Write([UInt16]$Frames.Count)
  $Offset = 6 + (16 * $Frames.Count)
  foreach ($Frame in $Frames) {
    $Dimension = if ($Frame.Size -eq 256) { [byte]0 } else { [byte]$Frame.Size }
    $IconWriter.Write($Dimension)
    $IconWriter.Write($Dimension)
    $IconWriter.Write([byte]0)
    $IconWriter.Write([byte]0)
    $IconWriter.Write([UInt16]1)
    $IconWriter.Write([UInt16]32)
    $IconWriter.Write([UInt32]$Frame.Bytes.Length)
    $IconWriter.Write([UInt32]$Offset)
    $Offset += $Frame.Bytes.Length
  }
  foreach ($Frame in $Frames) {
    $IconWriter.Write([byte[]]$Frame.Bytes)
  }
  [System.IO.File]::WriteAllBytes($IconPath, $IconStream.ToArray())
}
finally {
  $IconWriter.Dispose()
  $IconStream.Dispose()
}

Write-Host "Generated VIGILANCE PNG icon sizes ($($Sizes -join ', ')) and multi-resolution ICO: $IconPath"
