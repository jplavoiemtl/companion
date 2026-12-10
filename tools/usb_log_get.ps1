# Download an SD log file from the board over USB serial (docs/sd_usb_log_retrieval_plan.md).
# Sends one command, decodes the @@BEGIN / @@D <n> <base64> / @@END transfer and checks the
# byte count and CRC-32 against @@END. Run from PowerShell on the PC with the board on USB:
#   .\tools\usb_log_get.ps1 -Command "log list"
#   .\tools\usb_log_get.ps1 -Command "log get current" -OutFile C:\temp\current.log
#   .\tools\usb_log_get.ps1 -Command "log get 8" -OutFile C:\temp\archive-8.log
# Opening the port can reset the board: do not run it while a test is in progress.
# Only one program can hold the port (close the VS Code serial monitor first).
# Keep downloaded logs out of git.
param(
  [string]$Command = 'log list',
  [string]$OutFile,
  [string]$Port = 'COM4',
  [string]$BootFile,          # optional: save what arrives during -BootWait
  [int]$BootWait = 0,         # seconds to wait (and capture) before sending the command
  [int]$Timeout = 300         # seconds; a 2 MB archive takes about 3 minutes
)
$ErrorActionPreference = 'Stop'
if ($OutFile) { $OutFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutFile) }
if ($BootFile) { $BootFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($BootFile) }
$crcTable = New-Object 'uint32[]' 256
for ($n = 0; $n -lt 256; $n++) {
  $c = [uint32]$n
  for ($k = 0; $k -lt 8; $k++) {
    if ($c -band 1) { $c = [uint32]([uint32]3988292384 -bxor ($c -shr 1)) } else { $c = [uint32]($c -shr 1) }
  }
  $crcTable[$n] = $c
}
$p = New-Object System.IO.Ports.SerialPort $Port, 115200
$p.DtrEnable = $false; $p.RtsEnable = $false; $p.WriteTimeout = 5000
$p.Open()
try {
  $bootText = New-Object System.Text.StringBuilder
  $t0 = [DateTime]::Now
  while (([DateTime]::Now - $t0).TotalSeconds -lt $BootWait) {
    $s = $p.ReadExisting(); if ($s) { [void]$bootText.Append($s) }; Start-Sleep -Milliseconds 100
  }
  if ($BootFile) { [IO.File]::WriteAllText($BootFile, $bootText.ToString()) }

  $p.DiscardInBuffer()
  $p.Write("$Command`n")
  $ms = New-Object System.IO.MemoryStream
  $crc = [uint32]4294967295; $inXfer = $false; $dataLines = 0
  $other = New-Object 'System.Collections.Generic.List[string]'
  $result = 'timeout'; $buf = ''; $t0 = [DateTime]::Now
  while (([DateTime]::Now - $t0).TotalSeconds -lt $Timeout) {
    $buf += $p.ReadExisting()
    while (($i = $buf.IndexOf("`n")) -ge 0) {
      $line = $buf.Substring(0, $i).TrimEnd("`r"); $buf = $buf.Substring($i + 1)
      if ($line.StartsWith('@@BEGIN')) { $inXfer = $true; $other.Add($line) }
      elseif ($line.StartsWith('@@D ') -and $inXfer) {
        $b = [Convert]::FromBase64String($line.Split(' ')[2]); $ms.Write($b, 0, $b.Length); $dataLines++
        foreach ($x in $b) { $crc = [uint32]($crcTable[($crc -bxor $x) -band 0xFF] -bxor ($crc -shr 8)) }
      }
      elseif (($line.StartsWith('@@END') -and $inXfer) -or $line.StartsWith('@@ERR') -or $line.StartsWith('@@LIST_END')) {
        $result = $line; $other.Add($line); break
      }
      elseif ($line.Length -gt 0) { $other.Add($line) }
    }
    if ($result -ne 'timeout') { break }
    Start-Sleep -Milliseconds 20
  }
} finally { $p.Close() }
$crc = [uint32]($crc -bxor [uint32]4294967295)
$crcHex = '{0:X8}' -f $crc
if ($result.StartsWith('@@END')) {
  $ok = ($result -match "bytes=$($ms.Length)\b") -and ($result -match "lines=$dataLines\b") -and ($result -match "crc32=$crcHex\b")
  if ($ok -and $OutFile) { [IO.File]::WriteAllBytes($OutFile, $ms.ToArray()) }
  "RESULT: $(if ($ok) { 'OK' } else { 'MISMATCH, file not saved' }) bytes=$($ms.Length) lines=$dataLines crc32=$crcHex"
} else {
  "RESULT: $result"
}
'--- other lines (serial output, @@FILE list) ---'
$other -join [Environment]::NewLine
