# Send one or more serial commands to an XPlus device and print the answers.
#   .\tools\cmd.ps1 COM15 INFO
#   .\tools\cmd.ps1 COM15 PAIR INFO
# Waits -Wait ms after each command (default 400).
param([Parameter(Mandatory = $true, Position = 0)][string]$Port,
      [Parameter(Position = 1, ValueFromRemainingArguments = $true)][string[]]$Commands,
      [int]$Wait = 400)
$p = New-Object System.IO.Ports.SerialPort $Port, 115200
$p.DtrEnable = $true  # the receivers (TinyUSB serial) only send while DTR is on
try {
  $p.Open(); Start-Sleep -Milliseconds 300; $p.DiscardInBuffer()
  foreach ($c in $Commands) { $p.WriteLine($c); Start-Sleep -Milliseconds $Wait; $p.ReadExisting().Trim() }
} finally { $p.Close() }
