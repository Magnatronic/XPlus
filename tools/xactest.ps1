# Watches every Xbox controller on this PC (XInput, as Xbox games see them) for a while and reports
# what moved: for checking a receiver plugged into the Xbox Adaptive Controller.
#   .\tools\xactest.ps1 [seconds]
# Start it, then press T on the Cardputer (test sweep; for 4 directions press S first so it draws
# circles). Left USB port of the XAC = its left stick, right port = right stick.
param([int]$Seconds = 20)
Add-Type -TypeDefinition @"
using System; using System.Runtime.InteropServices;
public static class XI {
  [StructLayout(LayoutKind.Sequential)] public struct GAMEPAD { public ushort wButtons; public byte bLeftTrigger, bRightTrigger; public short sThumbLX, sThumbLY, sThumbRX, sThumbRY; }
  [StructLayout(LayoutKind.Sequential)] public struct STATE { public uint dwPacketNumber; public GAMEPAD Gamepad; }
  [DllImport("xinput1_4.dll")] public static extern uint XInputGetState(uint i, out STATE s);
}
"@
$stats = @{}
$end = (Get-Date).AddSeconds($Seconds)
Write-Host "Watching for $Seconds s: press T on the Cardputer now..." -ForegroundColor Cyan
while ((Get-Date) -lt $end) {
  for ($i = 0; $i -lt 4; $i++) {
    $s = New-Object XI+STATE
    if ([XI]::XInputGetState($i, [ref]$s) -ne 0) { continue }
    if (-not $stats.ContainsKey($i)) { $stats[$i] = @{ lxMin = 0; lxMax = 0; lyMin = 0; lyMax = 0; rxMin = 0; rxMax = 0; btn = 0; n = 0 } }
    $g = $s.Gamepad; $t = $stats[$i]
    $t.lxMin = [math]::Min($t.lxMin, $g.sThumbLX); $t.lxMax = [math]::Max($t.lxMax, $g.sThumbLX)
    $t.lyMin = [math]::Min($t.lyMin, $g.sThumbLY); $t.lyMax = [math]::Max($t.lyMax, $g.sThumbLY)
    $t.rxMin = [math]::Min($t.rxMin, $g.sThumbRX); $t.rxMax = [math]::Max($t.rxMax, $g.sThumbRX)
    $t.btn = $t.btn -bor $g.wButtons; $t.n++
  }
  Start-Sleep -Milliseconds 50
}
if (-not $stats.Count) { Write-Host "No Xbox controllers found." -ForegroundColor Red; exit 1 }
$dpad = @{ 1 = "up"; 2 = "down"; 4 = "left"; 8 = "right" }
foreach ($i in $stats.Keys | Sort-Object) {
  $t = $stats[$i]
  $pads = ($dpad.Keys | Where-Object { $t.btn -band $_ } | ForEach-Object { $dpad[$_] }) -join ", "
  $moved = ($t.lxMax - $t.lxMin) -gt 20000
  Write-Host ("Controller {0}: left stick X {1}..{2}, Y {3}..{4}; right stick X {5}..{6}; d-pad: {7}" -f $i, $t.lxMin, $t.lxMax, $t.lyMin, $t.lyMax, $t.rxMin, $t.rxMax, ($(if ($pads) { $pads } else { "-" }))) `
    -ForegroundColor ($(if ($moved) { "Green" } else { "Gray" }))
  if ($moved) { Write-Host "  -> left stick swept both ways: the receiver is steering through this controller" -ForegroundColor Green }
}
