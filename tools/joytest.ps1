# Checks an XPlus receiver plugged into this PC, end to end: it turns on the receiver's test
# sweep over serial, then reads the gamepad the way games do (Windows' joystick API, as joy.cpl).
#   .\tools\joytest.ps1 COM11
# Pass = the stick X moves both ways in stick mode, the d-pad (POV) shows left/right in d-pad
# mode, and the receiver is still there after the port has been opened and closed many times.
param([Parameter(Mandatory = $true)][string]$Port)
$ErrorActionPreference = "Stop"

Add-Type -TypeDefinition @"
using System; using System.Runtime.InteropServices;
public static class XJoy {
  [StructLayout(LayoutKind.Sequential)] public struct JOYINFOEX { public int dwSize, dwFlags, dwXpos, dwYpos, dwZpos, dwRpos, dwUpos, dwVpos, dwButtons, dwButtonNumber, dwPOV, dwReserved1, dwReserved2; }
  [DllImport("winmm.dll")] static extern int joyGetPosEx(int id, ref JOYINFOEX ji);
  public static int[] Read(int id) { var j = new JOYINFOEX(); j.dwSize = Marshal.SizeOf(j); j.dwFlags = 0xFF;
    int r = joyGetPosEx(id, ref j); return r != 0 ? null : new int[] { j.dwXpos, j.dwYpos, j.dwPOV, j.dwButtons }; }
}
"@

function Send([string]$cmd) {
  $p = New-Object System.IO.Ports.SerialPort $Port, 115200
  $p.DtrEnable = $true; $p.RtsEnable = $true   # the pattern that used to drop it into download mode
  $p.Open(); Start-Sleep -Milliseconds 150; $p.DiscardInBuffer()
  $p.WriteLine($cmd); Start-Sleep -Milliseconds 250
  $r = $p.ReadExisting(); $p.Close()
  return $r.Trim()
}
function Pad { 0..15 | Where-Object { [XJoy]::Read($_) } | Select-Object -First 1 }

$fails = 0
function Check([bool]$ok, [string]$what) { if ($ok) { Write-Host "PASS  $what" -ForegroundColor Green } else { Write-Host "FAIL  $what" -ForegroundColor Red; $script:fails++ } }

Send "PAUSE 1" | Out-Null  # a paired sensor would move the stick; the sweep works while paused
$info = Send "INFO"
Check ($info -match '"receiver"') "receiver answers INFO"
$origOut = if ($info -match '"output":(\d)') { $Matches[1] } else { "0" }  # put it back at the end
$id = Pad
Check ($null -ne $id) "Windows sees a joystick"
if ($null -eq $id) { exit 1 }
$c = [XJoy]::Read($id)
Check ([math]::Abs($c[0] - 32767) -lt 600 -and $c[2] -eq 65535) "centred at rest (x=$($c[0]), pov=$($c[2]))"

Send "OUT 0" | Out-Null
Send "TEST 1" | Out-Null
$xs = @(); 1..20 | ForEach-Object { Start-Sleep -Milliseconds 200; $r = [XJoy]::Read($id); if ($r) { $xs += $r[0] } }
Check ($xs.Count -eq 20) "joystick stayed connected during the sweep"
Check (($xs | Measure-Object -Minimum).Minimum -lt 8000) "stick reaches left (min x=$(($xs | Measure-Object -Minimum).Minimum))"
Check (($xs | Measure-Object -Maximum).Maximum -gt 57000) "stick reaches right (max x=$(($xs | Measure-Object -Maximum).Maximum))"

Send "OUT 1" | Out-Null
$povs = @(); 1..20 | ForEach-Object { Start-Sleep -Milliseconds 200; $r = [XJoy]::Read($id); if ($r) { $povs += $r[2] } }
Check ($povs -contains 27000) "d-pad left (POV 27000)"
Check ($povs -contains 9000) "d-pad right (POV 9000)"

# 4 directions: a circle sweep, then the d-pad must show up and down too
$origAxes = if ($info -match '"steerOnly":true') { "2" } else { "4" }
Send "AXES 4" | Out-Null
Send "OUT 0" | Out-Null
Send "TEST 2" | Out-Null
$ys = @(); 1..20 | ForEach-Object { Start-Sleep -Milliseconds 200; $r = [XJoy]::Read($id); if ($r) { $ys += $r[1] } }
Check ((($ys | Measure-Object -Minimum).Minimum -lt 8000) -and (($ys | Measure-Object -Maximum).Maximum -gt 57000)) "4 directions: stick reaches up and down"
Send "OUT 1" | Out-Null
$povs = @(); 1..20 | ForEach-Object { Start-Sleep -Milliseconds 200; $r = [XJoy]::Read($id); if ($r) { $povs += $r[2] } }
Check (($povs -contains 0) -and ($povs -contains 18000)) "4 directions: d-pad up and down"
Send "AXES $origAxes" | Out-Null

Send "TEST 0" | Out-Null
Send "OUT 0" | Out-Null
Start-Sleep -Milliseconds 400
$c = [XJoy]::Read($id)
Check ($null -ne $c -and [math]::Abs($c[0] - 32767) -lt 600) "centred again after the test"

Send "PAUSE 0" | Out-Null
Send "OUT $origOut" | Out-Null
$alive = 0; 1..5 | ForEach-Object { if ((Send "INFO") -match '"receiver"') { $alive++ } }
Check ($alive -eq 5) "still answering after opening and closing the port 5 more times"

if ($fails) { Write-Host "$fails check(s) failed" -ForegroundColor Red; exit 1 } else { Write-Host "All checks passed" -ForegroundColor Green }
