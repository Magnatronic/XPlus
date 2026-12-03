# Checks an XPlus receiver's PC mouse mode end to end: switches it to mouse mode, runs its circle
# test and reads where Windows puts the pointer, then checks the click helpers with a made-up
# sensor (SIM): speeds, 4 only, click on release, hold to pause, clutch, freeze on click,
# double-click help and dwell. Clicks land only in a test window this script opens (it counts them).
# Then it puts the settings back to the defaults and switches the receiver back to the Xbox gamepad.
#   .\tools\mousetest.ps1 COM11
# The pointer moves by itself for about 30 seconds: leave the mouse alone.
param([Parameter(Mandatory = $true)][string]$Port)
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing

$sp = $null
function Open {
  $script:sp = New-Object System.IO.Ports.SerialPort $Port, 115200
  $sp.DtrEnable = $true; $sp.ReadTimeout = 1500; $sp.NewLine = "`n"
  for ($i = 0; $i -lt 20; $i++) { try { $sp.Open(); break } catch { Start-Sleep -Milliseconds 500 } }
  Start-Sleep -Milliseconds 200; if ($sp.IsOpen) { $sp.DiscardInBuffer() }
  return $sp.IsOpen
}
function Close { if ($sp -and $sp.IsOpen) { try { $sp.Close() } catch {} } }
function Send([string]$cmd) {  # one line back (the @ answer)
  $sp.DiscardInBuffer(); $sp.WriteLine($cmd)
  $t = [DateTime]::Now.AddMilliseconds(1500)
  while ([DateTime]::Now -lt $t) { try { $l = $sp.ReadLine(); if ($l.StartsWith("@")) { return $l.Trim() } } catch { break } }
  return ""
}
function Info { $l = Send "INFO"; if ($l -match '^@INFO (.*)$') { return $Matches[1] | ConvertFrom-Json }; return $null }
function WaitPort { for ($i = 0; $i -lt 30; $i++) { if ([System.IO.Ports.SerialPort]::GetPortNames() -contains $Port) { Start-Sleep 2; return $true }; Start-Sleep -Milliseconds 500 }; return $false }
function Pump([int]$ms) { $t = [DateTime]::Now.AddMilliseconds($ms); while ([DateTime]::Now -lt $t) { [System.Windows.Forms.Application]::DoEvents(); Start-Sleep -Milliseconds 10 } }
function Pos { return [System.Windows.Forms.Cursor]::Position }

$fails = 0
function Check([bool]$ok, [string]$what) { if ($ok) { Write-Host "PASS  $what" -ForegroundColor Green } else { Write-Host "FAIL  $what" -ForegroundColor Red; $script:fails++ } }

# ---- switch to mouse mode ----
if (-not (Open)) { Write-Host "Can't open $Port" -ForegroundColor Red; exit 1 }
Send "MODE mouse" | Out-Null
Close; Start-Sleep 3
Check (WaitPort) "receiver came back after switching"
Open | Out-Null
$i = Info
Check ($i.mode -eq "mouse") "receiver reports PC mouse mode (fw $($i.fw))"
# the defaults, so each check starts the same
$defaults = @{ follow = 0; sx = 3; sy = 3; four = 0; dwellt = 0; area = 1; hold = 2; clutch = 2; freeze = 2; dbl = 0; inv = 0 }
function Defaults { foreach ($k in $defaults.Keys) { Send "SET $k $($defaults[$k])" | Out-Null } }
Defaults
# The made-up sensor stands in for any real one for the whole test (a paired sensor lying on the desk
# can be pushing the pointer), until "SIM" alone at the end.
Send "SIM 0 0 0 600000" | Out-Null
$scr = [System.Windows.Forms.Screen]::PrimaryScreen.WorkingArea
[System.Windows.Forms.Cursor]::Position = New-Object System.Drawing.Point(($scr.X + $scr.Width / 2), ($scr.Y + $scr.Height / 2))

# ---- the circle test (no sensor needed) ----
Send "PAUSE 1" | Out-Null
Send "TEST 1" | Out-Null
$xs = @(); $ys = @()
1..10 | ForEach-Object { Start-Sleep -Milliseconds 200; $c = Pos; $xs += $c.X; $ys += $c.Y }
Send "TEST 0" | Out-Null
$dx = ($xs | Measure-Object -Maximum).Maximum - ($xs | Measure-Object -Minimum).Minimum
$dy = ($ys | Measure-Object -Maximum).Maximum - ($ys | Measure-Object -Minimum).Minimum
Check ($dx -gt 40 -and $dy -gt 40) "circle test: Windows pointer moved both ways (x range $dx px, y range $dy px)"
Start-Sleep -Milliseconds 300
$a = Pos; Start-Sleep -Milliseconds 500; $b = Pos
Check ($a -eq $b) "pointer still after the test"
Send "PAUSE 0" | Out-Null

# ---- a window to click in ----
$form = New-Object System.Windows.Forms.Form
$form.Text = "XPlus mouse test - leave the mouse alone"; $form.TopMost = $true
$form.StartPosition = "CenterScreen"; $form.Size = New-Object System.Drawing.Size(700, 460)
$script:downs = 0; $script:ups = 0; $script:rights = 0
$form.Add_MouseDown({ param($s, $e) if ($e.Button -eq "Left") { $script:downs++ } else { $script:rights++ } })
$form.Add_MouseUp({ param($s, $e) if ($e.Button -eq "Left") { $script:ups++ } })
$form.Show(); $form.Activate(); Pump 400
$centre = $form.PointToScreen((New-Object System.Drawing.Point(($form.ClientSize.Width / 2 - 150), ($form.ClientSize.Height / 2))))
function Home { [System.Windows.Forms.Cursor]::Position = $centre; Pump 150 }
function HomeAt([int]$x, [int]$y) { [System.Windows.Forms.Cursor]::Position = New-Object System.Drawing.Point(($scr.X + $x), ($scr.Y + $y)); Pump 150 }
# the made-up sensor does this for ms (and goes on doing it until the next), pumping the window meanwhile
function Sim([int]$x, [int]$y, [int]$btn, [int]$ms) { $sp.WriteLine("SIM $x $y $btn 600000"); Pump $ms }
function Release { Sim 0 0 0 150 }
function Moved($from) { $p = Pos; return [Math]::Sqrt([Math]::Pow($p.X - $from.X, 2) + [Math]::Pow($p.Y - $from.Y, 2)) }

# speeds: left/right and up/down the same at the same setting; up/down follows its own setting
HomeAt 50 50; $p0 = Pos; Sim 127 0 0 250; Release; $mx = (Pos).X - $p0.X
HomeAt 50 50; $p0 = Pos; Sim 0 127 0 250; Release; $my = (Pos).Y - $p0.Y
Check ($mx -gt 100 -and [Math]::Abs($mx - $my) -lt 0.2 * $mx) "joystick: left/right $mx px and up/down $my px alike at 100%"
Send "SET sy 6" | Out-Null
HomeAt 50 50; $p0 = Pos; Sim 0 127 0 250; Release; $my2 = (Pos).Y - $p0.Y
Check ($my2 -gt 1.6 * $my) "up/down speed 200%: $my2 px (was $my)"
Send "SET sy 3" | Out-Null

# 4 only
Send "SET four 1" | Out-Null
HomeAt 50 50; $p0 = Pos; Sim 100 60 0 250; Release; $p1 = Pos
Check ([Math]::Abs($p1.Y - $p0.Y) -le 2 -and ($p1.X - $p0.X) -gt 50) "4 only: straight moves only (x $($p1.X - $p0.X), y $($p1.Y - $p0.Y))"
Send "SET four 0" | Out-Null

# a short press clicks when let go (Hold to pause on), and the pointer keeps still meanwhile
Home; $script:downs = 0; $script:ups = 0; $p0 = Pos
Sim 0 0 1 250; $downsHeld = $script:downs
Release; Pump 300
Check ($downsHeld -eq 0 -and $script:downs -eq 1 -and $script:ups -eq 1) "short press: one click, on letting go (held: $downsHeld, then $($script:downs) down / $($script:ups) up)"

# freeze on click: still for 0.3 s after letting go
Home; Sim 0 0 1 150; $p0 = Pos; Sim 127 0 0 200; $m = Moved $p0; Release
Check ($m -le 2) "freeze on click: still just after a click (moved $([int]$m) px)"

# hold to pause, then hold again to go
Home; $script:downs = 0
Sim 0 0 1 2400; Release; $i = Info
Check ($i.holdPaused -eq $true -and $script:downs -eq 0) "hold 2 s: pointer paused, no click"
Pump 400; $p0 = Pos; Sim 127 0 0 300; $m = Moved $p0; Release
Sim 0 0 1 150; Release; Pump 300
Check ($m -le 2 -and $script:downs -eq 0) "paused: no movement, a short press doesn't click"
Sim 0 0 1 2400; Release; $i = Info
Check ($i.holdPaused -eq $false -and $script:downs -eq 0) "hold 2 s again: going, no click"

# clutch: moving while holding = no click
Home; Pump 400; $script:downs = 0; $p0 = Pos
Sim 0 0 1 150; Sim 90 0 1 200; $c = (Info).clutching; Release; Pump 300
Check ($c -eq $true -and $script:downs -eq 0 -and (Moved $p0) -le 2) "clutch: held and moved = no click, the pointer kept still (clutch $c, clicks $($script:downs), moved $([int](Moved $p0)) px)"

# Hold to pause off: the button is held while the sensor's is (drag); freeze still stops the jog
Send "SET hold 0" | Out-Null
Home; Pump 400; $script:downs = 0; $script:ups = 0; $p0 = Pos
Sim 127 0 1 200; $m = Moved $p0; $d = $script:downs
Release; Pump 200
Check ($d -eq 1 -and $m -le 2 -and $script:ups -eq 1) "hold off: button down at once, up on letting go; freeze kept it still ($([int]$m) px)"
Send "SET freeze 0" | Out-Null
Home; Pump 200; $p0 = Pos; Sim 127 0 1 250; $m = Moved $p0; Release; Pump 200
Check ($m -gt 40) "freeze off: moves straight away while held ($([int]$m) px)"
Send "SET hold 2" | Out-Null; Send "SET freeze 2" | Out-Null

# double-click help: still for 1 s after a click, but not after the second
Send "SET dbl 2" | Out-Null
Home; Pump 1500; Sim 0 0 1 150; Release; Pump 400; $p0 = Pos; Sim 127 0 0 200; $m1 = Moved $p0; Release
Check ($m1 -le 2) "double-click help: still 1 s after a click ($([int]$m1) px)"
Send "SET dbl 0" | Out-Null

# dwell: stop for 0.8 s = one click; staying put doesn't click again
Send "SET dwellt 1" | Out-Null
Home; Pump 1200; $script:downs = 0; $c0 = (Info).dwellClicks
Sim 127 0 0 120; Sim 0 0 0 1300; $c1 = (Info).dwellClicks; $d1 = $script:downs
Sim 0 0 0 1500; $c2 = (Info).dwellClicks
Check (($c1 - $c0) -eq 1 -and $d1 -eq 1 -and $c2 -eq $c1) "dwell 0.8 s: one click after stopping, none more while still (dwell clicks $($c1 - $c0) then $($c2 - $c1), window clicks $d1)"

$form.Close()
Send "SIM" | Out-Null
Defaults
Close
if (Open) { Send "MODE gamepad" | Out-Null; Close }
Start-Sleep 3
Check (WaitPort) "back to the Xbox gamepad"
if (Open) { Check ((Info).mode -eq "gamepad") "receiver reports gamepad mode"; Close }
if ($fails) { Write-Host "$fails check(s) failed" -ForegroundColor Red; exit 1 } else { Write-Host "All checks passed" -ForegroundColor Green }
