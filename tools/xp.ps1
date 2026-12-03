# XPlus firmware tool: one place to set up, build and flash every sketch.
#   .\tools\xp.ps1 setup                  install the pinned libraries (firmware\.arduino)
#   .\tools\xp.ps1 build [sketch|all]     compile (default all)
#   .\tools\xp.ps1 upload <sketch> <COMx> compile and flash
#   .\tools\xp.ps1 ports                  list connected boards
#   .\tools\xp.ps1 monitor <COMx>         serial monitor (115200)
# Libraries live in firmware\.arduino, not the Arduino IDE's folder, so other
# projects' versions are never touched. The ESP32 core is shared with the IDE.
param([string]$Cmd = "build", [string]$Sketch = "all", [string]$Port = "")
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$fw = Join-Path $root "firmware"
$cli = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if (-not (Test-Path $cli)) { $cli = (Get-Command arduino-cli -ErrorAction SilentlyContinue).Source }
if (-not $cli) { throw "arduino-cli not found (install the Arduino IDE 2.x or arduino-cli)" }
$env:ARDUINO_DIRECTORIES_USER = Join-Path $fw ".arduino"
$env:ARDUINO_LIBRARY_ENABLE_UNSAFE_INSTALL = "true"

$CORE = "esp32:esp32@3.3.12"
# Pinned library versions. Change one only on purpose, then rebuild and retest everything.
$LIBS = @("M5Unified@0.3.1", "M5GFX@0.3.1", "M5Cardputer@1.1.1",
          "GFX Library for Arduino@1.7.0", "SensorLib@0.5.2", "XPowersLib@0.3.3", "VL53L1X@1.3.1")
$SKETCHES = @("CardputerDongle", "WatchSensor", "StickSensor")

function Setup {
  & $cli core install $CORE --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
  foreach ($l in $LIBS) { & $cli lib install --no-deps $l; if ($LASTEXITCODE) { throw "lib $l failed" } }
  & $cli lib list
}
function Build([string]$s) {
  $dir = Join-Path $fw $s
  if (-not (Test-Path "$dir\$s.ino")) { throw "no sketch $s" }
  Write-Host "== $s" -ForegroundColor Cyan
  & $cli compile --library (Join-Path $fw "lib\XPlusLink") --build-path (Join-Path $root "build\$s") --warnings default $dir
  if ($LASTEXITCODE) { throw "$s failed to build" }
}
function Upload([string]$s, [string]$port) {
  $ErrorActionPreference = "Continue"  # esptool writes progress to stderr; PowerShell 5.1 would stop on it
  & $cli upload -p $port --input-dir (Join-Path $root "build\$s") (Join-Path $fw $s) | Out-Host
  return ($LASTEXITCODE -eq 0)
}
switch ($Cmd) {
  "setup"   { Setup }
  "build"   { if ($Sketch -eq "all") { $SKETCHES | ForEach-Object { Build $_ } } else { Build $Sketch } }
  "upload"  { if (-not $Port) { throw "upload <sketch> <COMx>" }; Build $Sketch
              # Receivers don't restart into download mode when the port opens (that's off, for
              # reliability); ask them to. Harmless for other boards and for a board already there.
              $before = [System.IO.Ports.SerialPort]::GetPortNames()
              $asked = $false
              try { $p = New-Object System.IO.Ports.SerialPort $Port, 115200; $p.Open(); Start-Sleep -Milliseconds 200
                    $p.WriteLine("BOOTLOADER"); $asked = $true; Start-Sleep -Milliseconds 100; $p.Close() } catch {}
              # (it restarts at once, often before "@OK" can be read, so a sent command is enough)
              if ($asked) {
                $found = $null
                for ($i = 0; $i -lt 20 -and -not $found; $i++) {
                  Start-Sleep -Milliseconds 500
                  $now = [System.IO.Ports.SerialPort]::GetPortNames()
                  $found = $now | Where-Object { $before -notcontains $_ } | Select-Object -First 1
                  if (-not $found -and $i -ge 6 -and ($now -contains $Port)) { $found = $Port }
                }
                if ($found) { Write-Host "Download mode on $found" -ForegroundColor Yellow; $Port = $found }
              }
              if (-not (Upload $Sketch $Port)) {
                # A TinyUSB gamepad (the receivers) often ignores esptool's reset. Opening its port at
                # 1200 baud makes the ESP32 core restart into download mode, maybe as another COM port.
                Write-Host "Upload failed; trying the 1200-baud reset into download mode..." -ForegroundColor Yellow
                $before = [System.IO.Ports.SerialPort]::GetPortNames()
                try { $p = New-Object System.IO.Ports.SerialPort $Port, 1200; $p.Open(); Start-Sleep -Milliseconds 200; $p.Close() } catch {}
                $new = $null
                for ($i = 0; $i -lt 20 -and -not $new; $i++) {
                  Start-Sleep -Milliseconds 500
                  $now = [System.IO.Ports.SerialPort]::GetPortNames()
                  $new = $now | Where-Object { $before -notcontains $_ } | Select-Object -First 1
                  if (-not $new -and $i -ge 6 -and ($now -contains $Port)) { $new = $Port }
                }
                if (-not $new) { throw "no port came back: hold G0 (or BOOT) while plugging in, then upload again" }
                Write-Host "Download mode on $new" -ForegroundColor Yellow
                if (-not (Upload $Sketch $new)) { throw "upload failed: hold G0 (or BOOT) while plugging in, then upload again" }
              } }
  "ports"   { & $cli board list }
  "monitor" { & $cli monitor -p $Sketch -c baudrate=115200 }
  default   { throw "unknown command $Cmd" }
}
