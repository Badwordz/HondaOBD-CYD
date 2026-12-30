# Builds the two CYD variants and the Hosyond ESP32-S3 version and copies the parts for the web installer to docs/firmware.
# Usage: powershell -ExecutionPolicy Bypass -File tools\build.ps1   (needs arduino-cli, or the Arduino IDE 2.x)
$root = Split-Path $PSScriptRoot -Parent
$cli = (Get-Command arduino-cli -ErrorAction SilentlyContinue).Source
if (-not $cli) { $cli = "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" }
$cfg = "$env:USERPROFILE\.arduinoIDE\arduino-cli.yaml"
$cfgArg = @(); if (Test-Path $cfg) { $cfgArg = @('--config-file', $cfg) }
# The CYD needs esp32 core 3.0.2 (newer cores leave too little memory). Keep it in a separate Arduino data folder and
# put the path of that arduino-cli.yaml in the environment variable CYD_CLI_CONFIG.
$cydArg = $cfgArg; if ($env:CYD_CLI_CONFIG) { $cydArg = @('--config-file', $env:CYD_CLI_CONFIG) }
$fw = "$root\docs\firmware"; New-Item -ItemType Directory -Force $fw | Out-Null
foreach ($v in @(@('ili9341', 2), @('st7789', 1))) {
  $n = $v[0]; $bp = "$env:TEMP\hondaobd_$n"
  # compiler.cpp.extra_flags holds the "-c" of the esp32 core, so it has to stay in there
  & $cli @cydArg compile --no-color --warnings all --fqbn 'esp32:esp32:esp32:PartitionScheme=huge_app' --build-property "compiler.cpp.extra_flags=-c -DTFT_PANEL=$($v[1])" --build-path $bp "$root\HondaOBD_CYD" *> "$bp.log"
  if ($LASTEXITCODE) { "$n FAILED, see $bp.log"; exit 1 }
  Copy-Item "$bp\HondaOBD_CYD.ino.bin" "$fw\hondaobd_$n.bin" -Force
  Copy-Item "$bp\HondaOBD_CYD.ino.bootloader.bin" "$fw\bootloader.bin" -Force
  Copy-Item "$bp\HondaOBD_CYD.ino.partitions.bin" "$fw\partitions.bin" -Force
  (Select-String "$bp.log" -Pattern 'Sketch uses|Global variables').Line
}
$bp = "$env:TEMP\hondaobd_hosyond"
& $cli @cfgArg compile --no-color --warnings all --fqbn 'esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB' --build-path $bp "$root\HondaOBD_CYD" *> "$bp.log"
if ($LASTEXITCODE) { "hosyond FAILED, see $bp.log"; exit 1 }
Copy-Item "$bp\HondaOBD_CYD.ino.bin" "$fw\hondaobd_hosyond_s3.bin" -Force
Copy-Item "$bp\HondaOBD_CYD.ino.bootloader.bin" "$fw\s3_bootloader.bin" -Force
Copy-Item "$bp\HondaOBD_CYD.ino.partitions.bin" "$fw\s3_partitions.bin" -Force
(Select-String "$bp.log" -Pattern 'Sketch uses|Global variables').Line
$core = Get-ChildItem "$env:LOCALAPPDATA\Arduino15\packages\esp32\hardware\esp32" -Directory | Sort-Object Name | Select-Object -Last 1
Copy-Item "$($core.FullName)\tools\partitions\boot_app0.bin" "$fw\boot_app0.bin" -Force
Get-ChildItem $fw -Filter *.bin | Sort-Object Name | ForEach-Object { (Get-FileHash $_.FullName -Algorithm SHA256).Hash.ToLower() + '  ' + $_.Name } | Set-Content "$fw\SHA256SUMS" -Encoding ascii

'BUILD OK'
