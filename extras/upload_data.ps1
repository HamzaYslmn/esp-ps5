# Flash extras/data/ (sound.opus) to the ESP32's SPIFFS partition with the tools the ESP32 core ships.
# Partition = Huge APP scheme (spiffs at 0x310000, 0xE0000 bytes): compile the sketch with it too.
#   .\upload_data.ps1 COM3
param([string]$Port = 'COM3')
$tools    = "$env:LOCALAPPDATA\Arduino15\packages\esp32\tools"
$mkspiffs = (Get-ChildItem "$tools\mkspiffs\*\mkspiffs.exe" | Select-Object -Last 1).FullName
$esptool  = (Get-ChildItem "$tools\esptool_py\*\esptool.exe" | Select-Object -Last 1).FullName
$image    = Join-Path $env:TEMP 'esp-ps5-spiffs.bin'
& $mkspiffs -c "$PSScriptRoot\data" -b 4096 -p 256 -s 917504 $image
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& $esptool --chip esp32 --port $Port write-flash 0x310000 $image
Remove-Item $image
