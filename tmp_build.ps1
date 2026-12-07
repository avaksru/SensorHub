[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$OutputEncoding = [System.Text.Encoding]::UTF8
$ErrorActionPreference = "Stop"
& 'C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1'
Set-Location 'C:\GitHub\AVAKS\HOMEd\SensorHub'
$env:IOT_SOLUTION_PATH = 'C:\GitHub\AVAKS\HOMEd\esp-iot-solution'
$Target = 'esp32c6'
$Defaults = 'sdkconfig.defaults;sdkconfig.c6_8mb_ota'
Remove-Item -Recurse -Force build -ErrorAction SilentlyContinue
Remove-Item -Force sdkconfig, sdkconfig.old -ErrorAction SilentlyContinue
idf.py "-DIDF_TARGET=$Target" -DSDKCONFIG_DEFAULTS="$Defaults" build
