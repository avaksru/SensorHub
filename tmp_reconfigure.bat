@echo off
chcp 65001 >nul
set "IDF_PATH=C:\esp\v6.1\esp-idf"
set "IDF_TOOLS_PATH=C:\Espressif\tools"
set "IDF_PYTHON_ENV_PATH=C:\Espressif\tools\python\v6.1\venv"
set "IOT_SOLUTION_PATH=C:\GitHub\AVAKS\HOMEd\esp-iot-solution"
set "ESP_IDF_VERSION=6.1"
set "PYTHONUTF8=1"
set "IDF_CCACHE_ENABLE=1"
set "PATH=C:\Espressif\tools\ccache\4.12.1\ccache-4.12.1-windows-x86_64;C:\Espressif\tools\cmake\4.0.3\bin;C:\Espressif\tools\ninja\1.12.1\;C:\Espressif\tools\python\v6.1\venv\Scripts;C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin;C:\Espressif\tools\esp32ulp-elf\2.38_20240113\esp32ulp-elf\bin;%PATH%"
cd /d "C:\GitHub\AVAKS\HOMEd\SensorHub"
if exist build rmdir /s /q build
if exist sdkconfig del /f sdkconfig
if exist sdkconfig.old del /f sdkconfig.old
python "C:\esp\v6.1\esp-idf\tools\idf.py" -DIDF_TARGET=esp32c6 -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.c6_8mb_ota" reconfigure >reconfigure.log 2>&1
echo EXIT:%ERRORLEVEL% >>reconfigure.log
