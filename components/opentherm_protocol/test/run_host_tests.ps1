param(
    [string]$Toolchain = 'C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin'
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$work = Join-Path $root '.opentherm-host-tests'
if (Test-Path $work) { throw "Scratch path already exists: $work" }
$oldTemp = $env:TEMP
$oldTmp = $env:TMP
New-Item -ItemType Directory $work | Out-Null
$env:TEMP = $work
$env:TMP = $work
Push-Location $root
try {
    $gcc = Join-Path $Toolchain 'riscv32-esp-elf-gcc.exe'
    $gxx = Join-Path $Toolchain 'riscv32-esp-elf-g++.exe'
    $objcopy = Join-Path $Toolchain 'riscv32-esp-elf-objcopy.exe'
    $nm = Join-Path $Toolchain 'riscv32-esp-elf-nm.exe'
    $log = Join-Path $work 'compiler.log'
    foreach ($tool in @($gcc, $gxx, $objcopy, $nm)) {
        if (!(Test-Path $tool)) { throw "Missing tool: $tool" }
    }
    if (!(Get-Command node -ErrorAction SilentlyContinue)) { throw 'Node.js is required' }

    @'
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_FOUND 0x105
'@ | Set-Content (Join-Path $work 'esp_err.h') -Encoding Ascii
    '#define ESP_ERR_NVS_NOT_FOUND 0x1102' | Set-Content (Join-Path $work 'nvs.h') -Encoding Ascii
    '#define ESP_LOGW(...) ((void)0)', '#define ESP_LOGI(...) ((void)0)' |
        Set-Content (Join-Path $work 'esp_log.h') -Encoding Ascii
    @'
#pragma once
namespace std {
class mutex { public: void lock() {} void unlock() {} };
template<class T> class lock_guard {
    T &m;
public:
    explicit lock_guard(T &x):m(x) { m.lock(); }
    ~lock_guard() { m.unlock(); }
};
}
'@ | Set-Content (Join-Path $work 'mutex') -Encoding Ascii
    @'
#include <stddef.h>
void *memset(void *p, int v, size_t n) {
    unsigned char *s = p;
    while (n--) *s++ = (unsigned char)v;
    return p;
}
'@ | Set-Content (Join-Path $work 'memset.c') -Encoding Ascii
    @'
#include <stddef.h>
static unsigned char heap[1048576];
static size_t used;
void *_sbrk(ptrdiff_t n) {
    if (n < 0 || used + (size_t)n > sizeof(heap)) return (void *)-1;
    void *p = heap + used;
    used += (size_t)n;
    return p;
}
int _write(int fd, const void *buf, int n) { (void)fd; (void)buf; return n; }
void __libc_init_array(void);
int main(void);
int test_start(void) { __libc_init_array(); return main(); }
'@ | Set-Content (Join-Path $work 'syscalls.c') -Encoding Ascii

    function Compile([string]$tool, [string[]]$arguments) {
        $ErrorActionPreference = 'Continue'
        & $tool @arguments *> $log
        $code = $LASTEXITCODE
        $ErrorActionPreference = 'Stop'
        if ($code -ne 0) { Get-Content $log | Write-Host; throw "Compiler failed ($code)" }
    }
    function Run-Test([string]$name, [string]$entry) {
        $elf = Join-Path $work "$name.elf"
        $bin = Join-Path $work "$name.bin"
        & $objcopy -O binary $elf $bin
        if ($LASTEXITCODE -ne 0) { throw "objcopy failed: $name" }
        $symbols = & $nm $elf
        if ($LASTEXITCODE -ne 0) { throw "nm failed: $name" }
        $entryLine = $symbols | Where-Object { $_ -match "\s$entry$" } | Select-Object -First 1
        $gpLine = $symbols | Where-Object { $_ -match '\s__global_pointer\$$' } | Select-Object -First 1
        if (!$entryLine -or !$gpLine) { throw "Missing test symbols: $name" }
        $address = ($entryLine -split '\s+')[0]
        $gp = ($gpLine -split '\s+')[0]
        Write-Host "${name}:"
        & node (Join-Path $PSScriptRoot 'rv32_test_runner.js') $bin $address $gp
        if ($LASTEXITCODE -ne 0) { throw "Test failed: $name ($LASTEXITCODE)" }
    }

    $arch = @('-march=rv32i_zicsr_zifencei', '-mabi=ilp32')
    $protocol = Join-Path $work 'protocol.elf'
    Compile $gcc ($arch + @('-O1', '-ffreestanding', '-fno-builtin', '-nostdlib',
        '-Wl,-Ttext=0x10000', '-Wl,--entry=test_protocol', '-Wl,--no-relax',
        '-Icomponents\opentherm_protocol\include',
        'components\opentherm_protocol\opentherm_protocol.c',
        'components\opentherm_protocol\opentherm_scheduler.c',
        'components\opentherm_protocol\test\test_protocol.c',
        (Join-Path $work 'memset.c'), '-lgcc', '-o', $protocol))
    Run-Test 'protocol' 'test_protocol'

    $cjson = Join-Path $work 'cjson.o'
    $syscalls = Join-Path $work 'syscalls.o'
    Compile $gcc ($arch + @('-Os', '-ffunction-sections', '-fdata-sections', "-I$work",
        '-Imanaged_components\espressif__cjson\cJSON', '-c',
        'managed_components\espressif__cjson\cJSON\cJSON.c', '-o', $cjson))
    Compile $gcc ($arch + @('-Os', '-c', (Join-Path $work 'syscalls.c'), '-o', $syscalls))
    $common = $arch + @('-Os', '-ffunction-sections', '-fdata-sections', '-fno-exceptions',
        '-nostartfiles', '--specs=nosys.specs', '-Wl,-Ttext=0x10000',
        '-Wl,--entry=test_start', '-Wl,--no-relax', '-Wl,--gc-sections', "-I$work",
        '-Icomponents\app_config\include', '-Icomponents\storage_nvs\include',
        '-Imanaged_components\espressif__cjson\cJSON')
    Compile $gxx ($common + @('-Icomponents\adapter_opentherm\include',
        'components\adapter_opentherm\opentherm_state.cpp',
        'components\adapter_opentherm\test\test_opentherm_state.cpp',
        $cjson, $syscalls, '-o', (Join-Path $work 'state.elf')))
    Run-Test 'state' 'test_start'
    Compile $gxx ($common + @('-DOT_TEST_MOCK_STORAGE', '-Icomponents\storage_littlefs\include',
        'components\app_config\config_store.cpp',
        'components\app_config\test\test_opentherm_config.cpp',
        $cjson, $syscalls, '-o', (Join-Path $work 'config.elf')))
    Run-Test 'config' 'test_start'
}
finally {
    Pop-Location
    $env:TEMP = $oldTemp
    $env:TMP = $oldTmp
    Remove-Item -Recurse -Force $work
}
