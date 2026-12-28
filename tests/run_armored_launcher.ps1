param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    $out = 'build/feeder-check'
    New-Item -ItemType Directory -Force -Path $out | Out-Null
    & $Compiler -std=c11 -Wall -Werror -Itests/stubs_launcher -ISelf_core `
        -ISelf_core/Lib/Lib_Typedef -ISelf_core/Lib/Lib_pid -ISelf_core/Lib/Lib_math `
        -ISelf_core/Lib/Lib_filter -ISelf_core/Drv/Drv_motor tests/test_armored_launcher.c `
        Self_core/App/Armored/gimbal/app_Armored_launcher.c Self_core/Lib/Lib_pid/lib_pid.c `
        Self_core/Lib/Lib_math/lib_math.c Self_core/Lib/Lib_filter/lib_filter.c `
        Self_core/Drv/Drv_motor/drv_motor.c -lm -o "$out/test_launcher.exe"
    if ($LASTEXITCODE) { throw 'Launcher test build failed' }
    & "$out/test_launcher.exe"
    if ($LASTEXITCODE) { throw 'Launcher test failed' }
} finally {
    Pop-Location
}
