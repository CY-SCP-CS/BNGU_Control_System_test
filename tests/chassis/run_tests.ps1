param([string]$Compiler = 'C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
New-Item -ItemType Directory -Force -Path (Join-Path $PSScriptRoot 'build') | Out-Null
$includeDirs = @('Self_core', 'tests/chassis/stubs', 'tests/stubs', 'Self_core/Bsp', 'Self_core/App/sentry',
    'Self_core/App/sentry/chassis', 'Self_core/App/common/communication',
    'Self_core/Lib/Lib_Typedef', 'Self_core/Lib/Lib_math',
    'Self_core/Lib/Lib_filter', 'Self_core/Lib/Lib_pid',
    'Self_core/Drv/Drv_motor', 'Self_core/Drv/Drv_power_measure',
    'Self_core/Drv/Drv_referee', 'Self_core/Drv/Drv_super_cap')
$ccArgs = @('-DCURRENT_BOARD=0', '-DCURRENT_ROBOT=2', '-DSENTRY_HOST_NO_IMU=1', '-DSENTRY_CHASSIS_VOFA_DEBUG_ENABLE=0', '-std=c11', '-Wall', '-Werror', '-fcommon', '-mno-ms-bitfields')
foreach ($dir in $includeDirs) { $ccArgs += '-I' + $dir }
$sources = @('Self_core/Lib/Lib_math/lib_math.c',
    'Self_core/Lib/Lib_filter/lib_filter.c', 'Self_core/Lib/Lib_pid/lib_pid.c',
    'Self_core/Drv/Drv_motor/drv_motor.c', 'Self_core/Drv/Drv_power_measure/drv_power_measure.c',
    'Self_core/Drv/Drv_referee/drv_referee.c',
    'Self_core/Drv/Drv_super_cap/drv_super_cap.c', 'Self_core/Drv/Drv_super_cap/drv_super_cap_port.c')
$previousPath = $env:PATH
$env:PATH = (Split-Path -Parent $Compiler) + ';' + $env:PATH
Push-Location $repo
try {
    $cases = @(
        @{ Name = 'ramp'; Source = 'tests/chassis/test_chassis.c' },
        @{ Name = 'timeout'; Source = 'tests/chassis/test_can_timeout.c' }
    )
    foreach ($case in $cases) {
        foreach ($enabled in @(1, 0)) {
            $exe = 'tests/chassis/build/' + $case.Name + '-' + $enabled + '.exe'
            & $Compiler @ccArgs "-DSENTRY_CHASSIS_RAMP_ENABLE=$enabled" $case.Source @sources '-lm' '-o' $exe
            if ($LASTEXITCODE -ne 0) { throw 'Host compile failed.' }
            & $exe
            if ($LASTEXITCODE -ne 0) { throw 'Regression failed.' }
        }
    }
} finally {
    Pop-Location
    $env:PATH = $previousPath
}
