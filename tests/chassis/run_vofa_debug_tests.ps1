# TEMP_CHASSIS_VOFA: remove after diagnosis.
param([string]$Compiler = 'C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
New-Item -ItemType Directory -Force -Path (Join-Path $PSScriptRoot 'build') | Out-Null
$gimbal = [IO.File]::ReadAllText((Join-Path $repo 'Self_core/App/sentry/gimbal/app_sentry_gimbal.c'))
$start = $gimbal.IndexOf('void app_sentry_gimbal_velocity_to_chassis(')
$end = $gimbal.IndexOf('static void gimbal_send_chassis_cmd(void)', $start)
if ($start -lt 0 -or $end -lt 0) { throw 'Cannot locate gimbal transform.' }
[IO.File]::WriteAllText((Join-Path $PSScriptRoot 'build/gimbal_transform_under_test.h'), $gimbal.Substring($start, $end-$start))
$includeDirs = @('Self_core', 'Self_core/App/sentry/gimbal', 'Self_core/Drv/Drv_imu', 'Self_core/Drv/Drv_dbus', 'Self_core/Drv/Drv_vofa', 'tests/chassis/stubs', 'tests/stubs', 'Self_core/Bsp', 'Self_core/App/sentry',
    'Self_core/App/sentry/chassis', 'Self_core/App/common/communication',
    'Self_core/Lib/Lib_Typedef', 'Self_core/Lib/Lib_math',
    'Self_core/Lib/Lib_filter', 'Self_core/Lib/Lib_pid',
    'Self_core/Drv/Drv_motor', 'Self_core/Drv/Drv_power_measure',
    'Self_core/Drv/Drv_referee', 'Self_core/Drv/Drv_super_cap')
$ccArgs = @('-DCURRENT_BOARD=0', '-DCURRENT_ROBOT=2', '-DSENTRY_CHASSIS_VOFA_DEBUG_ENABLE=1', '-std=c11', '-Wall', '-Werror', '-fcommon', '-mno-ms-bitfields')
foreach ($dir in $includeDirs) { $ccArgs += '-I' + $dir }
$sources = @('tests/chassis/test_chassis_vofa_debug.c', 'Self_core/Drv/Drv_vofa/drv_vofa.c', 'Self_core/Lib/Lib_math/lib_math.c',
    'Self_core/Lib/Lib_filter/lib_filter.c', 'Self_core/Lib/Lib_pid/lib_pid.c',
    'Self_core/Drv/Drv_motor/drv_motor.c', 'Self_core/Drv/Drv_power_measure/drv_power_measure.c',
    'Self_core/Drv/Drv_referee/drv_referee.c',
    'Self_core/Drv/Drv_super_cap/drv_super_cap.c', 'Self_core/Drv/Drv_super_cap/drv_super_cap_port.c')
$previousPath = $env:PATH
$env:PATH = (Split-Path -Parent $Compiler) + ';' + $env:PATH
Push-Location $repo
try {
    foreach ($enabled in @(1, 0)) {
        $exe = 'tests/chassis/build/vofa-debug-ramp-' + $enabled + '.exe'
        & $Compiler @ccArgs "-DSENTRY_CHASSIS_RAMP_ENABLE=$enabled" @sources '-lm' '-o' $exe
        if ($LASTEXITCODE -ne 0) { throw 'Host compile failed.' }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw 'Regression failed.' }
    }
} finally {
    Pop-Location
    $env:PATH = $previousPath
}
