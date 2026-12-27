param(
    [string]$Compiler = 'gcc',
    [ValidateSet('-O0', '-O2', '-Os')] [string]$Optimization = '-O2'
)

$ErrorActionPreference = 'Stop'
$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$Compiler = (Get-Command $Compiler -CommandType Application | Select-Object -First 1).Source
$previousPath = $env:PATH
$env:PATH = (Split-Path -Parent $Compiler) + [IO.Path]::PathSeparator + $env:PATH
$includes = @(
    'tests/input/stubs', 'Self_core', 'Self_core/Bsp',
    'Self_core/Lib/Lib_Typedef', 'Self_core/Lib/Lib_math', 'Self_core/Lib/Lib_filter', 'Self_core/Lib/Lib_pid',
    'Self_core/Drv/Drv_dbus', 'Self_core/Drv/Drv_imu', 'Self_core/Drv/Drv_mag', 'Self_core/Drv/Drv_motor',
    'Self_core/Drv/Drv_vofa', 'Self_core/App/common/communication', 'Self_core/App/sentry', 'Self_core/App/sentry/gimbal'
)
$flags = @('-std=c11', '-Wall', '-Wextra', '-Werror', $Optimization)
# Use single-precision operations like the MCU at exact deadzone boundaries, even on 32-bit MinGW.
if ((& $Compiler -dumpmachine) -match '^(mingw32$|i[3-6]86-)') {
    $flags += @('-msse2', '-mfpmath=sse')
}
foreach ($dir in $includes) { $flags += '-I' + $dir }
$dbus = @('Self_core/Drv/Drv_dbus/drv_dbus.c', 'Self_core/Drv/Drv_dbus/drv_dbus_port.c')
$inputSources = $dbus + @('Self_core/App/common/input/app_input.c')
$math = 'Self_core/Lib/Lib_math/lib_math.c'
$motor = @($math, 'Self_core/Drv/Drv_motor/drv_motor.c', 'Self_core/Lib/Lib_filter/lib_filter.c',
           'Self_core/Lib/Lib_pid/lib_pid.c')

function Invoke-InputTest {
    param([string]$Name, [string[]]$Sources, [string[]]$Options = @())
    $exe = "build/input/$Name.exe"
    & $Compiler @flags @Options @Sources '-lm' '-o' $exe
    if ($LASTEXITCODE -ne 0) { throw "Host compilation failed for $Name" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Regression failed for $Name" }
}

function Get-RemoteProfileFlag([string]$Header) {
    $flag = '-DBNGU_REMOTE_PROFILE_HEADER="' + $Header + '"'
    # Windows PowerShell and legacy argument passing strip unescaped double quotes.
    if (!(Get-Variable PSNativeCommandArgumentPassing -ErrorAction SilentlyContinue) -or
        $PSNativeCommandArgumentPassing -eq 'Legacy') {
        $flag = $flag.Replace('"', '\"')
    }
    return $flag
}

Push-Location $repo
try {
    New-Item -ItemType Directory -Force -Path 'build/input' | Out-Null
    Invoke-InputTest 'dbus' ($dbus + 'tests/input/test_dbus.c')
    Invoke-InputTest 'dbus-short-timeout' ($dbus + 'tests/input/test_dbus.c') @('-DDRV_DBUS_TIMEOUT_MS=17U')
    foreach ($target in @('2,1', '2,0', '0,1', '0,0', '3,0')) {
        $robot, $board = $target.Split(',')
        Invoke-InputTest "map-$robot-$board" ($inputSources + 'tests/input/test_remote.c') @(
            "-DCURRENT_ROBOT=$robot", "-DCURRENT_BOARD=$board")
    }
    Invoke-InputTest 'armored-wheel' ($inputSources + 'tests/input/test_remote.c') @(
        '-DCURRENT_ROBOT=0', '-DCURRENT_BOARD=1', '-DTEST_ARMORED_WHEEL',
        (Get-RemoteProfileFlag 'armored/armored_remote_wheel.h'))

    $chassis = @('tests/input/test_chassis_input.c', 'tests/input/chassis_stubs/chassis_io.c',
        'Self_core/App/Navigation/navigation_ctrl.c', 'Self_core/App/Armored/chassis/app_Armored_ctrl.c',
        'Self_core/App/Armored/chassis/app_Armored_keymap.c', $math)
    foreach ($mode in @('default', '0', '2', '3', '4')) {
        $options = @()
        if ($mode -ne 'default') { $options += "-DARMORED_TEMP_WHEEL_SOURCE=$mode" }
        Invoke-InputTest "chassis-$mode" $chassis $options
    }

    # Existing motor register tables and PID library trigger these warnings under -Wextra.
    $motorOptions = @('-Wno-missing-field-initializers', '-Wno-sign-compare')
    Invoke-InputTest 'armored-gimbal' ($motor + @('tests/input/test_armored_gimbal.c',
        'Self_core/App/Armored/gimbal/app_Armored_extension_ctrl.c',
        'Self_core/App/Armored/gimbal/app_Armored_gimbal.c')) $motorOptions
    $sentry = $motor + $inputSources + @('tests/input/test_sentry_input.c',
        'Self_core/App/common/communication/app_gimbal_comm.c', 'Self_core/App/common/system/app_control.c',
        'Self_core/App/sentry/gimbal/app_sentry_gimbal.c', 'Self_core/App/sentry/gimbal/app_sentry_yaw_eso.c')
    $sentryOptions = $motorOptions + @('-DCURRENT_ROBOT=2', '-DCURRENT_BOARD=1', '-ISelf_core/App/sentry/chassis',
        '-ISelf_core/Drv/Drv_buzzer', '-ISelf_core/Drv/Drv_referee', '-ISelf_core/Drv/Drv_power_measure',
        '-ISelf_core/Drv/Drv_super_cap')
    Invoke-InputTest 'sentry-gimbal' $sentry $sentryOptions
    $profile = Get-RemoteProfileFlag 'sentry/sentry_remote_no_wheel.h'
    Invoke-InputTest 'sentry-no-wheel' $sentry ($sentryOptions + @('-DTEST_NO_WHEEL', $profile))
} finally {
    Pop-Location
    $env:PATH = $previousPath
}
