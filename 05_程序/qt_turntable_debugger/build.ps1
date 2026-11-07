param(
    [string]$QtBin = 'D:\Qt\Qt5.9.9\5.9.9\mingw53_32\bin',
    [string]$MingwBin = 'D:\Qt\Qt5.9.9\Tools\mingw530_32\bin',
    [string]$PackageDir = 'Release',
    [string]$PackageExeName = 'TurntableDebugger.exe',
    [switch]$RunTests,
    [switch]$Package,
    [switch]$SkipFirmware
)
$ErrorActionPreference = 'Stop'
$projectRoot = $PSScriptRoot
$env:Path = "$QtBin;$MingwBin;" + $env:Path
function Build-Project([string]$folder,[string]$pro,[string[]]$extra = @()) {
    $buildPath = Join-Path $projectRoot $folder
    New-Item -ItemType Directory -Path $buildPath -Force | Out-Null
    Push-Location $buildPath
    try {
        & (Join-Path $QtBin 'qmake.exe') $pro 'CONFIG+=release' 'CONFIG-=debug' @extra
        if ($LASTEXITCODE -ne 0) { throw "qmake failed: $pro" }
        & (Join-Path $MingwBin 'mingw32-make.exe') '-j4'
        if ($LASTEXITCODE -ne 0) { throw "make failed: $pro" }
    } finally { Pop-Location }
}
Build-Project 'build-qmake' '../TurntableDebugger.pro'
if ($RunTests) {
    Build-Project 'build-tests' '../tests/protocol_tests.pro'
    Build-Project 'build-gui-tests' '../tests/gui_tests.pro'
    $fwPath = (Resolve-Path (Join-Path $projectRoot '../转台程序20261028/H743_baseApp/Core/App')).Path
    $fwBuild = Join-Path $projectRoot 'build-firmware-tests'
    New-Item -ItemType Directory -Path $fwBuild -Force | Out-Null
    $link = Join-Path $fwBuild 'firmware-source'
    # Qt5.9 qmake在中文文件名的跨工程路径上有编码限制；junction不复制、不修改源码。
    if (!(Test-Path -LiteralPath $link)) { New-Item -ItemType Junction -Path $link -Target $fwPath | Out-Null }
    Build-Project 'build-firmware-tests' '../tests/firmware_tests.pro' @('FIRMWARE=../build-firmware-tests/firmware-source')
    Build-Project 'build-pid-store-tests' '../tests/pid_store_tests.pro' @('FIRMWARE=../build-firmware-tests/firmware-source')
    Build-Project 'build-motion-tests' '../tests/motion_defaults_tests.pro' @('FIRMWARE=../build-firmware-tests/firmware-source')
    Build-Project 'build-fpga-tests' '../tests/fpga_safety_tests.pro' @('FIRMWARE=../build-firmware-tests/firmware-source')
    $corePath = (Resolve-Path (Join-Path $fwPath '..')).Path
    $transportBuild = Join-Path $projectRoot 'build-transport-tests'
    New-Item -ItemType Directory -Path $transportBuild -Force | Out-Null
    $coreLink = Join-Path $transportBuild 'firmware-core'
    if (!(Test-Path -LiteralPath $coreLink)) { New-Item -ItemType Junction -Path $coreLink -Target $corePath | Out-Null }
    Build-Project 'build-transport-tests' '../tests/transport_tests.pro' @('FIRMWARE_CORE=../build-transport-tests/firmware-core')
    $env:QT_QPA_PLATFORM = 'windows'
    foreach ($test in @('build-tests/release/protocol_tests.exe','build-gui-tests/release/gui_tests.exe','build-firmware-tests/release/firmware_tests.exe','build-motion-tests/release/motion_defaults_tests.exe','build-fpga-tests/release/fpga_safety_tests.exe','build-transport-tests/release/transport_tests.exe','build-pid-store-tests/release/pid_store_tests.exe')) {
        & (Join-Path $projectRoot $test) '-txt'
        if ($LASTEXITCODE -ne 0) { throw "Tests failed: $test" }
    }
}
if ($Package) {
    $releaseRoot = [IO.Path]::GetFullPath((Join-Path $projectRoot 'Release'))
    $dist = [IO.Path]::GetFullPath((Join-Path $projectRoot $PackageDir))
    $releasePrefix = $releaseRoot + [IO.Path]::DirectorySeparatorChar
    if (!$dist.Equals($releaseRoot, [StringComparison]::OrdinalIgnoreCase) -and
        !$dist.StartsWith($releasePrefix, [StringComparison]::OrdinalIgnoreCase)) {
        throw 'PackageDir must be Release or a subdirectory of Release.'
    }
    New-Item -ItemType Directory -Path $dist -Force | Out-Null
    if ($SkipFirmware -and (Test-Path -LiteralPath (Join-Path $dist 'firmware'))) { throw 'UI-only target already contains firmware; choose a new package directory.' }
    $exe = Join-Path $dist $PackageExeName
    Copy-Item -LiteralPath (Join-Path $projectRoot 'build-qmake/release/TurntableDebugger.exe') -Destination $exe
    # 使用qt.conf指定本地插件，不修改可能被旧窗口占用的Qt5Core.dll。
    & (Join-Path $QtBin 'windeployqt.exe') '--release' '--no-translations' '--compiler-runtime' '--no-patchqt' $exe
    if ($LASTEXITCODE -ne 0) { throw 'windeployqt failed' }
    Copy-Item -LiteralPath (Join-Path $projectRoot 'qt.conf') -Destination (Join-Path $dist 'qt.conf')
    $taskGuide = if ($SkipFirmware) { '20261103_调试界面使用说明.md' } else { 'README.md' }
    Copy-Item -LiteralPath (Join-Path $projectRoot $taskGuide) -Destination (Join-Path $dist '使用说明.md')
    foreach ($guide in @('20261102_速率测试步骤.md','D4_D5_诊断扩展.md','D6_PID掉电保存扩展.md','20261103_调试界面使用说明.md')) {
        Copy-Item -LiteralPath (Join-Path $projectRoot $guide) -Destination (Join-Path $dist $guide)
    }
    $hex = Join-Path $projectRoot '../转台程序20261028/H743_baseApp/MDK-ARM/H743_baseApp/H743_baseApp.hex'
    if (!$SkipFirmware -and (Test-Path -LiteralPath $hex)) {
        $fwDist = Join-Path $dist 'firmware'
        New-Item -ItemType Directory -Path $fwDist -Force | Out-Null
        Copy-Item -LiteralPath $hex -Destination (Join-Path $fwDist 'H743_baseApp.hex')
    }
    $validation = Join-Path $projectRoot 'validation/RESULTS.txt'
    if (Test-Path -LiteralPath $validation) { Copy-Item -LiteralPath $validation -Destination (Join-Path $dist '验证说明.txt') }
    Write-Output "Packaged: $exe"
}
