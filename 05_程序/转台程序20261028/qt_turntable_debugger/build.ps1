param(
    [string]$QtBin = 'D:\Qt\Qt5.9.9\5.9.9\mingw53_32\bin',
    [string]$MingwBin = 'D:\Qt\Qt5.9.9\Tools\mingw530_32\bin',
    [switch]$RunTests,
    [switch]$Package
)
$ErrorActionPreference = 'Stop'
$projectRoot = $PSScriptRoot
$buildRoot = Join-Path $projectRoot 'build'
$env:Path = "$QtBin;$MingwBin;" + $env:Path
function Build-Project([string]$folder,[string]$pro,[string[]]$extra = @()) {
    $buildPath = Join-Path $buildRoot $folder
    New-Item -ItemType Directory -Path $buildPath -Force | Out-Null
    Push-Location $buildPath
    try {
        & (Join-Path $QtBin 'qmake.exe') $pro 'CONFIG+=release' 'CONFIG-=debug' @extra
        if ($LASTEXITCODE -ne 0) { throw "qmake failed: $pro" }
        & (Join-Path $MingwBin 'mingw32-make.exe') '-j4'
        if ($LASTEXITCODE -ne 0) { throw "make failed: $pro" }
    } finally { Pop-Location }
}
Build-Project 'qmake' '../../TurntableDebugger.pro'
if ($RunTests) {
    Build-Project 'protocol-tests' '../../tests/protocol_tests.pro'
    Build-Project 'gui-tests' '../../tests/gui_tests.pro'
    $fwPath = (Resolve-Path (Join-Path $projectRoot '../H743_baseApp/Core/App')).Path
    $fwBuild = Join-Path $buildRoot 'firmware-tests'
    New-Item -ItemType Directory -Path $fwBuild -Force | Out-Null
    $link = Join-Path $fwBuild 'firmware-source'
    # Qt5.9 qmake在中文文件名的跨工程路径上有编码限制；junction不复制、不修改源码。
    if (!(Test-Path -LiteralPath $link)) { New-Item -ItemType Junction -Path $link -Target $fwPath | Out-Null }
    Build-Project 'firmware-tests' '../../tests/firmware_tests.pro' @('FIRMWARE=../firmware-tests/firmware-source')
    Build-Project 'pid-store-tests' '../../tests/pid_store_tests.pro' @('FIRMWARE=../firmware-tests/firmware-source')
    Build-Project 'motion-tests' '../../tests/motion_defaults_tests.pro' @('FIRMWARE=../firmware-tests/firmware-source')
    Build-Project 'fpga-tests' '../../tests/fpga_safety_tests.pro' @('FIRMWARE=../firmware-tests/firmware-source')
    $corePath = (Resolve-Path (Join-Path $fwPath '..')).Path
    $transportBuild = Join-Path $buildRoot 'transport-tests'
    New-Item -ItemType Directory -Path $transportBuild -Force | Out-Null
    $coreLink = Join-Path $transportBuild 'firmware-core'
    if (!(Test-Path -LiteralPath $coreLink)) { New-Item -ItemType Junction -Path $coreLink -Target $corePath | Out-Null }
    Build-Project 'transport-tests' '../../tests/transport_tests.pro' @('FIRMWARE_CORE=../transport-tests/firmware-core')
    if (!$env:QT_QPA_PLATFORM) { $env:QT_QPA_PLATFORM = 'offscreen' }
    foreach ($test in @('protocol-tests/release/protocol_tests.exe','gui-tests/release/gui_tests.exe','firmware-tests/release/firmware_tests.exe','motion-tests/release/motion_defaults_tests.exe','fpga-tests/release/fpga_safety_tests.exe','transport-tests/release/transport_tests.exe','pid-store-tests/release/pid_store_tests.exe')) {
        & (Join-Path $buildRoot $test) '-txt'
        if ($LASTEXITCODE -ne 0) { throw "Tests failed: $test" }
    }
}
if ($Package) {
    $dist = Join-Path $projectRoot 'Release'
    New-Item -ItemType Directory -Path $dist -Force | Out-Null
    $exe = Join-Path $dist 'TurntableDebugger.exe'
    Copy-Item -LiteralPath (Join-Path $buildRoot 'qmake/release/TurntableDebugger.exe') -Destination $exe
    # 使用qt.conf指定本地插件，不修改可能被旧窗口占用的Qt5Core.dll。
    & (Join-Path $QtBin 'windeployqt.exe') '--release' '--no-translations' '--compiler-runtime' '--no-patchqt' $exe
    if ($LASTEXITCODE -ne 0) { throw 'windeployqt failed' }
    Copy-Item -LiteralPath (Join-Path $projectRoot 'qt.conf') -Destination (Join-Path $dist 'qt.conf')
    Write-Output "Packaged: $exe"
}
