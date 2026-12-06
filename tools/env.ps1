# Put the build tools on PATH for this PowerShell session:
#   . .\tools\env.ps1
# CMake and Ninja come with the Visual Studio 2026 Build Tools; the Arm GNU Toolchain lives in
# %USERPROFILE%\tools (downloaded from developer.arm.com, see README). Override with
# $env:ARM_TOOLCHAIN_DIR before dot-sourcing if yours is elsewhere.

$vs = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\18\BuildTools"
$cmakeBin = "$vs\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin"
$ninjaBin = "$vs\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja"
if (-not $env:ARM_TOOLCHAIN_DIR) {
    $env:ARM_TOOLCHAIN_DIR = "$env:USERPROFILE\tools\arm-gnu-toolchain-15.2\bin"
}
foreach ($p in @($cmakeBin, $ninjaBin, $env:ARM_TOOLCHAIN_DIR)) {
    if (-not (Test-Path $p)) { Write-Warning "missing: $p" }
    elseif (-not ($env:PATH -split ';' -contains $p)) { $env:PATH = "$p;$env:PATH" }
}
# Python for tools/plot_log.py: the 'drone-fc' conda env (numpy + matplotlib).
$env:DRONE_FC_PYTHON = "$env:USERPROFILE\miniforge3\envs\drone-fc\python.exe"
Write-Host "cmake, ninja, arm-none-eabi-gcc on PATH; python for plots: $env:DRONE_FC_PYTHON"
