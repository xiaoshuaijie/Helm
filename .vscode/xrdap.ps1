param([switch]$Flash)

$ErrorActionPreference = 'Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)

# The PC-side XR-DAP forwards SWD over its paired radio link.
$probe = 'XRobot-XRDAP-ECD61B322050'
$runtime = 'build/xrdap'
$openocd = "$runtime/bin/openocd.exe"
$scripts = "$runtime/openocd/scripts"
$interface = "$scripts/interface/cmsis-dap.cfg"
if (!(Test-Path $openocd) -or !(Test-Path $interface)) {
    $archive = Get-ChildItem "$HOME/.vscode/extensions/bakesheep.emberprobe-*/resources/openocd-win32-x64.tar.gz" |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (!$archive) { throw 'Install EmberProbe for Windows x64 in VS Code first.' }
    New-Item -ItemType Directory -Force -Path $runtime | Out-Null
    tar.exe -xf $archive.FullName -C $runtime
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}

cmake --preset Debug
if ($LASTEXITCODE) { exit $LASTEXITCODE }
cmake --build --preset Debug
if ($LASTEXITCODE) { exit $LASTEXITCODE }

$elf = 'build/Debug/CtrBoard-H7_ALL.elf'
if (!(Test-Path -LiteralPath $elf)) { throw "Missing firmware: $elf" }
$command = if ($Flash) { "program {$elf} verify reset exit" } else { 'noinit; shutdown' }
& $openocd -s $scripts -f $interface -c "adapter serial $probe" -c 'transport select swd' -f target/stm32h7x.cfg -c 'adapter speed 4000' -c $command
exit $LASTEXITCODE
