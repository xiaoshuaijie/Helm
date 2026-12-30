param(
    [switch]$Tcp,
    [string]$Elf,
    [ValidateRange(1, 2147483647)][int]$Speed = 4000,
    [ValidateRange(1, 65535)][int]$TclPort = 6666,
    [ValidateRange(1, 65535)][int]$RttPort = 9090,
    [switch]$BackupFlash,
    [switch]$ProbeOnly
)

$ErrorActionPreference = 'Stop'
if ($BackupFlash -and $ProbeOnly) { throw 'Choose either -BackupFlash or -ProbeOnly.' }

function Start-XrDapSession {
    $probe = 'XRobot-XRDAP-ECD61B322050'
    $runtime = 'build/xrdap'
    $openocd = "$runtime/bin/openocd.exe"
    $scripts = "$runtime/openocd/scripts"
    if (!(Test-Path $openocd) -or !(Test-Path "$scripts/interface/cmsis-dap.cfg") -or
        !(Test-Path "$scripts/target/stm32h7x.cfg")) {
        $archive = Get-ChildItem "$HOME/.vscode/extensions/bakesheep.emberprobe-*/resources/openocd-win32-x64.tar.gz" |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
        if (!$archive) { throw 'Install EmberProbe for Windows x64 in VS Code first.' }
        New-Item -ItemType Directory -Force -Path $runtime | Out-Null
        tar.exe -xf $archive.FullName -C $runtime
        if ($LASTEXITCODE) { throw "OpenOCD extraction failed ($LASTEXITCODE)." }
    }

    $options = @('-s', $scripts)
    if ($Tcp) {
        $options += @('-f', '.vscode/cmsis-dap-tcp.cfg')
    } else {
        $options += @('-f', 'interface/cmsis-dap.cfg', '-c', "adapter serial $probe")
    }
    $options += @('-c', 'transport select swd', '-f', 'target/stm32h7x.cfg',
                  '-c', "adapter speed $Speed", '-c', 'gdb_port disabled', '-c', 'telnet_port disabled')

    if (!$BackupFlash -and !$ProbeOnly) {
        if (!$Elf) {
            $Elf = 'build/Ident/CtrBoard-H7_ALL.elf'
            if (!(Test-Path -LiteralPath $Elf)) { $Elf = 'build/Debug/CtrBoard-H7_ALL.elf' }
        }
        $symbols = @{}
        Write-Host "ELF: $Elf"
        if (Test-Path -LiteralPath $Elf -PathType Leaf) {
            arm-none-eabi-nm --defined-only $Elf | ForEach-Object {
                if ($_ -cmatch '^([0-9a-fA-F]+)\s+\S\s+(_SEGGER_RTT|g_gimbal_tune_mailbox)$') {
                    $symbols[$Matches[2]] = "0x$($Matches[1])"
                }
            }
            if ($LASTEXITCODE) { throw "nm failed ($LASTEXITCODE)." }
        } else {
            Write-Warning 'ELF missing. Starting Tcl only.'
        }
        foreach ($name in '_SEGGER_RTT', 'g_gimbal_tune_mailbox') {
            $address = if ($symbols[$name]) { $symbols[$name] } else { 'not found' }
            Write-Host "${name}: $address"
        }
        $options += @('-c', "tcl_port $TclPort", '-c', 'init')
        if ($symbols['_SEGGER_RTT']) {
            # Tcl braces preserve the space in the ID through Windows native argument parsing.
            $options += @('-c', "rtt setup $($symbols['_SEGGER_RTT']) 256 {SEGGER RTT}",
                          '-c', 'rtt start', '-c', "rtt server start $RttPort 0")
        }
        & $openocd @options
        if ($LASTEXITCODE) { throw "OpenOCD failed ($LASTEXITCODE)." }
        return
    }

    $dump = ''
    if ($BackupFlash) {
        New-Item -ItemType Directory -Force -Path build/backups | Out-Null
        $stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
        $partial = "build/backups/flash_$stamp.partial"
        $dump = "dump_image {$partial} 0x08000000 0x100000"
    }
    # Keep the read and cleanup in one connection, even if dump_image fails.
    $read = 'echo [capture {mdw 0x1FF1E800 3}]; ' + $dump
    $check = 'poll; set cpu [target current]; if {[$cpu curstate] eq {halted}} {resume; poll}; echo [list FINAL_STATE [$cpu curstate]]'
    $options += @('-c', 'tcl_port disabled', '-c', 'init',
                  '-c', "set failed [catch {$read} reason]",
                  '-c', $check, '-c', 'if {$failed} {echo $reason; shutdown error} else {shutdown}')
    # Windows PowerShell wraps redirected native stderr (including OpenOCD logs) in ErrorRecord.
    $ErrorActionPreference = 'Continue'
    $lines = & $openocd @options 2>&1
    $code = $LASTEXITCODE
    $ErrorActionPreference = 'Stop'
    $log = $lines -join [Environment]::NewLine
    if ($log -notmatch 'FINAL_STATE\s+running\b') { throw "Cannot confirm running target. Check probe and target. $log" }
    if ($code) { throw "OpenOCD failed ($code). $log" }
    if ($log -notmatch '0x1ff1e800:\s+([a-f0-9]{8})\s+([a-f0-9]{8})\s+([a-f0-9]{8})') {
        throw "Cannot parse STM32 UID. $log"
    }
    $uid = $Matches[1] + $Matches[2] + $Matches[3]
    Write-Host "UID: $uid"
    Write-Host 'Target state: running'
    if ($ProbeOnly) { return }

    $size = (Get-Item -LiteralPath $partial).Length
    if ($size -ne 0x100000) { throw "Incomplete backup ($size bytes): $partial" }
    $file = Move-Item -LiteralPath $partial -Destination "build/backups/flash_${uid}_$stamp.bin" -PassThru
    $hash = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash
    Set-Content -LiteralPath "$($file.FullName).sha256" -Encoding ASCII -Value "$hash  $($file.Name)"
    Write-Host "Backup: $($file.FullName)"
    Write-Host "Size: $size bytes"
    Write-Host "SHA256: $hash"
}

Push-Location (Split-Path -Parent $PSScriptRoot)
try { Start-XrDapSession } finally { Pop-Location }
