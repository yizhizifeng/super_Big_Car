# Flash MPU6050.elf to the target via OpenOCD + ST-Link.
# Returns 0 only when OpenOCD reports a successful verify.
# Every attempt is appended to .vscode\flash.log so a VS Code task failure
# can be diagnosed afterwards.

$ErrorActionPreference = 'Continue'

$ocd      = 'C:\Users\20531\AppData\Local\stm32cube\bundles\openocd-gdbserver\0.12.1+st.2\bin\openocd.exe'
$scripts  = 'C:\Users\20531\AppData\Local\stm32cube\bundles\openocd-gdbserver\0.12.1+st.2\scripts'
$projRoot = Split-Path -Parent $PSScriptRoot
$elf      = Join-Path $projRoot 'build\Debug\MPU6050.elf'
$logFile  = Join-Path $PSScriptRoot 'flash.log'

function Log {
    param([string]$Message, [string]$Color = 'Gray')
    Write-Host $Message -ForegroundColor $Color
    try {
        Add-Content -Path $logFile -Value ("[{0}] {1}" -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $Message) -Encoding UTF8
    } catch { }
}

function Release-Probe {
    $procs = Get-Process -Name openocd, stlinkserver -ErrorAction SilentlyContinue
    if ($procs) {
        $names = ($procs | ForEach-Object { "$($_.ProcessName)#$($_.Id)" }) -join ', '
        Log "Releasing probe (stopping: $names)" 'Yellow'
        $procs | Stop-Process -Force -ErrorAction SilentlyContinue
        Start-Sleep -Milliseconds 900
        return $true
    }
    return $false
}

Log '-------------------- flash.ps1 start --------------------'

if (-not (Test-Path $elf)) {
    Log "ERROR: ELF not found: $elf" 'Red'
    Log "Run the build first (Ctrl+Shift+B)." 'Yellow'
    exit 1
}
if (-not (Test-Path $ocd)) {
    Log "ERROR: openocd not found: $ocd" 'Red'
    exit 1
}

$elfUnix = $elf -replace '\\', '/'
$maxAttempts = 6
$verified = $false
$lastText = ''

for ($attempt = 1; $attempt -le $maxAttempts; $attempt++) {

    Release-Probe

    Log "Attempt $attempt/$maxAttempts - flashing $elfUnix"
    $raw = & $ocd `
        -s $scripts `
        -f interface/stlink.cfg `
        -f target/stm32f4x.cfg `
        -c "program `"$elfUnix`" verify reset exit" 2>&1
    $lastText = ($raw | Out-String)

    $lastText -split "`r?`n" | Where-Object { $_ -ne '' } | ForEach-Object { Log $_ }
    Log ("openocd exit code: {0}" -f $LASTEXITCODE)

    if ($lastText -match '\*\* Verified OK \*\*') {
        $verified = $true
        break
    }

    # Probe contention: stlinkserver was restarted by the ST extension and holds
    # the probe, or the probe is busy. Both are worth retrying after a release.
    if ($lastText -match 'open failed|init mode failed') {
        Log 'Probe busy (open failed / init mode failed). Retrying after release...' 'Yellow'
        Start-Sleep -Milliseconds 1200
        continue
    }

    # Any other failure is not probe contention: retrying will not help.
    break
}

if ($verified) {
    Log 'FLASH OK' 'Green'
    exit 0
}

Log 'FLASH FAILED - see the output above (full log: .vscode\flash.log)' 'Red'
if ($lastText -match 'open failed|init mode failed') {
    Log 'HINT: OpenOCD could not open/control the probe:' 'Yellow'
    Log '      - ST-Link unplugged, bad USB cable, or target not powered' 'Yellow'
    Log '      - Or another program holds it (stlinkserver, CubeProgrammer, Keil)' 'Yellow'
    Log '      - Close STM32CubeIDE / STM32CubeProgrammer and retry' 'Yellow'
} else {
    Log 'HINT: flashing itself failed - check the OpenOCD lines above.' 'Yellow'
}
exit 1
