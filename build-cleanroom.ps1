param(
    [string]$SdkRoot = $(if ($env:QNX660_SDK) { $env:QNX660_SDK } else { 'C:\qnx660' }),
    [string]$BaseStage = '',
    [string]$IfsBuildFile = '',
    [int]$DebugDelaySec = 0,
    [switch]$SkipIfs
)

$ErrorActionPreference = 'Stop'

$cr      = $PSScriptRoot
$proj    = Split-Path -Parent $cr
$src     = Join-Path $cr 'src'
$out     = Join-Path $cr 'out'
$obj     = Join-Path $out 'obj'
$stage   = Join-Path $out 'stage'
$logDir  = Join-Path $out 'logs'

$qnxHost   = Join-Path $SdkRoot 'host\win32\x86'
$qnxTarget = Join-Path $SdkRoot 'target\qnx6'
$targetArm = Join-Path $qnxTarget 'armle-v7'

$gcc     = Join-Path $qnxHost 'usr\bin\arm-unknown-nto-qnx6.6.0eabi-gcc.exe'
$objcopy = Join-Path $qnxHost 'usr\bin\arm-unknown-nto-qnx6.6.0eabi-objcopy.exe'
$readelf = Join-Path $qnxHost 'usr\bin\arm-unknown-nto-qnx6.6.0eabi-readelf.exe'
$mkifs   = Join-Path $qnxHost 'usr\bin\mkifs.exe'
$dumpifs = Join-Path $qnxHost 'usr\bin\dumpifs.exe'

if (-not (Test-Path -LiteralPath $gcc))   { throw "QNX 6.6 gcc not found: $gcc" }
if (-not (Test-Path -LiteralPath $mkifs)) { throw "QNX 6.6 mkifs not found: $mkifs" }
if (-not (Test-Path -LiteralPath (Join-Path $targetArm 'boot\sys\procnto'))) {
    throw "QNX 6.6 armle-v7 target not found at $targetArm"
}

$env:QNX_HOST   = ($qnxHost -replace '\\', '/')
$env:QNX_TARGET = ($qnxTarget -replace '\\', '/')
$env:MAKEFLAGS  = "-I$($env:QNX_TARGET)/usr/include"
$env:PATH       = "$qnxHost\usr\bin;$env:PATH"

$debugFlags = @()
if ($DebugDelaySec -gt 0) { $debugFlags = @("-DCLEANROOM_DEBUG_DELAY=$DebugDelaySec") }

New-Item -ItemType Directory -Force -Path $out, $obj, $logDir | Out-Null

function Run-Exe {
    param(
        [string]$Exe,
        [string[]]$Arguments,
        [string]$LogFile,
        [string]$ErrorText,
        [string]$WorkingDirectory = $proj
    )
    $outLog = $LogFile + '.out.txt'
    $errLog = $LogFile + '.err.txt'
    Remove-Item -LiteralPath $outLog, $errLog -Force -ErrorAction SilentlyContinue
    $p = Start-Process -FilePath $Exe -ArgumentList $Arguments -WorkingDirectory $WorkingDirectory `
        -RedirectStandardOutput $outLog -RedirectStandardError $errLog -NoNewWindow -PassThru -Wait
    if ($p.ExitCode -ne 0) {
        if (Test-Path -LiteralPath $outLog) { Get-Content -LiteralPath $outLog -Tail 30 | Write-Host }
        if (Test-Path -LiteralPath $errLog) { Get-Content -LiteralPath $errLog -Tail 50 | Write-Host }
        throw "$ErrorText (exit code $($p.ExitCode))"
    }
}

Write-Host '=== [1/6] Building freestanding usbhelper.bin ==='
$startO   = Join-Path $obj 'usb_helper_start.o'
$helperO  = Join-Path $obj 'usb_helper.o'
$helperElf = Join-Path $obj 'usb_helper.elf'
$helperBin = Join-Path $out 'usbhelper.bin'
$startSrc = Join-Path $src 'usb_helper_start.S'
$helperSrc = Join-Path $src 'usb_helper.c'
$ldSrc    = Join-Path $src 'usb_helper.ld'
$sharedH  = Join-Path $src 'rpi4_usb_shared.h'

Run-Exe -Exe $gcc -Arguments @('-c', '-march=armv7-a', '-marm', $startSrc, '-o', $startO) `
    -LogFile (Join-Path $logDir 'helper_start') -ErrorText 'usb_helper_start compile failed'
Run-Exe -Exe $gcc -Arguments @('-ffreestanding', '-fno-builtin', '-fno-pic', '-fno-pie',
    '-fno-stack-protector', '-O2', '-march=armv7-a', '-marm', '-nostdinc',
    '-I', $src, '-c', $helperSrc, '-o', $helperO) `
    -LogFile (Join-Path $logDir 'helper') -ErrorText 'usb_helper compile failed'
$ldArg = "-Wl,-T,$ldSrc"
Run-Exe -Exe $gcc -Arguments @('-nostdlib', $ldArg, '-Wl,--build-id=none',
    $startO, $helperO, '-o', $helperElf) `
    -LogFile (Join-Path $logDir 'helper_link') -ErrorText 'usb_helper link failed'
Run-Exe -Exe $objcopy -Arguments @('-O', 'binary', $helperElf, $helperBin) `
    -LogFile (Join-Path $logDir 'helper_objcopy') -ErrorText 'usb_helper objcopy failed'
Write-Host ("  usbhelper.bin: {0:N0} bytes" -f (Get-Item -LiteralPath $helperBin).Length)

Write-Host '=== [2/6] Building usbhost ==='
$usbhostOut = Join-Path $out 'usbhost'
Run-Exe -Exe $gcc -Arguments (@('-std=gnu99', '-O2', '-D_QNX_SOURCE', '-static',
    '-isystem', (Join-Path $qnxTarget 'usr\include'), '-I', $src) + $debugFlags + @(
    (Join-Path $src 'usbhost.c'), '-o', $usbhostOut)) `
    -LogFile (Join-Path $logDir 'usbhost') -ErrorText 'usbhost compile failed'
Write-Host ("  usbhost: {0:N0} bytes" -f (Get-Item -LiteralPath $usbhostOut).Length)

Write-Host '=== [3/6] Building pcie66 ==='
$pcie66Out = Join-Path $out 'pcie66'
Run-Exe -Exe $gcc -Arguments (@('-std=gnu99', '-O2', '-D_QNX_SOURCE', '-static',
    '-isystem', (Join-Path $qnxTarget 'usr\include'), '-I', $src) + $debugFlags + @(
    (Join-Path $src 'pcie66.c'), '-o', $pcie66Out)) `
    -LogFile (Join-Path $logDir 'pcie66') -ErrorText 'pcie66 compile failed'
Write-Host ("  pcie66: {0:N0} bytes" -f (Get-Item -LiteralPath $pcie66Out).Length)

Write-Host '=== [4/6] Building devu-xhci.so ==='
$xhciOut = Join-Path $out 'devu-xhci.so'
Run-Exe -Exe $gcc -Arguments @('-O2', '-fPIC', '-std=gnu99', '-D_QNX_SOURCE',
    '-march=armv7-a', '-mtune=cortex-a15', '-ffunction-sections', '-fdata-sections',
    '-isystem', (Join-Path $qnxTarget 'usr\include'), '-I', $src,
    '-shared', '-Wl,-soname,devu-xhci.so', '-Wl,--allow-shlib-undefined', '-static-libgcc',
    (Join-Path $src 'devu-xhci.c'), '-o', $xhciOut,
    '-L', (Join-Path $targetArm 'usr\lib'), '-L', (Join-Path $targetArm 'lib'), '-lc') `
    -LogFile (Join-Path $logDir 'devu-xhci') -ErrorText 'devu-xhci.so build failed'
Write-Host ("  devu-xhci.so: {0:N0} bytes" -f (Get-Item -LiteralPath $xhciOut).Length)

Write-Host '=== [5/6] Building usbtest ==='
$usbtestOut = Join-Path $out 'usbtest'
Run-Exe -Exe $gcc -Arguments @('-std=gnu99', '-O2', '-D_QNX_SOURCE',
    '-isystem', (Join-Path $qnxTarget 'usr\include'),
    (Join-Path $src 'usbtest.c'), '-o', $usbtestOut,
    '-L', (Join-Path $targetArm 'usr\lib'), '-L', (Join-Path $targetArm 'lib'),
    '-lusbdi', '-lc') `
    -LogFile (Join-Path $logDir 'usbtest') -ErrorText 'usbtest build failed'
Write-Host ("  usbtest: {0:N0} bytes" -f (Get-Item -LiteralPath $usbtestOut).Length)

if (-not (Test-Path -LiteralPath $readelf)) { $readelf = $null }
if ($readelf) {
    foreach ($leaf in 'devu-xhci.so', 'usbtest') {
        $f = Join-Path $out $leaf
        $log = Join-Path $logDir ("readelf-" + $leaf)
        Run-Exe -Exe $readelf -Arguments @('-d', $f) -LogFile $log -ErrorText "readelf -d failed: $leaf"
        Write-Host "--- readelf -d $leaf ---"
        Get-Content -LiteralPath ($log + '.out.txt') | Select-String -Pattern 'NEEDED|SONAME' | ForEach-Object { $_.Line.Trim() }
    }
}

if ($SkipIfs) {
    Write-Host 'BUILD OK (IFS skipped)'
    exit 0
}

Write-Host '=== [6/6] Building clean test IFS ==='
if (-not $BaseStage) { $BaseStage = Join-Path $proj 'build\stage' }
$baseStage = $BaseStage
if (-not (Test-Path -LiteralPath $baseStage)) {
    throw "Missing base stage directory: $baseStage (pass -BaseStage or use -SkipIfs)"
}
$required = @('startup-bcm2711-rpi4', 'procnto', 'raw.boot', 'qstart', 'copylist', 'io-usb',
              'libc.so.3', 'ksh', 'io-pkt-v6-hc', 'devnp-genet.so', 'sshd', 'startup.sh')
foreach ($r in $required) {
    if (-not (Test-Path -LiteralPath (Join-Path $baseStage $r))) {
        throw "Base stage is missing required non-USB file: $r"
    }
}

if (Test-Path -LiteralPath $stage) { Remove-Item -LiteralPath $stage -Recurse -Force }
New-Item -ItemType Directory -Force -Path $stage | Out-Null
$usbNames = @('usbhelper.bin', 'usbhost', 'devu-xhci.so', 'pcie66')
Get-ChildItem -LiteralPath $baseStage -Force | Where-Object { $usbNames -notcontains $_.Name } | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination $stage -Recurse -Force
}
Copy-Item -LiteralPath $helperBin -Destination (Join-Path $stage 'usbhelper.bin') -Force
Copy-Item -LiteralPath $usbhostOut -Destination (Join-Path $stage 'usbhost') -Force
Copy-Item -LiteralPath $xhciOut -Destination (Join-Path $stage 'devu-xhci.so') -Force
Copy-Item -LiteralPath $pcie66Out -Destination (Join-Path $stage 'pcie66') -Force

if (-not $IfsBuildFile) { $IfsBuildFile = Join-Path $proj 'src\image\rpi4-66.build' }
$baseBuild = $IfsBuildFile
if (-not (Test-Path -LiteralPath $baseBuild)) {
    throw "Missing IFS build file: $baseBuild (pass -IfsBuildFile or use -SkipIfs)"
}
$stageSearch = ($stage -replace '\\', '/')
$projPrefix = (($proj -replace '\\', '/').TrimEnd('/')) + '/'
if ($stageSearch.StartsWith($projPrefix)) { $stageSearch = $stageSearch.Substring($projPrefix.Length) }
$buildText = [IO.File]::ReadAllText($baseBuild)
$buildText = $buildText -replace '\[search=build/stage\]', ("[search=$stageSearch]")
$buildText = $buildText -replace "`r`n", "`n" -replace "`r", "`n"
$cleanBuild = Join-Path $out 'rpi4-66-clean.build'
[IO.File]::WriteAllText($cleanBuild, $buildText, (New-Object System.Text.UTF8Encoding($false)))

$ifsLeaf = if ($DebugDelaySec -gt 0) { 'ifs-rpi4-qnx66-clean-debug.bin' } else { 'ifs-rpi4-qnx66-clean.bin' }
$ifsOut = Join-Path $out $ifsLeaf
Remove-Item -LiteralPath $ifsOut -Force -ErrorAction SilentlyContinue
Run-Exe -Exe $mkifs -Arguments @($cleanBuild, $ifsOut) `
    -LogFile (Join-Path $logDir 'mkifs') -ErrorText 'mkifs failed' -WorkingDirectory $proj
if (-not (Test-Path -LiteralPath $ifsOut)) { throw 'mkifs produced no IFS image' }
$ifsInfo = Get-Item -LiteralPath $ifsOut
$ifsHash = (Get-FileHash -LiteralPath $ifsOut -Algorithm SHA256).Hash
Write-Host ("  IFS: {0} ({1:N0} bytes)" -f $ifsOut, $ifsInfo.Length)
Write-Host ("  IFS SHA256: {0}" -f $ifsHash)

$markers = @(
    @('usbhelper.bin', 'helper READY ports='),
    @('usbhost',       'usbhost: started core'),
    @('devu-xhci.so',  '/dev/shmem/helper_via_hcd.log'),
    @('pcie66',        'pcie66: RC windows')
)
$imgBytes = [IO.File]::ReadAllBytes($ifsOut)
$imgText = [Text.Encoding]::GetEncoding(28591).GetString($imgBytes)
foreach ($m in $markers) {
    if ($imgText.IndexOf($m[1]) -lt 0) {
        throw "IFS verification failed: clean marker for $($m[0]) not found"
    }
}
Write-Host '  IFS verification OK: clean usbhelper.bin/usbhost/devu-xhci.so/pcie66 embedded'
if (Test-Path -LiteralPath $dumpifs) {
    $dumpLog = Join-Path $logDir 'dumpifs'
    try {
        Run-Exe -Exe $dumpifs -Arguments @($ifsOut) -LogFile $dumpLog `
            -ErrorText 'dumpifs failed' -WorkingDirectory $proj
        Write-Host '  dumpifs listing saved to cleanroom/out/logs/dumpifs.out.txt'
    } catch {
        Write-Host ("  dumpifs note: " + $_.Exception.Message)
    }
}

Write-Host 'BUILD OK'
