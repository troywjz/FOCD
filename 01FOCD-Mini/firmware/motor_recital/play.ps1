param([switch]$Drive,[switch]$Rotate,[switch]$Stop,[int]$Seconds=0)
$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
if ($Stop) {
    Set-Content -LiteralPath stop.request -Value STOP
    Write-Output 'STOP requested'
    exit 0
}
$python=Join-Path $env:APPDATA 'uv\tools\pyocd\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python)) {
    $python=(Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
}
$cli=Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe'
$runner=Join-Path $PSScriptRoot '..\focd_mini\tools\stator_recital.py'
if (-not (Test-Path -LiteralPath $runner)) { $runner=Join-Path $PSScriptRoot 'build\tools\stator_recital.py' }
if (-not (Test-Path -LiteralPath $runner)) { throw 'Recital tools missing' }
$flags=@('-B',$runner,'--score','flower_dance.json','--peak-ma','100')
if ($Rotate) { $flags+='--rotate'; Write-Output 'Rotating playback target 60 rpm' }
if ($Seconds) { $flags+=@('--seconds',$Seconds) }
& $python @flags
if ($LASTEXITCODE -ne 0 -or -not $Drive) { exit $LASTEXITCODE }
& $python -B -c 'import pyocd'
if ($LASTEXITCODE -ne 0) { throw 'Install pyOCD before hardware use' }
$lock=[System.Threading.Mutex]::new($false,'Local\FOCDMiniRecital')
if (-not $lock.WaitOne(0)) { throw 'Close the previous recital first' }
try {
    Remove-Item -LiteralPath stop.request -ErrorAction SilentlyContinue
    & $cli -c port=SWD mode=NORMAL reset=SWrst freq=100 -rst
    if ($LASTEXITCODE -ne 0) { throw 'Reset failed' }
    Write-Output 'Starting after 5 seconds and image verification. Keep clear of the shaft.'
    Start-Sleep -Seconds 5
    & $python @flags --drive
    $result=$LASTEXITCODE
} finally {
    try {
        & $cli -c port=SWD mode=NORMAL reset=SWrst freq=100 -rst
        if ($LASTEXITCODE -ne 0) { throw 'Final reset failed' }
    } finally { $lock.ReleaseMutex(); $lock.Dispose() }
}
exit $result
