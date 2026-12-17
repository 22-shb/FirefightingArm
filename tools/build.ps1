param([string]$KeilRoot='D:\Keil_v5')
$ErrorActionPreference='Stop'
$projectRoot=Split-Path $PSScriptRoot -Parent
$project=Join-Path $projectRoot 'Firmware/MDK-ARM/FirefightingArm.uvprojx'
$log=Join-Path $projectRoot 'docs/keil-build.log'
$uv4=Join-Path $KeilRoot 'UV4/UV4.exe'
if(!(Test-Path -LiteralPath $uv4)){throw "Keil unavailable: $uv4"}
$process=Start-Process -FilePath $uv4 -ArgumentList @('-r',('"'+$project+'"'),'-t','FirefightingArm','-o',('"'+$log+'"')) -WindowStyle Hidden -PassThru -Wait
if(!(Test-Path -LiteralPath $log)){throw "No build log; Keil exit: $($process.ExitCode)"}
Get-Content -LiteralPath $log -Tail 15
if($process.ExitCode -gt 1 -or (Get-Content -LiteralPath $log -Raw) -notmatch '0 Error\(s\)') {throw 'Keil build failed'}
