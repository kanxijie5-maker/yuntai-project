# 整机升级发布：重编八个 Keil 目标，全部成功后再打包和更新 Firmware。
[CmdletBinding()]
param(
    [string]$Keil = 'C:\Keil_v5\UV4\UV4.exe',
    [string]$Python = 'python'
)
$ErrorActionPreference = 'Stop'
if (!(Test-Path -LiteralPath $Keil -PathType Leaf)) { throw "Keil not found: $Keil" }
$stage = Join-Path $PSScriptRoot 'build\release'
$destination = Join-Path $PSScriptRoot 'Firmware'
New-Item -ItemType Directory -Force -Path $stage, $destination | Out-Null

$projects = @(
    @{ Dir='MasterBoot'; Targets=@('Boot_Master') },
    @{ Dir='Master';     Targets=@('Master_Gimbal') },
    @{ Dir='Bootloader'; Targets=@('Boot_Yaw','Boot_Roll','Boot_Pitch') },
    @{ Dir='Driver';     Targets=@('Driver_Yaw','Driver_Roll','Driver_Pitch') }
)
foreach ($part in $projects) {
    $folder = Join-Path $PSScriptRoot $part.Dir
    $project = @(Get-ChildItem -LiteralPath $folder -Filter '*.uvprojx' -File)
    if ($project.Count -ne 1) { throw "Expected one Keil project in $folder" }
    [xml]$xml = Get-Content -Raw -Encoding UTF8 -LiteralPath $project[0].FullName
    New-Item -ItemType Directory -Force -Path (Join-Path $folder 'build') | Out-Null
    foreach ($name in $part.Targets) {
        $config = @($xml.Project.Targets.Target | Where-Object { $_.TargetName -eq $name })
        if ($config.Count -ne 1) { throw "Target missing: $name" }
        $settings = $config[0].TargetOption.TargetCommonOption
        $log = "build\release_$name.log"
        Write-Output "Rebuild $name"
        $proc = Start-Process -FilePath $Keil -WindowStyle Hidden -WorkingDirectory $folder -Wait -PassThru `
            -ArgumentList @('-r', $project[0].Name, '-t', $name, '-o', $log, '-j0')
        $logfile = Join-Path $folder $log
        if ($proc.ExitCode -ne 0 -or !(Select-String -LiteralPath $logfile -Pattern '0 Error\(s\), 0 Warning\(s\)' -Quiet)) {
            throw "Keil rebuild failed: $name ($logfile)"
        }
        $out = Join-Path (Join-Path $folder $settings.OutputDirectory) ($settings.OutputName + '.hex')
        Copy-Item -LiteralPath $out -Destination (Join-Path $stage "$name.hex") -Force
    }
}
& $Python (Join-Path $PSScriptRoot 'Tools\gimbal_update.py') pack --firmware $stage
if ($LASTEXITCODE -ne 0) { throw 'Firmware package validation failed' }
& $Python (Join-Path $PSScriptRoot 'Tools\gimbal_update.py') pack-master --firmware $stage
if ($LASTEXITCODE -ne 0) { throw 'Master firmware validation failed' }
$files = @('Master_Gimbal.hex','Boot_Master.hex','Factory_Master.hex','Gimbal_Master.gup','Gimbal_Drivers.gup')
foreach ($axis in @('Yaw','Roll','Pitch')) {
    $files += @("Boot_$axis.hex","Driver_$axis.hex","Factory_$axis.hex")
}
foreach ($name in $files) {
    Copy-Item -LiteralPath (Join-Path $stage $name) -Destination (Join-Path $destination $name) -Force
}
Write-Output "Release ready: $destination"
