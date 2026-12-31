param([string]$CubeIDE = 'D:\STM32CubeIDE_1.9.0\STM32CubeIDE\stm32cubeidec.exe')
$ErrorActionPreference = 'Stop'
$workspace = Join-Path $env:TEMP ("Lab4-" + [guid]::NewGuid())
& $CubeIDE -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data $workspace -import $PSScriptRoot -build Lab4_Compass/Debug
if ($LASTEXITCODE -or !(Test-Path "$PSScriptRoot/Debug/Lab4_Compass.elf")) { throw "CubeIDE build failed. Workspace: $workspace" }
