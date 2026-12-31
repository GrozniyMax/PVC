param([string]$Tools = 'D:/PVC_3/Tools')
$ErrorActionPreference='Stop'
$root=$Tools
$openocd="$root/xpack-openocd-0.12.0-7/bin/openocd.exe"
$config="$PSScriptRoot/openocd"
$scripts="$root/xpack-openocd-0.12.0-7/openocd/scripts"
$elf=Join-Path $PSScriptRoot 'Debug/Lab4_Compass.elf'
if (!(Test-Path $elf)) { throw 'ELF не найден, сначала соберите проект.' }
$elf=$elf.Replace('\','/')
& $openocd -s $config -s $scripts -f SDK427.cfg -c "init; halt; flash probe 0; flash write_image erase {$elf}; verify_image {$elf}; reset run; shutdown"
if ($LASTEXITCODE) { throw "OpenOCD: ошибка $LASTEXITCODE" }
