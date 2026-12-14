param([switch]$Uninstall, [switch]$NoInstall)
# Builds the doors plugin (overpressure_doors.cpp: doors blown off their hinges by breaching charges) with Visual Studio's MSVC and the
# Windows SDK (static CRT, /MT) into tools/overpressure_doors/bin/overpressure_doors.dll, and copies it to the game's mods_native\ folder
# (always loaded; the game must be closed). -NoInstall only builds. -Uninstall removes it from the game.
# Needs: Visual Studio 2022 (C++ build tools) and a Windows 10/11 SDK (winget install --id Microsoft.WindowsSDK.10.0.26100 -e).
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$out  = Join-Path $here 'bin'
$game = 'F:\SteamLibrary\steamapps\common\DoorKickers2\mods_native'   # where it used to go (always loaded): an old copy there is removed
# Since 2026-12-09 it's the Overpressure_Doors mod (repo root\Overpressure_Doors), switched in the game's Mods menu
$modDir = "$env:LOCALAPPDATA\KillHouseGames\DoorKickers2\mods\Overpressure_Doors"
if ($Uninstall) { Remove-Item "$modDir\native\overpressure_doors.dll" -ErrorAction SilentlyContinue; Remove-Item "$game\overpressure_doors.dll" -ErrorAction SilentlyContinue; 'removed from mods_native'; return }
$msvc = Get-ChildItem 'C:\Program Files\Microsoft Visual Studio\2022\*\VC\Tools\MSVC\*' -Directory | Sort-Object Name | Select-Object -Last 1
if (-not $msvc) { throw 'Visual Studio 2022 C++ tools not found' }
$bin = Join-Path $msvc.FullName 'bin\Hostx64\x64'
$kits = 'C:\Program Files (x86)\Windows Kits\10'
$sdk = Get-ChildItem "$kits\Include" -Directory -ErrorAction SilentlyContinue | Where-Object { Test-Path "$($_.FullName)\ucrt\stdio.h" } |
       Sort-Object { [version]$_.Name } | Select-Object -Last 1
if (-not $sdk) { throw "Windows SDK not found under $kits (winget install --id Microsoft.WindowsSDK.10.0.26100 -e)" }
$v = $sdk.Name
$env:INCLUDE = "$($msvc.FullName)\include;$kits\Include\$v\ucrt;$kits\Include\$v\um;$kits\Include\$v\shared"
$env:LIB = "$($msvc.FullName)\lib\x64;$kits\Lib\$v\ucrt\x64;$kits\Lib\$v\um\x64"
$obj = Join-Path $env:TEMP 'overpressure_doors_build'; New-Item -ItemType Directory -Force $obj, $out | Out-Null
$src = @("$here\overpressure_doors.cpp")
& "$bin\cl.exe" /nologo /Zi "/Fd$obj\vc.pdb" /std:c++17 /O2 /W3 /EHsc /MT /utf-8 /DNDEBUG "/I$here" "/Fo$obj\\" /c @src
if ($LASTEXITCODE -ne 0) { throw "compile failed" }
$objs = @($src | ForEach-Object { Join-Path $obj ([IO.Path]::GetFileNameWithoutExtension($_) + '.obj') })
& "$bin\link.exe" /nologo /DLL /DEBUG /OPT:REF /OPT:ICF "/OUT:$out\overpressure_doors.dll" "/IMPLIB:$obj\overpressure_doors.lib" @objs user32.lib kernel32.lib
if ($LASTEXITCODE -ne 0) { throw "link failed" }
if ($NoInstall) { Get-Item "$out\overpressure_doors.dll" | Select-Object FullName, Length, LastWriteTime; return }
Remove-Item "$game\overpressure_doors.dll" -ErrorAction SilentlyContinue
& (Join-Path (Split-Path $here -Parent) 'shared\install_mod.ps1') -Name Overpressure_Doors -Dll "$out\overpressure_doors.dll" | Out-Null
& (Join-Path (Split-Path $here -Parent) 'shared\save_symbols.ps1') -Dll "$out\overpressure_doors.dll"
Get-Item "$modDir\native\overpressure_doors.dll" | Select-Object FullName, Length, LastWriteTime
