param([switch]$BuildOnly)
$ErrorActionPreference = 'Stop'
$command = Get-Command g++.exe -ErrorAction SilentlyContinue
$compiler = if ($command) { $command.Source } else {
    Join-Path $env:ProgramFiles 'MWORKS/Syslab 2026b/Tools/SyslabCC/mingw64/bin/g++.exe'
}
if (!(Test-Path -LiteralPath $compiler)) { throw 'Install MinGW-w64 g++ (C++17) and add its bin directory to PATH.' }
$env:Path = (Split-Path $compiler) + ';' + $env:Path
$exe = Join-Path $PSScriptRoot 'GroundStation.exe'
& $compiler -std=c++17 -O2 -Wall -Wextra -static -mwindows (Join-Path $PSScriptRoot 'GroundStation.cpp') -o $exe -lgdiplus -lgdi32 -luser32
if ($LASTEXITCODE) { exit $LASTEXITCODE }
if (!$BuildOnly) { Start-Process -FilePath $exe -Wait }
