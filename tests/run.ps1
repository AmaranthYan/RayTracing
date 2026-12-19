# Run from a Visual Studio Developer PowerShell with the C++ toolchain.
$ErrorActionPreference = 'Stop'
$source = (Resolve-Path (Join-Path $PSScriptRoot '..\source')).Path
$test = Join-Path $PSScriptRoot 'regression.cpp'
$inputs = Get-ChildItem -LiteralPath $source -Recurse -Filter '*.cpp' |
    Where-Object Name -ne 'main.cpp' | ForEach-Object FullName

$tempRoot = (Get-Item -LiteralPath $env:TEMP).FullName
$work = New-Item -ItemType Directory -Path (Join-Path $tempRoot ("RayTracing-" + [guid]::NewGuid()))
Push-Location -LiteralPath $work.FullName
try {
    cl.exe /nologo /EHsc /MD /O2 /DNDEBUG /permissive- /MP /I $source $test $inputs /Fe:checks.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test compilation failed' }

    & .\checks.exe
    if ($LASTEXITCODE -ne 0) { throw 'Regression checks failed' }
}
finally {
    Pop-Location
    if ($work.Parent.FullName -eq $tempRoot -and $work.Name -like 'RayTracing-*') {
        Remove-Item -LiteralPath $work.FullName -Recurse -Force
    }
}
