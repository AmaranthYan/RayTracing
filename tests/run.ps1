# Run from a Visual Studio Developer PowerShell with the C++ toolchain.
$ErrorActionPreference = 'Stop'
$source = (Resolve-Path (Join-Path $PSScriptRoot '..\source')).Path
$tests = Get-ChildItem -LiteralPath $PSScriptRoot -Filter '*.cpp' | ForEach-Object FullName
$inputs = Get-ChildItem -LiteralPath $source -Recurse -Filter '*.cpp' |
    Where-Object Name -ne 'main.cpp' | ForEach-Object FullName

function Assert-UsageError([string]$message, [string[]]$arguments) {
    # Windows PowerShell treats redirected stderr as an error record.
    $ErrorActionPreference = 'Continue'
    $diagnostic = & .\RayTracer.exe @arguments 2>&1 | Out-String
    if ($LASTEXITCODE -eq 0 -or $diagnostic -notlike "*$message*") {
        throw "Expected '$message' for RayTracer $arguments, got '$diagnostic'"
    }
}

$tempRoot = (Get-Item -LiteralPath $env:TEMP).FullName
$work = New-Item -ItemType Directory -Path (Join-Path $tempRoot ("RayTracing-" + [guid]::NewGuid()))
Push-Location -LiteralPath $work.FullName
try {
    $flags = @('/nologo', '/std:c++17', '/EHsc', '/MD', '/O2', '/DNDEBUG', '/permissive-', '/MP', '/I', $source)
    cl.exe @flags $tests $inputs /Fe:checks.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test compilation failed' }

    & .\checks.exe
    if ($LASTEXITCODE -ne 0) { throw 'Regression checks failed' }

    # Reuse the renderer objects and the small scene created by the sampling test.
    $objects = $inputs | ForEach-Object { [IO.Path]::GetFileNameWithoutExtension($_) + '.obj' }
    cl.exe @flags "$source\main.cpp" $objects /Fe:RayTracer.exe
    if ($LASTEXITCODE -ne 0) { throw 'Renderer compilation failed' }

    Assert-UsageError 'Missing scene file' @()
    Assert-UsageError 'Missing scene file' @('--check')
    Assert-UsageError 'Missing output file' @('samples.scene')
    Assert-UsageError 'Missing output file' @('samples.scene', '--samples', '1')
    Assert-UsageError 'Too many arguments' @('samples.scene', 'out.png', 'extra')
    Assert-UsageError 'Unknown option' @('samples.scene', 'out.png', '--sample', '2')
    Assert-UsageError 'Duplicate option' @('samples.scene', 'out.png', '--samples', '1', '--samples', '2')
    Assert-UsageError 'Missing value' @('samples.scene', 'out.png', '--resolution', '12')
    Assert-UsageError 'positive integers' @('samples.scene', 'out.png', '--resolution', '0x2')
    Assert-UsageError 'positive integers' @('samples.scene', 'out.png', '--resolution', '4x2x1')
    Assert-UsageError 'Invalid PNG dimensions' @('samples.scene', 'out.png', '--resolution', '65536x65536')
    Assert-UsageError 'positive integers' @('samples.scene', 'out.png', '--samples', '2147483648')
    Assert-UsageError 'positive integers' @('samples.scene', 'out.png', '--samples', '1.5')
    Assert-UsageError 'positive integers' @('samples.scene', 'out.png', '--max-depth', '-1')

    # A preview cannot supply missing settings or mask invalid values in the scene.
    $sample = Get-Content -LiteralPath samples.scene -Raw
    Set-Content -LiteralPath incomplete.scene -Encoding Ascii -Value ($sample -replace 'samples 7', '')
    Set-Content -LiteralPath bad-depth.scene -Encoding Ascii -Value ($sample -replace 'max_depth 3', 'max_depth 0')
    Assert-UsageError 'missing samples' @('--check', 'incomplete.scene', '--samples', '1')
    Assert-UsageError 'must be positive' @('--check', 'bad-depth.scene', '--max-depth', '2')

    $graph = & .\RayTracer.exe --check samples.scene --samples 2
    if ($LASTEXITCODE -ne 0 -or !($graph -match 'Render 13x9, 2 samples, depth 3')) { throw 'Partial override failed' }
    $graph = & .\RayTracer.exe --check samples.scene --resolution 64 48 --max-depth 6
    if ($LASTEXITCODE -ne 0 -or !($graph -match 'Render 64x48, 7 samples, depth 6')) { throw 'Preview check failed' }
    if (Get-ChildItem -Recurse -Filter '*.png') { throw 'Invalid arguments or --check created a PNG' }

    $outputFile = 'custom folder\sample image.png'
    $graph = & .\RayTracer.exe samples.scene $outputFile --max-depth 2 --samples 1 --resolution 17x5
    if ($LASTEXITCODE -ne 0 -or !($graph -match 'Render 17x5, 1 samples, depth 2')) { throw 'CLI render failed' }
    $bytes = [IO.File]::ReadAllBytes((Resolve-Path -LiteralPath $outputFile).Path)
    if ([BitConverter]::ToString($bytes, 0, 8) -ne '89-50-4E-47-0D-0A-1A-0A') { throw 'Invalid output PNG' }
    if ([BitConverter]::ToString($bytes, 16, 8) -ne '00-00-00-11-00-00-00-05') { throw 'Expected a 17x5 PNG' }
    $graph = & .\RayTracer.exe --check samples.scene
    if ($LASTEXITCODE -ne 0 -or !($graph -match 'Render 13x9, 7 samples, depth 3')) { throw 'Scene settings changed' }

    # Protect every input, including a nested prefab, a mesh, and a PNG texture
    # referenced through another name. All fixtures live in the test directory.
    $textured = $sample.Replace('Texture "white" : solid { color [1 1 1] }',
        'Texture "white" : image { file "custom folder/sample image.png" }')
    Set-Content -LiteralPath textured.scene -Encoding Ascii -Value $textured
    $inputsToProtect = @('instances.scene', 'parts\group.prefab', 'parts\panel.prefab',
        'parts\panel.obj', 'parts\..\parts\panel.obj', $outputFile)
    try {
        New-Item -ItemType HardLink -Path 'alias.png' -Target (Resolve-Path -LiteralPath $outputFile).Path | Out-Null
        $inputsToProtect += 'alias.png'
    }
    catch {
        Write-Warning "Cannot create a hard link in this test directory. Skipping only the hard-link case. $_"
    }
    foreach ($path in $inputsToProtect) {
        $scene = if ($path.EndsWith('.png')) { 'textured.scene' } else { 'instances.scene' }
        $before = (Get-FileHash -LiteralPath $path).Hash
        Assert-UsageError 'Output file conflicts with scene input' @($scene, $path)
        if ((Get-FileHash -LiteralPath $path).Hash -ne $before) { throw "Renderer modified $path" }
    }
    & .\RayTracer.exe samples.scene $outputFile --resolution 1x1 --samples 1 | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Replacing an unrelated output image failed' }
    Write-Output 'Command-line checks passed.'
}
finally {
    Pop-Location
    if ($work.Parent.FullName -eq $tempRoot -and $work.Name -like 'RayTracing-*') {
        Remove-Item -LiteralPath $work.FullName -Recurse -Force
    }
}
