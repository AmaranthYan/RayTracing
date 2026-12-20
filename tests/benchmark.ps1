# Time rendering and merging in x64 Release builds, excluding scene loading and PNG encoding.
param(
    [string[]]$Renderer = @((Join-Path $PSScriptRoot '..\x64\Release\RayTracer.exe')),
    [ValidateRange(1, 1000)][int]$Runs = 7,
    [ValidateRange(1, 2147483647)][int]$Samples = 32,
    [switch]$Raw
)

$ErrorActionPreference = 'Stop'
$builds = @($Renderer | ForEach-Object { (Resolve-Path -LiteralPath $_).Path })
$scenes = Join-Path $PSScriptRoot '..\assets\scenes'
$sizes = [ordered]@{ book1 = '192x128'; book3 = '160x160'; glossy = '160x160'; demo = '160x160' }
$output = Join-Path ([IO.Path]::GetTempPath()) ("tracer-bench-" + [guid]::NewGuid() + ".png")
$workerCount = $null
$depth = 16

try {
    # Pass zero warms up each scene. Rotate the starting build to balance ordering effects.
    $results = for ($run = 0; $run -le $Runs; ++$run) {
        foreach ($name in $sizes.Keys) {
            $scene = Join-Path $scenes "$name.scene"
            for ($i = 0; $i -lt $builds.Count; ++$i) {
                $exe = $builds[($run + $i) % $builds.Count]
                $log = & $exe $scene $output --resolution $sizes[$name] --samples $Samples --max-depth $depth
                if ($LASTEXITCODE -ne 0) { throw "Render failed for $name with $exe" }

                $count = $seconds = $null
                switch -Regex ($log) {
                    '^Rendering with (\d+) worker' { $count = [int]$Matches[1] }
                    '^render and merge (\S+) s$' { $seconds = [double]$Matches[1] }
                }
                if (!$count -or !$seconds) { throw "Missing benchmark data for $name with $exe" }
                if ($workerCount -and $workerCount -ne $count) { throw 'Worker count changed' }
                $workerCount = $count
                if ($run -eq 0) { continue }

                [pscustomobject]@{
                    Scene = $name
                    Run = $run
                    Workers = $count
                    Resolution = $sizes[$name]
                    Samples = $Samples
                    MaxDepth = $depth
                    Seconds = $seconds
                    Renderer = $exe
                }
            }
        }
    }
}
finally {
    if (Test-Path -LiteralPath $output) { Remove-Item -LiteralPath $output }
}

if ($Raw) { return $results }
foreach ($group in ($results | Group-Object Scene, Renderer)) {
    $times = @($group.Group.Seconds | Sort-Object)
    $middle = [int][math]::Floor($times.Count / 2)
    $median = ($times[$middle] + $times[$times.Count - 1 - $middle]) / 2
    $group.Group[0] | Select-Object Scene, Workers, Resolution, Samples, MaxDepth,
        @{Name='Runs'; Expression={ $Runs }}, @{Name='MedianSeconds'; Expression={ $median }}, Renderer
}
