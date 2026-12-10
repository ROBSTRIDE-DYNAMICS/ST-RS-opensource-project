$ErrorActionPreference = 'Stop'

function Find-BuildTool([string]$Name, [string]$Bundle) {
    $command = Get-Command "$Name.exe" -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1
    if ($command) {
        return $command.Source
    }

    $bundleRoot = Join-Path $env:LOCALAPPDATA "STM32Cube/bundles/$Bundle"
    $versions = Get-ChildItem -LiteralPath $bundleRoot -Directory -ErrorAction SilentlyContinue |
        Sort-Object { [version](($_.Name -split '[-+]')[0]) }, Name -Descending
    foreach ($version in $versions) {
        $tool = Join-Path $version.FullName "bin/$Name.exe"
        if (Test-Path -LiteralPath $tool -PathType Leaf) {
            return $tool
        }
    }
    throw "$Name.exe not found. Install its STM32CubeIDE bundle or add it to PATH."
}

try {
    $cmake = Find-BuildTool cmake cmake
    $ninja = Find-BuildTool ninja ninja
    $projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
    Push-Location $projectRoot
    try {
        $configureArgs = @('--preset', 'r00-debug', "-DCMAKE_MAKE_PROGRAM=$ninja")
        $cache = 'build/debug/CMakeCache.txt'
        if (Test-Path -LiteralPath $cache) {
            $source = $projectRoot.Replace('\', '/')
            $cachedSource = Select-String -LiteralPath $cache -Pattern '^CMAKE_HOME_DIRECTORY:INTERNAL=(.*)$' -Encoding UTF8
            $cachedCompiler = Select-String -LiteralPath $cache -Pattern '^CMAKE_C_COMPILER:[^=]+=(.*)$' -Encoding UTF8
            if (-not $cachedSource -or $cachedSource.Matches[0].Groups[1].Value -ne $source -or
                -not $cachedCompiler -or -not (Test-Path -LiteralPath $cachedCompiler.Matches[0].Groups[1].Value)) {
                $configureArgs += '--fresh'
            }
        }

        & $cmake @configureArgs
        if ($LASTEXITCODE -ne 0) {
            exit $LASTEXITCODE
        }

        & $cmake --build --preset r00-debug
        exit $LASTEXITCODE
    } finally {
        Pop-Location
    }
} catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    exit 1
}
