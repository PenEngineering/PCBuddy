# Build PCBuddy and pack PCBuddy-<version>-x64.exe in the current directory.
# Usage: windows.ps1 -Version <version>      (from a VS x64 developer shell, VCPKG_ROOT set)
param([Parameter(Mandatory)][string]$Version)

$ErrorActionPreference = 'Stop'
$src = (git rev-parse --show-toplevel)
$out = (Get-Location).Path
$build = "$src/build"
$stage = "$build/stage"

function Check { if ($LASTEXITCODE) { throw "failed with exit code $LASTEXITCODE" } }

cmake -S $src -B $build -G Ninja -Wno-dev -DCMAKE_BUILD_TYPE=Release `
    "-DCMAKE_TOOLCHAIN_FILE=$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake" `
    "-DVCPKG_OVERLAY_TRIPLETS=$src/tools/custom_vcpkg_triplets" `
    "-DCMAKE_INSTALL_PREFIX=$stage" `
    -DCMAKE_C_COMPILER=cl -DCMAKE_CXX_COMPILER=cl `
    -DKICAD_USE_PCH=OFF -DKICAD_BUILD_I18N=OFF -DKICAD_BUILD_QA_TESTS=OFF `
    -DKICAD_WIN32_DPI_AWARE=ON -DKICAD_CONFIG_DIR=pcbuddy
Check
cmake --build $build -- -k 0; Check   # report every compile error, not just the first
cmake --install $build; Check

# Runtime files from vcpkg
$deps = "$build/vcpkg_installed/x64-windows"
Copy-Item "$deps/bin/*.dll" "$stage/bin" -Force
Copy-Item "$deps/etc" $stage -Recurse -Force
New-Item -ItemType Directory -Force "$stage/lib", "$stage/share" | Out-Null
Copy-Item "$deps/lib/ngspice" "$stage/lib" -Recurse -Force
# ngspice looks for the code models without the "64" they are built with
Get-ChildItem "$stage/lib/ngspice" -Filter *64.cm | Rename-Item -NewName { $_.Name -replace '64\.cm$', '.cm' }
Copy-Item "$deps/share/locale" "$stage/share" -Recurse -Force
Copy-Item "$deps/tools/python3/*" "$stage/bin" -Recurse -Force
Copy-Item "$env:VCToolsRedistDir/x64/Microsoft.VC*.CRT/*.dll" "$stage/bin" -Force

# Same library refs as appimage.sh
$libs = @{
    symbols    = '63659d9742145fe38f5a04081971d3ca3944c313'
    footprints = 'eccfd9e53926f0d28096f0b80a9e49ecb21f19f5'
    templates  = '3ed4538b0f965d821df63a5fffc4441e723cfe7f'
}

# The symbol libraries are packed by a Python script that needs kicad-cli
$env:PATH = "$stage/bin;$env:PATH"
$env:PYTHONUTF8 = '1'   # the script writes the libraries in the ANSI code page otherwise
foreach ($lib in $libs.Keys) {
    $dir = "$build/libs/$lib"
    git init -q $dir; Check
    git -C $dir fetch -q --depth 1 "https://gitlab.com/kicad/libraries/kicad-$lib.git" $libs[$lib]; Check
    git -C $dir checkout -q FETCH_HEAD; Check
    cmake -S $dir -B "$dir/build" -G Ninja "-DCMAKE_INSTALL_PREFIX=$stage"; Check
    cmake --build "$dir/build"; Check
    cmake --install "$dir/build"; Check
}

& makensis "/DVERSION=$Version" "/DSTAGE=$((Resolve-Path $stage).Path)" "/DOUTFILE=$out\PCBuddy-$Version-x64.exe" `
    "$src/tools/pcbuddy/installer.nsi"
Check
