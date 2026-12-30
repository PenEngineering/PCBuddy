#!/bin/bash
# Build PCBuddy.app with kicad-mac-builder and pack PCBuddy-<version>-<arch>.dmg in the current directory.
# Usage: macos.sh <arm64|x86_64> <version>      (needs Homebrew; run from anywhere in the source tree)
set -euo pipefail

arch=$1
version=$2
out=$PWD
src=$(git rev-parse --show-toplevel)
work=${RUNNER_TEMP:-$(mktemp -d)}
kmb=$work/kmb
kmb_commit=ed2b29d1614fc0965de5169eedacf933a9acf4cb

git init -q "$kmb"
git -C "$kmb" fetch -q --depth 1 https://gitlab.com/kicad/packaging/kicad-mac-builder.git "$kmb_commit"
git -C "$kmb" checkout -q FETCH_HEAD
cd "$kmb"

source ci/src/brew_deps.sh
# Intel builds many of these from source, where one download that times out fails the lot: a new run does what is missing
install_deps() { brew install "${BREW_DEPS[@]}" ccache; }
install_deps || install_deps || install_deps

# Homebrew's nng is 2.x, which dropped the API libs/kinng uses: build 1.x (static) in its place
brew uninstall --ignore-dependencies nng
git clone -q --depth 1 --branch v1.12.4 https://github.com/nanomsg/nng.git "$work/nng"
cmake -S "$work/nng" -B "$work/nng/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$(brew --prefix)" \
    -DNNG_TESTS=OFF -DNNG_TOOLS=OFF
cmake --build "$work/nng/build" --parallel
cmake --install "$work/nng/build"
ci/src/get-wrangle-bundle.sh
export PATH=$kmb/virtualenv/bin:$PATH

# Our CMake arguments, and REDISTRIBUTABLE so the bundle's libraries are made relocatable
perl -pi -e 's/^set\( KICAD_CMAKE_ARGS \$\{KICAD_CMAKE_ARGS\} -DCMAKE_BUILD_TYPE=.*\n/$&set(REDISTRIBUTABLE ON)
DECLARE_KMB_CMAKE_ARG("KICAD_CONFIG_DIR" pcbuddy)
DECLARE_KMB_CMAKE_ARG("KICAD_BUILD_QA_TESTS" OFF)
DECLARE_KMB_CMAKE_ARG("CMAKE_C_COMPILER_LAUNCHER" ccache)
DECLARE_KMB_CMAKE_ARG("CMAKE_CXX_COMPILER_LAUNCHER" ccache)
/' kicad-mac-builder/CMakeLists.txt
grep -q KICAD_CONFIG_DIR kicad-mac-builder/CMakeLists.txt

# The 3D models are gigabytes: leave them out
cat > kicad-mac-builder/packages3d.cmake <<'EOF'
set( packages3d_INSTALL_DIR ${CMAKE_BINARY_DIR}/no3d )
file( MAKE_DIRECTORY ${packages3d_INSTALL_DIR} )
add_custom_target( packages3d )
EOF

# Same library refs as appimage.sh
./build.py --arch="$arch" --kicad-source-dir "$src" --target kicad --build-type Release \
    --symbols-ref 63659d9742145fe38f5a04081971d3ca3944c313 \
    --footprints-ref eccfd9e53926f0d28096f0b80a9e49ecb21f19f5 \
    --templates-ref 3ed4538b0f965d821df63a5fffc4441e723cfe7f \
    --no-retry-failed-build --build-dir "$work/mac-build"

mkdir -p "$work/dmg"
app=$work/dmg/PCBuddy.app
ditto "$work/mac-build/kicad-dest/KiCad.app" "$app"
for key in CFBundleIdentifier:ai.pcbuddy.app CFBundleName:PCBuddy CFBundleDisplayName:PCBuddy; do
    /usr/libexec/PlistBuddy -c "Set :${key%%:*} ${key#*:}" "$app/Contents/Info.plist" ||
        /usr/libexec/PlistBuddy -c "Add :${key%%:*} string ${key#*:}" "$app/Contents/Info.plist"
done
codesign --force --deep -s - "$app"
ln -s /Applications "$work/dmg/Applications"
hdiutil create -volname PCBuddy -srcfolder "$work/dmg" -format UDZO "$out/PCBuddy-$version-$arch.dmg"
