#!/bin/bash
# Package a built tree as PCBuddy-<version>-x86_64.AppImage in the current directory.
# Usage: appimage.sh <build dir> <version>      (Ubuntu 24.04)
set -euo pipefail

build=$(realpath "$1")
version=$2
out=$PWD
work=$(mktemp -d)
app=$work/AppDir

# Library refs shipped with this source; the source archive has to name them
declare -A libs=(
    [symbols]=63659d9742145fe38f5a04081971d3ca3944c313
    [footprints]=eccfd9e53926f0d28096f0b80a9e49ecb21f19f5
    [templates]=3ed4538b0f965d821df63a5fffc4441e723cfe7f
)
linuxdeploy_url=https://github.com/linuxdeploy/linuxdeploy/releases/download/1-alpha-20250213-2/linuxdeploy-x86_64.AppImage
gtk_plugin_url=https://raw.githubusercontent.com/linuxdeploy/linuxdeploy-plugin-gtk/7a3fbc31a9e5075073ff8790f26effbac5f84453/linuxdeploy-plugin-gtk.sh

DESTDIR=$app cmake --install "$build"

for lib in "${!libs[@]}"; do
    git init -q "$work/$lib"
    git -C "$work/$lib" fetch -q --depth 1 "https://gitlab.com/kicad/libraries/kicad-$lib.git" "${libs[$lib]}"
    git -C "$work/$lib" checkout -q FETCH_HEAD
    cmake -S "$work/$lib" -B "$work/$lib/build" -DCMAKE_INSTALL_PREFIX=/usr
    cmake --build "$work/$lib/build"
    DESTDIR=$app cmake --install "$work/$lib/build"
done

# KiCad looks for libraries in $APPDIR/share/kicad
mkdir -p "$app/share"
ln -s ../usr/share/kicad "$app/share/kicad"

# WebKitGTK starts its helper processes from a compiled-in /usr path: bundle them, make the path
# relative and run from $APPDIR/usr
multiarch=/usr/lib/x86_64-linux-gnu
mkdir -p "$app$multiarch"
cp -r "$multiarch/webkit2gtk-4.1" "$app$multiarch/"

wget -qO "$work/linuxdeploy" "$linuxdeploy_url"
wget -qO "$work/linuxdeploy-plugin-gtk.sh" "$gtk_plugin_url"
chmod +x "$work/linuxdeploy" "$work/linuxdeploy-plugin-gtk.sh"

mkdir -p "$app/apprun-hooks"
cat > "$app/apprun-hooks/pcbuddy.sh" <<'EOF'
export KICAD_STOCK_DATA_HOME="$APPDIR/usr/share/kicad"
cd "$APPDIR/usr"
EOF

# Everything dlopen'ed: kifaces, plugins, ngspice and the webkit helpers
deps=()
while IFS= read -r f; do
    deps+=( --deploy-deps-only "$f" )
done < <(find "$app/usr/bin" "$app/usr/lib" -type f \( -name '*.kiface' -o -name '*.so*' -o -name 'WebKit*Process' \))

export APPIMAGE_EXTRACT_AND_RUN=1
export PATH=$work:$PATH
export LD_LIBRARY_PATH=$app/usr/lib:$app$multiarch
export OUTPUT="$out/PCBuddy-$version-x86_64.AppImage"
export DEPLOY_GTK_VERSION=3

"$work/linuxdeploy" --appdir "$app" --plugin gtk "${deps[@]}" \
    --library "$multiarch/libngspice.so.0" \
    --executable "$app/usr/bin/kicad" \
    --desktop-file "$app/usr/share/applications/org.kicad.kicad.desktop" \
    --icon-file "$app/usr/share/icons/hicolor/scalable/apps/kicad.svg"

find "$app/usr/lib" -name 'libwebkit2gtk-4.1.so*' -type f -exec sed -i 's|/usr/lib/x86_64-linux-gnu/webkit2gtk-4.1|././/lib/x86_64-linux-gnu/webkit2gtk-4.1|g' {} +

"$work/linuxdeploy" --appdir "$app" --output appimage
