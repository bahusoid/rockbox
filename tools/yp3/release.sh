#!/bin/sh
# Package an already-built YP3 flash image and Rockbox card tree for rockslop.
# Invoked by make yp3-package; it does not configure or compile the build.
#   release.sh BUILD_DIR RBDIR BOARD VERSION
set -e

die() { echo "release.sh: $*" >&2; exit 1; }
[ $# -eq 4 ] || die "usage: $0 BUILD_DIR RBDIR BOARD VERSION"
TREE=$(cd "$(dirname "$0")/../.." && pwd)
B=$(cd "$1" && pwd)
RBDIR=${2#/}
BOARD=$3
VERSION=$4
case "$RBDIR" in
    ""|.|..|../*|*/..|*/../*|/*) die "invalid Rockbox directory '$2'" ;;
esac
case "$BOARD" in
    *[!A-Za-z0-9._+-]*|"") die "bad YP3 board '$BOARD'" ;;
esac
case "$VERSION" in
    *[!A-Za-z0-9._+-]*|"") die "bad version '$VERSION'" ;;
esac
case "${YP3_PACKAGE_FAST:-}" in
    1) set -- --fast ;;
    ""|0) set -- ;;
    *) die "YP3_PACKAGE_FAST must be 0 or 1" ;;
esac

[ -f "$B/rockbox.yp3" ] || die "missing $B/rockbox.yp3; run make first"
[ -f "$B/rockbox-full.tar" ] || die "missing $B/rockbox-full.tar"
STAGE=$(mktemp -d "$B/.yp3-package.XXXXXXXX")
trap 'rm -rf "$STAGE"' EXIT
trap 'exit 1' HUP INT TERM
CARD=$STAGE/card
RB=$CARD/$RBDIR
mkdir -p "$CARD"
tar -xf "$B/rockbox-full.tar" -C "$CARD"
[ -d "$RB" ] || die "card archive has no $RBDIR directory"
rm -f "$RB/rockbox.yp3"
"$TREE/tools/yp3/rocks.sh" "$B" "$CARD" "$RBDIR"
tar -xf "$B/rockbox-full.tar" -C "$CARD" --skip-old-files \
    --exclude='*.rock' --exclude='*.ovl' "$RBDIR/rocks"

if [ -n "${YP3_ASSETS:-}" ]; then
    case "$YP3_ASSETS" in
        http://*|https://*|file://*)
            [ -n "${YP3_ASSETS_SHA256:-}" ] || die "set YP3_ASSETS_SHA256 for $YP3_ASSETS"
            curl -fsSL -o "$STAGE/assets.tar.xz" "$YP3_ASSETS"
            printf '%s  %s\n' "$YP3_ASSETS_SHA256" "$STAGE/assets.tar.xz" |
                sha256sum -c --status || die "assets: sha256 mismatch"
            mkdir -p "$STAGE/assets"
            tar -xJf "$STAGE/assets.tar.xz" -C "$STAGE/assets"
            A=$STAGE/assets ;;
        *)
            if [ -d "$YP3_ASSETS" ]; then
                A=$(cd "$YP3_ASSETS" && pwd)
            elif [ -f "$YP3_ASSETS" ]; then
                mkdir -p "$STAGE/assets"
                tar -xJf "$YP3_ASSETS" -C "$STAGE/assets"
                A=$STAGE/assets
            else
                die "assets not found: $YP3_ASSETS"
            fi ;;
    esac
    added=
    if [ -e "$A/themes/.rockbox" ]; then
        [ -d "$A/themes/.rockbox" ] || die "assets: themes/.rockbox is not a directory"
        cp -R "$A/themes/.rockbox/." "$RB/"
        added="$added themes"
    fi
    for model in rockgpt-C2-3k.llm draft-D0kd.llm; do
        if [ -e "$A/$model" ]; then
            [ -f "$A/$model" ] || die "assets: $model is not a file"
            mkdir -p "$RB/rocks/apps"
            case "$model" in
                rockgpt-C2-3k.llm) dest=rockgpt.llm ;;
                draft-D0kd.llm) dest=rockgpt-draft.llm ;;
            esac
            cp "$A/$model" "$RB/rocks/apps/$dest"
            added="$added $model"
        fi
    done
    [ -n "$added" ] || die "assets: no supported themes or models in $A"
    echo "Added optional assets:$added"
fi

PKG=rockbox-yp3-$BOARD-$VERSION.tar.xz
python3 "$TREE/tools/yp3/mkpkg.py" yp3 --bin "$B/rockbox.yp3" \
    --board "$BOARD" --card "$CARD" --rbdir "$RBDIR" \
    --version "$VERSION" --title "Rockbox for the YP3" "$@" -o "$B/$PKG"
(cd "$B" && sha256sum "$PKG" > "$PKG.sha256" && cat "$PKG.sha256")
