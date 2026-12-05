#!/bin/sh
# Lay out built plugins and their card files under OUT/RBDIR.
# Plugins that failed to build are simply absent.
#   tools/yp3/rocks.sh BUILD_DIR OUT_DIR [RBDIR]
# BUILD_DIR is a build of this source tree.
set -e
[ $# -ge 2 ] && [ $# -le 3 ] || {
    echo "usage: $0 BUILD_DIR OUT_DIR [RBDIR]" >&2; exit 2;
}
RB=$(cd "$(dirname "$0")/../.." && pwd)
B=$(realpath "$1")
OUT=$(realpath -m "$2")
RBDIR=${3:-.rockbox}
case "$RBDIR" in
    ""|.|..|../*|*/..|*/../*|/*) echo "rocks.sh: invalid RBDIR: $RBDIR" >&2; exit 2 ;;
esac
ROCKBOX=$OUT/$RBDIR
[ -d "$ROCKBOX" ] || { echo "rocks.sh: missing $ROCKBOX" >&2; exit 1; }
SRC=$RB/apps/plugins
rm -rf "$ROCKBOX/rocks" "$ROCKBOX/licenses"
mkdir -p "$ROCKBOX/rocks"
# Overlays: only the image viewer's decoders (they load into the plugin's
# own buffer); rockbox apps/plugins/SOURCES drops the other loader stubs.
for f in $(find "$B/apps/plugins" -name '*.rock' -o -path '*/imageviewer/*.ovl'); do
    n=$(basename "$f"); base=${n%.*}
    case "$base" in
        sgt-*) dir=games/sgt_puzzles ;;
        *) dir=$(sed -n "s/^$base,//p" "$SRC/CATEGORIES" | head -1) ;;
    esac
    [ -n "$dir" ] || dir=apps
    mkdir -p "$ROCKBOX/rocks/$dir"
    cp "$f" "$ROCKBOX/rocks/$dir/"
done
# Level sets next to their games, as tools/buildzip.pl does.
for lv in sokoban snake2; do
    if [ -f "$ROCKBOX/rocks/games/$lv.rock" ]; then
        cp "$SRC/$lv.levels" "$ROCKBOX/rocks/games/"
    fi
done
if [ -f "$ROCKBOX/rocks/demos/rock88.rock" ]; then
    cp "$SRC/rock88.r88" "$ROCKBOX/rocks/demos/"
fi
# Plugin subdirs list extra card files (licenses, game data) in CARDFILES:
# "<source> <destination under .rockbox/rocks>" per line; a source with a
# build/ prefix is a generated file in the build dir. Only for built dirs,
# or, with a third field naming a single-file plugin, when its .rock built.
for cf in "$SRC"/*/CARDFILES; do
    [ -f "$cf" ] || continue
    d=$(dirname "$cf"); name=$(basename "$d")
    built=$(find "$B/apps/plugins/$name" -name '*.rock' 2>/dev/null | head -1)
    grep -v '^#' "$cf" | while read -r from to rock; do
        [ -n "$from" ] || continue
        if [ -n "$rock" ]; then
            [ -f "$B/apps/plugins/$rock.rock" ] || continue
        else
            [ -n "$built" ] || continue
        fi
        case "$from" in
            build/*) from=$B/apps/plugins/$name/${from#build/} ;;
            *) from=$d/$from ;;
        esac
        to=$ROCKBOX/rocks/$to
        if [ -d "$from" ]; then          # a directory's contents merge into $to
            mkdir -p "$to"
            cp -r "$from/." "$to"
        elif [ -f "$from" ]; then
            mkdir -p "$(dirname "$to")"
            cp "$from" "$to"
        else
            echo "rocks.sh: $name: missing card file $from" >&2
        fi
    done
done
# Licence texts move to .rockbox/licenses/ (same paths): among the plugins a
# folder holding only them shows as an empty one. Drop folders left empty.
(cd "$ROCKBOX/rocks" &&
 find . -type f \( -iname 'licen[cs]e*' -o -iname 'notice*' -o -iname 'copying*' \
     -o -iname '*-by-*.txt' \) | while read -r f; do
    mkdir -p "$ROCKBOX/licenses/$(dirname "$f")"
    mv "$f" "$ROCKBOX/licenses/$f"
 done
 find . -mindepth 1 -type d -empty -delete)
# Rockbox's licence texts, as tools/buildzip.pl names them
mkdir -p "$ROCKBOX/docs"
for doc in COPYING LICENSES; do
    cp "$RB/docs/$doc" "$ROCKBOX/docs/$doc.txt"
done
# viewers.config lines name viewers/<plugin>; keep those that were built.
while IFS= read -r line; do
    p=$(echo "$line" | cut -d, -f2)
    if [ -f "$ROCKBOX/rocks/$p.rock" ]; then
        echo "$line"
    fi
done < "$SRC/viewers.config" > "$ROCKBOX/viewers.config"
echo "$(find "$ROCKBOX/rocks" -name '*.rock' | wc -l) plugins, $(du -sh "$ROCKBOX/rocks" | cut -f1) in $ROCKBOX/rocks;" \
     "$(find "$ROCKBOX/licenses" -type f 2>/dev/null | wc -l) licence texts in $ROCKBOX/licenses"
