#!/bin/sh
# The Pi file manager passes car/ for %k. Other desktops pass the full
# shortcut filename. The desktop entry handles both before starting this file.
set -eu
target="$PWD/Car Monitor.html"
if [ "$(curl -fsS --noproxy '*' --max-time 1 http://127.0.0.1:8080/live 2>/dev/null || true)" = rc-lab-controller ]; then
    target=http://127.0.0.1:8080
else
    test -r "$target"
fi
for browser in chromium chromium-browser; do
    if command -v "$browser" >/dev/null 2>&1; then
        set -- "$browser" --kiosk --no-first-run --no-default-browser-check \
            --disable-background-mode --user-data-dir="$HOME/.config/rc-lab-monitor"
        if [ "$target" = "$PWD/Car Monitor.html" ] && command -v python3 >/dev/null 2>&1; then
            python3 -B monitor/pi.py "$@" && exit 0
        fi
        "$@" "$target" && exit 0
    fi
done
exec xdg-open "$target"
