#!/bin/sh
# The desktop entry sets the working directory to car/. Some Pi desktops
# reject a shortcut outright if its Exec program is missing from PATH.
set -eu
if command -v node >/dev/null 2>&1 && node -e 'process.exit(Number(process.versions.node.split(".")[0]) >= 18 ? 0 : 1)'; then
    exec node -e 'require("./monitor.js").launchDesktop()'
fi

# A live driver may use a Node installation outside the desktop's PATH.
target="$PWD/Car Monitor Demo.html"
if curl -fsS --noproxy '*' --max-time 2 http://127.0.0.1:8080/ 2>/dev/null | grep -q '<title>RC Lab · Car monitor</title>'; then
    target=http://127.0.0.1:8080
fi
for browser in chromium chromium-browser; do
    if command -v "$browser" >/dev/null 2>&1; then
        exec "$browser" --kiosk --no-first-run --no-default-browser-check \
            --disable-background-mode --user-data-dir="$HOME/.config/rc-lab-monitor" "$target"
    fi
done
exec xdg-open "$target"
