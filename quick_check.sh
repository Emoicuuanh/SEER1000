#!/bin/bash
# Quick version check
WS="/home/sangmeiko/seer_1000_ws"
echo "=== QUICK VERSION CHECK ==="
echo "Main: $(cd $WS && git branch --show-current) @ $(cd $WS && git rev-parse --short HEAD)"
echo ""
cd $WS && git submodule foreach --quiet 'printf "%-30s %s @ %s\n" "$(basename $PWD)" "$(git branch --show-current)" "$(git rev-parse --short HEAD)"' | column -t
echo ""
# Check modified
MODIFIED=$(cd $WS && git submodule foreach --quiet 'if [ -n "$(git status -s)" ]; then echo $(basename $PWD); fi')
if [ -n "$MODIFIED" ]; then
    echo "⚠ Modified submodules: $MODIFIED"
fi
# Check build
if [ -d "$WS/devel" ]; then
    echo "Build: $(stat -c %y $WS/devel/setup.bash | cut -d'.' -f1)"
fi
