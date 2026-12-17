#!/bin/bash
# Double-click this file in Finder to start the teleprompter.
# The editor opens in your browser. Keep this Terminal window open while you shoot.

cd "$(dirname "$0")" || exit 1

# Finder doesn't load your shell profile, so look in the usual Node.js places.
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
if ! command -v node >/dev/null 2>&1 && [ -s "$HOME/.nvm/nvm.sh" ]; then
  # shellcheck disable=SC1091
  . "$HOME/.nvm/nvm.sh" >/dev/null 2>&1
fi

if ! command -v node >/dev/null 2>&1; then
  echo ""
  echo "  Node.js isn't installed yet."
  echo "  Install the LTS version from https://nodejs.org (one time only),"
  echo "  then double-click 'Start Teleprompter' again."
  echo ""
  open "https://nodejs.org/en/download"
  read -n 1 -s -r -p "  Press any key to close this window."
  exit 1
fi

node server.js --open
