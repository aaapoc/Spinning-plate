#!/bin/bash
# Prompter — double-click to start the server and open the operator console.
#
# Keeps running in this Terminal window. Close the window (or press Ctrl-C)
# to stop it. Companion talks to http://localhost:8080/cmd/... while it runs.
#
# Another port:  PROMPTER_PORT=8081 "./Start Prompter.command"

cd "$(dirname "$0")" || exit 1
PORT="${PROMPTER_PORT:-8080}"
CONSOLE="http://localhost:$PORT/?role=operator"

say_and_wait() {
  echo ""
  echo "  $1"
  echo ""
  read -r -n 1 -p "  Press any key to close this window. " _
  echo ""
  exit 1
}

# Already running (launched twice, or started by hand)? Just open the console.
if curl -fsS -m 1 "http://127.0.0.1:$PORT/sync/hello" >/dev/null 2>&1; then
  echo ""
  echo "  Prompter is already running on port $PORT. Opening the operator console."
  open "$CONSOLE"
  exit 0
fi

[ -f prompter_server.py ] || say_and_wait "prompter_server.py is not next to this file. Keep the three files in one folder."
[ -f teleprompter.html ] || say_and_wait "teleprompter.html is not next to this file. Keep the three files in one folder."

# Python 3.7+: Apple's (from the Command Line Tools), Homebrew's, or python.org's.
PY=""
for c in python3 /opt/homebrew/bin/python3 /usr/local/bin/python3 /usr/bin/python3; do
  if command -v "$c" >/dev/null 2>&1 &&
     "$c" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 7) else 1)' >/dev/null 2>&1; then
    PY="$c"
    break
  fi
done
if [ -z "$PY" ]; then
  say_and_wait "Python 3 is needed. If macOS offered to install the Command Line Tools, click Install,
  then double-click this file again. Or install Python from python.org."
fi

# Open the console as soon as the server answers.
(
  for _ in $(seq 1 50); do
    if curl -fsS -m 1 "http://127.0.0.1:$PORT/sync/hello" >/dev/null 2>&1; then
      open "$CONSOLE"
      exit 0
    fi
    sleep 0.2
  done
) &

"$PY" prompter_server.py --port "$PORT"
status=$?
[ $status -eq 0 ] || say_and_wait "The server stopped (exit $status). See the message above."
