# Prompter

A browser teleprompter with a separate operator console and talent screen.

Two files, kept in the same folder:

- `teleprompter.html` — the whole app
- `prompter_server.py` — optional, only needed when the talent screen is a *different device*

---

## Voice-over booth — one machine, two screens

Nothing to install.

1. Open `teleprompter.html` in Chrome on the MacBook.
2. Choose **Open the operator console**.
3. Paste the script, press **Load into prompter**.
4. Press **Open talent screen**, drag that window onto the booth monitor, press **F** for full screen.

The two windows stay locked together with no network involved. Move the mouse off the booth
window and the cursor hides itself; press **C** there if you ever want it back.

---

## Camera rig, or any second device

When the talent screen is an iPad in a beam-splitter hood — or you want to run the scroll from
your phone while standing beside the camera — put both devices on the same WiFi and run:

```bash
python3 prompter_server.py
```

It prints two addresses. Open the **talent screen** one on the iPad, the **operator** one on
your phone or laptop. Any number of controllers can be connected at once; they all stay in sync.

Turn on **Flip ↔** for a beam splitter. The program preview mirrors with it, so what you see on
the console is exactly what the talent is reading.

If a device does not connect on its own, type the printed address into the **Network** field on
the operator console and press **Link**.

Requires Python 3.7+. No pip install, standard library only.

---

## Script syntax

| You write | What happens |
|---|---|
| blank line | starts a new paragraph — every paragraph is a cue point you can jump to |
| `# Take 3` | section marker: small and dim for the talent, a divider in your cue list |
| `((watch the level))` | operator only — never reaches the talent's screen |

Plain text, Markdown and RTF files all open. Scripts you load are kept in the browser and listed
under **Scripts**, with JSON export if you want to move them between machines.

---

## Keyboard, on the operator console

| Key | |
|---|---|
| `Space` | roll / hold |
| `↑` `↓` | nudge one line — Shift for three |
| `←` `→` | slower / faster |
| `J` `K` | previous / next paragraph |
| `[` `]` | text size |
| `M` | mirror |
| `Home` | back to the top |

---

## Notes

- **Pace is set in words per minute**, not pixels. The app measures the real word count against
  the rendered height, so 145 wpm stays 145 wpm when you change the type size.
- **Scroll position is sent as an anchor plus a timestamp**, not as a stream of positions. Each
  screen runs its own animation from that anchor, so network latency does not cause drift or
  stutter, and a device that reconnects mid-take lands in exactly the right place.
- **The iPad screen is held awake** while it is the talent display.
- Clicking any paragraph in the cue list jumps there. **Pause on cue** is on by default, so a
  jump back for a retake also stops the scroll.
