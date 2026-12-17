# Prompter

A browser teleprompter with a separate operator console and talent screen.

![The operator console mid-read, driven from a Stream Deck](console.png)

Three files, kept in the same folder:

- `teleprompter.html` — the whole app
- `prompter_server.py` — needed when the talent screen is a *different device*, or for Stream Deck control
- `Start Prompter.command` — double-click on the Mac to start the server and open the operator console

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

or double-click **Start Prompter.command**. It prints two addresses. Open the **talent screen** one on the iPad, the **operator** one on
your phone or laptop. Any number of controllers can be connected at once; they all stay in sync.

Turn on **Flip ↔** for a beam splitter. The program preview mirrors with it, so what you see on
the console is exactly what the talent is reading.

If a device does not connect on its own, type the printed address into the **Network** field on
the operator console and press **Link**.

Requires Python 3.7+. No pip install, standard library only.

A console that joins a running session — your phone, or the laptop page after a reload — picks
up the script, the look and the place where they are, and leaves a take that is rolling alone.

---

## Stream Deck, through Bitfocus Companion

With the server running, every operator function is a plain HTTP request, so Companion's
**Generic HTTP Requests** module can drive the console. Give each button a GET action:

```
http://localhost:8080/cmd/roll
http://localhost:8080/cmd/next_cue
http://localhost:8080/cmd/set_wpm=160
```

| Action | |
|---|---|
| `roll` | start scrolling — with the lead-in when you are at the top |
| `hold` | stop scrolling; also cancels a lead-in that is counting |
| `toggle` | roll / hold, like Space |
| `nudge_up` `nudge_down` | one line back / forward — `nudge_down=3` for three |
| `next_cue` `prev_cue` | next paragraph / back to the top of this one, then the one before |
| `top` | back to the top and hold |
| `faster` `slower` | 5 wpm — `faster=10` for 10 |
| `set_wpm=N` | pace to N words per minute, 40–400 |
| `font_up` `font_down` | 4 px — `font_up=8` for 8 |
| `mirror_toggle` | flip the talent screen left–right |
| `goto_cue=N` | jump to cue N — the numbers down the left of the cue list |

The value can also go after a slash (`/cmd/set_wpm/160`), in `?value=160`, or as the body of a
POST (`160` or `{"value":160}`). `play`, `pause`, `stop`, `next`, `prev`, `home` and `mirror`
work as aliases. `GET /cmd` lists everything.

**Which console runs the commands.** Exactly one, so nothing happens twice when the laptop and
your phone are both open. It is the console on the Mac itself (where Companion runs) — the
newest one if there are several — unless you click the **Deck** lamp in the top bar of another
console to take the commands there. The lamp is lit on the console that has them. Keep that
console's browser window open; it can be behind other windows.

**When a command cannot run, it says so.** Companion logs the failure, and the server's Terminal
window prints a line for every command:

| Reply | Meaning |
|---|---|
| `200` | done — the body has `"ok": true` and the new state |
| `400` | the value is missing or not a number |
| `404` | no such action |
| `409` | the console refused, with the reason in `error` — e.g. `There is no cue 9 — this script has 6` |
| `503` | no operator console is connected |
| `504` | the console did not answer within 2.5 s — its tab is closed, asleep, or frozen |

**Button feedback.** `GET /cmd/state` returns flat JSON that you can poll for button text and colours:

```json
{"operator": true, "mode": "rolling", "playing": true, "leadin": false,
 "position": 1207, "progress": 62.9, "wpm": 150, "cue": 5, "cues": 6,
 "cue_text": "Cue five. Please join me…", "section": "Close",
 "elapsed": "0:27", "remaining": "0:16", "length": "0:43",
 "font": 56, "mirror": false, "script": "Keynote intro", "operators": 1, "displays": 1}
```

`mode` is one of `rolling`, `lead-in`, `held`, `end` or `no operator`. A single value comes back
as plain text from `/cmd/state/<key>`, e.g. `/cmd/state/wpm` → `150`. The server works the state
out itself from the scroll anchor, so it stays live even when the console's tab is in the background.

**Importing an existing Companion page** (the Leaders Exchange config): check that each button's
URL is one of the paths above, with the same port. Anything else gets a `404` that lists the
action names, which tells you which buttons to edit.

**Starting it.** Double-click **Start Prompter.command**. It starts the server, opens the
operator console at `localhost`, and keeps running in that Terminal window; closing the window
stops it. Double-clicking it again while it runs just opens the console. For another port:
`PROMPTER_PORT=8081 "./Start Prompter.command"`.

The first time, macOS may refuse to open a file downloaded from the internet. On macOS 15
(Sequoia) and later, open **System Settings → Privacy & Security**, scroll down, and click
**Open Anyway** next to the message about `Start Prompter.command`. If it opens in a text editor
instead of Terminal, it has lost its executable flag:
`chmod +x "Start Prompter.command"` in Terminal fixes that.

---

## Script syntax

| You write | What happens |
|---|---|
| blank line | starts a new paragraph — every paragraph is a cue point you can jump to, numbered 01, 02, 03… in the cue list |
| `# Take 3` | section marker: small and dim for the talent, a divider in your cue list |
| `((watch the level))` | operator only — never reaches the talent's screen. A paragraph that is only a note is skipped on the talent's screen |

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
  the rendered height, so 145 wpm stays 145 wpm when you change the type size or the talent
  screen changes size — and the talent keeps their place in the line they were reading.
- **Scroll position is sent as an anchor plus a timestamp**, not as a stream of positions. Each
  screen runs its own animation from that anchor, so network latency does not cause drift or
  stutter, and a device that reconnects mid-take lands in exactly the right place.
- **The iPad screen is held awake** while it is the talent display.
- Clicking any paragraph in the cue list jumps there. **Pause on cue** is on by default, so a
  jump back for a retake also stops the scroll.
- **Hold during a lead-in cancels it**, from the keyboard, the Roll button or the Stream Deck.
