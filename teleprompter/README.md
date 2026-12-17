# Wi-Fi Teleprompter

Write and cue scripts on the **MacBook**, show them on the **iPad** under the beam-splitter glass, and run every take from your **iPhone** mounted on the tripod. All three stay in sync over Wi-Fi, with no app installs and no internet connection.

```
 MacBook (editor + server)          iPad (prompter display)         iPhone (remote)
 ┌───────────────────────┐          ┌──────────────────────┐        ┌──────────────┐
 │ write / import script │  Wi-Fi   │  mirrored, scrolling │        │  ▶  PLAY     │
 │ add cue points        │ ───────▶ │  text for the glass  │ ◀───── │  ↺  Retake   │
 │ live preview, settings│          │                      │        │  − 150 wpm + │
 └───────────────────────┘          └──────────────────────┘        └──────────────┘
```

**Why it's smoother on set**

- **One-tap Retake.** Jumps back to the exact line where you last pressed Play, and waits. No finger-scrolling on the iPad.
- **Big one-handed buttons** on the phone: Play/Pause, slower/faster, previous/next cue, one line back/forward. Each button reacts the moment you touch it.
- **Live mini view** on the phone shows what the talent sees. Drag it to scroll; tap a line to jump there.
- **Cue points.** Jump straight to any section. Optionally **stop at each cue**, so the prompter pauses by itself at the end of every section.
- **3-2-1 countdown** on the prompter after you press Play (optional), so you can hit record first.
- **Live edits.** Change a line on the Mac mid-shoot and the prompter updates instantly, keeping the talent on the same words. Text size changes keep their place too.
- **Speed in words per minute**, with time left in the section and in the script.
- **Bluetooth clickers and foot pedals work.** They send keyboard keys, which the prompter understands.
- **Lock button** on the remote so a bump can't stop a take.

---

## 1. One-time setup on the MacBook

1. **Install Node.js** (free): download the **LTS** installer from <https://nodejs.org> and run it.
2. **Get this folder** onto the Mac. Download the repository as a ZIP from GitHub (green **Code** button → **Download ZIP**), unzip it, and move the `teleprompter` folder somewhere permanent, like Documents.
3. **Double-click `Start Teleprompter.command`.**
   - The first time, macOS may say it can't verify the developer. Open **System Settings → Privacy & Security**, scroll down and click **Open Anyway**. (On macOS 14 and earlier you can instead **right-click the file → Open → Open**.) You only do this once.
   - If macOS asks whether **node** may accept incoming network connections, click **Allow**. The iPad and iPhone need this to connect.
4. The editor opens in your browser. A Terminal window shows the addresses. **Leave that window open** while you shoot.

> Prefer Terminal? `cd` into the folder and run `npm start` (or `node server.js`).

## 2. Connect the iPad and iPhone

1. Put both on the **same Wi-Fi network as the Mac**.
2. In the editor, click **Connect iPad & iPhone**. Scan the left code with the iPad and the right one with the iPhone.
3. On each device, in Safari tap **Share → Add to Home Screen**. From now on, open **Prompter** (iPad) and **Remote** (iPhone) from the home screen like apps, full screen with no browser bars.
4. Set **Auto-Lock → Never** on both (Settings → Display & Brightness) for the shoot. The pages also try to keep the screen on by themselves, but this setting is the guarantee.
5. On the iPad, tap **Start prompter**, then mount it in the rig. The text is mirrored for the glass. You can turn mirroring off in the editor if you need to.

The addresses stay the same as long as the Mac's network doesn't change. The editor's address menu also offers the Mac's `.local` name, which keeps working on any network.

## 3. Writing scripts

Paste or type into the editor, or drag `.txt` files onto it to import them. Everything saves automatically.

| You type | The talent sees |
|---|---|
| `# Intro` (hash, space, name) | A **cue point**: a small section label, and a jump target on the remote |
| `[smile, beat]` | A **note** in blue italics. Not counted as words; can be hidden |
| `*really*` | **Emphasis**, highlighted and underlined |
| A blank line | A short pause gap |

Useful editor buttons:

- **Add cue** inserts a cue point at the cursor.
- **Prompt from cursor** (⌘↵) moves the prompter to the line you're on. Use it when the director says "pick it up from *…*".
- **Scroll over the live preview** with the trackpad to move the prompter; **click a line** to jump there.

## 4. On set: the remote

| Button | What it does |
|---|---|
| **Play / Pause** | Starts or stops scrolling (after the countdown, if it's on) |
| **Retake** | Back to where Play was last pressed, paused and ready |
| **Prev cue / Next cue** | Jump to the start of the previous/next section, paused. Prev goes to the start of the current section first |
| **− / +** | Slower / faster in steps of 5 wpm. Hold to change quickly |
| **Line back / Line on** | Nudge one line. Hold to keep moving |
| **Mini view** | Drag to scroll (works while playing). Tap a line to jump (when paused) |
| **Progress bar** | Tap to jump (when paused). Yellow marks are cues |
| 🔒 | Locks the buttons. Press and hold the panel to unlock |
| ⚙ | Switch script, text size, countdown, stop at each cue, mirroring |

### Keyboard, clickers and foot pedals

These work on the Mac and on the iPad. Pair a Bluetooth presentation clicker or page-turner pedal with either one.

| Key | Action |
|---|---|
| Space · K · Page Down · B · . | Play / pause |
| R · Page Up | Retake |
| ↑ / ↓ | One line back / forward |
| ← / → | Slower / faster |
| [ / ] | Previous / next cue |
| Home | Back to the top |
| F | Full screen (prompter) |

On a typical two-button clicker, **forward = play/pause** and **back = retake**.

## 5. Mounting the phone

You don't need anything custom. These off-the-shelf parts work on most tripods:

- A **smartphone clamp with a 1/4"-20 thread** (any "phone tripod mount").
- A **small ball head** or short **articulating arm** with 1/4"-20 threads, to angle the screen toward you.
- A **super clamp / crab clamp** to grab the tripod's **pan handle**, a leg or the center column. Or use a **cold-shoe adapter** if the rig has a free shoe.

On the pan handle, the phone sits right where your hand already is and moves with the camera. On a leg, it stays put while you pan.

## 6. Network tips

- All devices must be on the **same network**. Office and guest Wi-Fi sometimes block devices from talking to each other ("client isolation"). If the iPad can't load the page, that's the likely cause.
- **Most reliable:** a small **travel router** dedicated to the rig. It doesn't need internet. Plug it in, join all three devices to it, done.
- **No router?** Turn on the iPhone's **Personal Hotspot** and join the Mac and iPad to it. This usually works; if the pages don't load, use a travel router.
- Everything stays on your local network. Nothing is sent to the internet. Anyone on the same network who knows the address can open the pages, so use a private network for confidential scripts.

## Troubleshooting

| Problem | Fix |
|---|---|
| iPad/iPhone can't open the page | Same Wi-Fi as the Mac? Terminal window still open? Allowed incoming connections for node? (System Settings → Network → Firewall → Options.) Try the other address in the editor's address menu |
| Remote says "No prompter open" | Open the prompter on the iPad and tap Start prompter |
| Red dot in the prompter's corner | The iPad lost the Mac. It keeps scrolling at the last speed and reconnects by itself |
| Screen dims during a take | Set Auto-Lock → Never on that device |
| "Port 7070 is already in use" | The teleprompter is already running in another Terminal window. Use that one, or start with `PORT=7071 node server.js` |
| Text is backwards on the Mac preview | That's the **Mirrored** switch above the preview. It's only for checking what the glass shows |

## Files

- `server.js`: the server. Plain Node.js, no npm packages needed.
- `public/`: the pages (`editor`, `prompter`, `remote`) and their scripts.
- `data/library.json`: your scripts and settings, created on first run. Back it up to keep your scripts.
- `npm test`: runs the test suite (needs Node 22+).

Third-party code: QR codes are drawn with [qrcode-generator](https://github.com/kazuhikoarase/qrcode-generator) by Kazuhiko Arase (MIT), in `public/js/vendor/qrcode.js`.
