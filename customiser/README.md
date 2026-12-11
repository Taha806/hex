# Hex Customiser

A free, open-source app (macOS, Windows, Linux) for customising a **physical** Hex over his USB-C cable: every
setting, live, with a preview of his eyes. It's separate from the paid desktop Hex app and needs no licence.

## Use it

1. Plug Hex into the computer with a USB-C cable (a data cable, not a charge-only one).
2. Open Hex Customiser. He's found by himself; the dot top-right goes green with his port.
   Only one program can use his port at a time: quit the Hex Mac app or any serial monitor first (the app tells you
   if the port is busy).
3. Change anything. Each change goes straight to him and he keeps it (it's saved on the board).

- **Look, Personality, Senses, Clock, Sound**: every setting from the engine's table (`core/src/pet_params.h`).
  The preview on the right morphs as you go; double-click a slider's name to reset it.
- **roll new eyes**: he rolls his own new look; the preview follows.
- **sync clock**: sets his time, this computer's time zone (as a POSIX rule, so he follows summer time) and its
  12/24-hour setting.
- **mute**, **battery** (he shows it on his screen), and his mood, battery and days together under the preview.
- **Clock tab**: a timer, and voice commands typed instead of said ("set an alarm for 7", "my alarms").

## Animate

The **Animate** tab (top) is where you make him move your way:

- **Your animations**: poses on a timeline. Pick a pose card and drag the handles on his eyes (lids, size, tilt, pupils,
  his head at the bottom), or use *Fine tune*. Click the strip between two poses for the curve between them (presets
  or drag the Bézier handles). Add actions (blink, bounce, buzz, sparkles, sounds…) at the playhead. Space plays.
- **His animations**: every one of his (idles, waking, poking, charging…). Change anything and your version replaces
  his on the board (only yours is stored); *reset to his own* puts his back. **His faces** can be redone the same way.
- **Reactions**: “when poked, he plays Boop instead of his own”, with chance, cooldown, awake/asleep and time of day.
- **Idles**: turn each of his idles up, down or off, and add your animations to what he does when left alone.

Everything is sent to Hex as you work (a small “Hex pack”, `core/src/pet_custom.h`) and kept in his own flash, so it
lasts through power-offs and factory resets. *Try on Hex* plays the open animation on him. Export/import saves your
work to a `.hexpack` file. Needs firmware with Hex packs (protocol 2; 3 for scrubbing the timeline on him).

## Build it

Needs Node 22+ and Rust (rustup). On Linux also: `libwebkit2gtk-4.1-dev libudev-dev librsvg2-dev patchelf`.

```bash
npm install
npm run dev        # run it
npm run build      # installers in src-tauri/target/release/bundle/
```

CI (`.github/workflows/customiser.yml` at the top of the repo) builds the macOS (universal), Windows (NSIS) and
Linux (AppImage, deb) installers. Pushing a `customiser-v*` tag publishes them as a GitHub release with
`latest.json`; installed copies check it at launch and offer *update to …* in the header. Updates are signed with the
updater key: its public half is in `src-tauri/tauri.conf.json`, the private half is the `TAURI_SIGNING_PRIVATE_KEY`
secret. Bump the version in `tauri.conf.json` and `Cargo.toml` before tagging.

The page can also be worked on in a browser with a pretend Hex: serve this folder
(`python3 -m http.server -d .`) and open `dev/index.html` (`?offline` for no Hex).

## How it talks to him

115200 baud, one command per line (`firmware/main/link.h`, `firmware/main/wallclock.h`). His answers start with
`@hex `; his log shares the port and is filtered out (the Clock tab shows the lines about clocks, alarms and timers).

| command | answer |
| --- | --- |
| `hello` | `@hex hello <protocol> <count> Hex` (how the app knows it's him) |
| `get` | `@hex p <key> <value>` for every setting, then `@hex end` |
| `set <key> <value>` | `@hex ok <key> <value>` (as applied) |
| `state` | `@hex state mood=… asleep=… battery=… plugged=… muted=…` |
| `roll`, `battery`, `mute 0\|1` | `@hex ok …` |
| `time <unix> <POSIX TZ> [12\|24]` | log: `clock set …` |
| `timer <min>`, `say <words>` | log lines |

The port is opened without resetting the board (RTS released before DTR). Ports are matched by Espressif's USB
vendor id (0x303A), or `usbmodem`/`ttyACM` names.

## Where things are

- `src-tauri/src/lib.rs`: finding him, the serial link, the computer's time zone and 12/24 setting.
- `src/app.js`: the page: controls built from the engine's settings table, the protocol.
- `src/hex.js`, `src/engine/`: the engine as WebAssembly, built by `engine/build.sh` from the same core as the
  board's firmware, so the preview behaves like him. It follows his mood and sleep (asked for every 1.5 s).
- `src/customise.css`: controls shared with the desktop app's customiser; `src/customiser.css`: this app's own look.

Licence: GPL-3.0-or-later, like the engine. The fonts in `src/fonts` are under the SIL Open Font License
(`src/fonts/OFL.txt`).
