# Hex

Hex is a little desk pet that lives on a round 1.75" AMOLED screen. He's just a pair of eyes, but
they do a lot: he looks around, gets bored, dozes off, hums to himself, notices bugs on the glass,
sulks when you poke him too much, purrs when you stroke him, dances when music's on, and slowly
gets to know you over days and weeks.

He runs on a **Waveshare ESP32-S3 Touch AMOLED 1.75** board (no extra parts needed to get going),
and he never shows any text or UI. Everything, including the clock and the battery level, is shown
by his eyes changing shape.

## What's in here

```
core/       the engine: behaviour, physics, drawing. Plain C++17, no OS or hardware code
  include/pet.h        its public C API (start here if you want to know how it's driven)
  src/pet.cpp          almost everything: moods, idle behaviour, springs, eye shapes, rendering
  src/pet_params.h     every tweakable setting, in one table
  src/pet_presets.cpp  the built-in looks and the random "roll" for new eyes
  src/pet_custom.cpp   Hex packs: your own animations, idles and reactions, loaded at run time
firmware/   the ESP-IDF app for the board: display, touch, motion sensor, mics, speaker,
            battery, Wi-Fi clock sync, flash storage and a USB serial console
customiser/ Hex Customiser, a desktop app (Tauri) to change his settings and animate him over USB
tools/      tests and renderers that run on your computer, using the same engine
scripts/    flashing, setting the clock over USB, and two generators
docs/       how it works, and how to change it
```

The engine knows nothing about the board. The firmware reads the sensors, hands the raw numbers
to the engine every frame, and sends whatever it draws to the screen. That split is why you can
run and test nearly all of Hex on a normal computer (see [PC tools](#pc-tools) below).

## Hardware

**Required:** the Waveshare ESP32-S3-Touch-AMOLED-1.75 (SKU 31261, or 31262 with their case). It
has the screen, touch, a 6-axis motion sensor, two microphones, a speaker amp, a real-time clock
and a battery charger all on board. A USB-C cable that carries data.

**Optional, and he gets better with each one:**

| Part | What it adds |
|---|---|
| 3.7 V LiPo with an MX1.25 2-pin plug (an 802535, about 650 mAh, fits nicely) | runs unplugged; he gets tired when it's low and happy when you plug him in. **Check the plug's polarity against the + mark by the BAT socket before you plug it in**, sellers wire them both ways |
| small speaker, 4-8 Ω, 1-3 W, MX1.25 plug | chirps, ticks, the timer chime |
| DRV2605L haptic driver + a 10 mm LRA, or a plain coin vibration motor | taps, purrs and shivers you can feel |
| SHT41 / SHT45 temperature sensor | an accurate room temperature (the board's own sensor reads warm) |

Wiring for the add-ons is in [docs/editing.md](docs/editing.md#add-ons).

## Building and flashing

You need [ESP-IDF 5.5](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/get-started/index.html).
Follow Espressif's guide to install it, then in a terminal:

```bash
. ~/esp/esp-idf/export.sh      # wherever you installed it; once per terminal
cd firmware
idf.py build
idf.py -p PORT flash monitor   # PORT is e.g. /dev/cu.usbmodem1101 on macOS, /dev/ttyACM0 on Linux, COM3 on Windows
```

The first build takes a while because it downloads the display, touch and speech components.
`Ctrl-]` quits the monitor.

Or use the script, which finds the board, flashes it, sets its clock from your computer and opens
the log:

```bash
scripts/flash_device.sh            # or --no-audio if you haven't fitted a speaker
```

If flashing can't connect: hold **BOOT**, press **PWR** (or unplug and replug), let go of BOOT,
and try again.

**Which way up:** the firmware assumes the board is mounted turned 90° (USB-C at the bottom). If
his face comes out sideways, change `BOARD_ROTATION` in `firmware/main/orient.h` (0, 90, 180 or
270). Touch and motion turn with it.

## The first time you switch him on

He plays a little boot animation, then rolls his eyes: a reveal that spins through looks and lands
on one at random. Some are rarer than others. He keeps those eyes from then on, through power-offs
and re-flashes. To change them, double-press BOOT for brand-new random eyes, or hold BOOT for about
a second to step through the built-in looks.

Every time after that, he powers on with a little Saturn: in the dark a speck of light breathes,
quicker and quicker, and pops; it swells into a tiny planet with a ring swinging round it, then the
ring snaps and its two ends land as his eyes, wearing the look he kept.

To give him a particular look instead of a random one, edit `firmware/main/pet_look.h` (see
[docs/editing.md](docs/editing.md#his-look)).

## Playing with him

| | |
|---|---|
| **tap** | a poke. Keep poking and he gets annoyed |
| **double tap** | a giggle |
| **stroke / rub** | petting. He leans in and, if he trusts you, purrs |
| **press and hold still** | shows the battery |
| **swipe left / right** | flicks him |
| **swipe down / up** | sends him to sleep / perks him up |
| **draw circles** | makes him dizzy |
| **double tap and hold** | talk to him (a voice command, below); let go when you're done |
| **shake, knock, turn upside down, lay face-down** | dizzy, startled, sulky, asleep |
| **toss him up gently and catch him** | whee! Too high and he gets scared |
| **flick him sideways, or tip him with a flick of the wrist** | he slides off that side and comes back in from the other |
| **knock twice** | knock knock: he perks up and looks the way it came from |
| **rock him gently side to side** | his eyes grow heavy and he dozes off |
| **hold him on his back in your hand** | cradled: he goes soft and content |
| **turn him face down while he's ringing** | hush: an alarm snoozes, a timer or reminder stops |
| **music nearby** | he dances to the beat |
| **BOOT, click** | the time, spun into his eyes as digits. If a timer's running, the time left comes first. Click again for the next |
| **BOOT, double click** | brand-new random eyes |
| **BOOT, triple click** | mute / unmute |
| **BOOT, hold 1 s** | the next built-in look |
| **BOOT, hold 6 s** | factory reset. His eyes shrink and tremble as a countdown; let go to cancel |
| **PWR, press** | also shows the battery (press again to put it away) |
| **BOOT + finger on the screen, half a second** | Wi-Fi setup |

**Voice commands** work offline (Espressif's ESP-SR speech model) and only while your finger is
down, so he never acts on something he overheard. Try "what time is it", "set a timer for five
minutes", "how long is left", "stop", "good boy", "good night", "be quiet", or "play a game" (a
round maze: tilt him to roll the ball to the middle). The full list is in `scripts/voice_phrases.py`.

## The clock

The board has a real-time clock that keeps going while it has any power. There are two ways to
set it:

- **Wi-Fi.** Hold BOOT and touch the screen. He shows a QR code; scan it with your phone, a page
  opens, pick your network and type the password. Your phone's time zone comes along too. After
  that he quietly joins once a day to correct his clock, then turns Wi-Fi off again. He can
  remember five networks.
- **USB.** `python3 scripts/sync_clock.py` (needs `pip install pyserial`) sends your computer's
  time and time zone. `flash_device.sh` does this for you.

## Talking to him over USB

With the board plugged in, open a serial monitor (`idf.py monitor` is fine) and type `help`. You
can read and change every setting live (`get`, `set eye.color 16744448`), see what he's up to
(`state`), roll new eyes, start a timer and so on. Changes are saved. Details are in
`firmware/main/link.h`.

Or use **Hex Customiser** (`customiser/`, see its README): every setting with a live preview of his
eyes, and an Animate studio for making your own poses, animations, idles and reactions. Those are
sent to him as a small "Hex pack" and kept in their own flash partition, so a factory reset leaves
them alone.

## PC tools

Everything in `tools/` builds with any C++17 compiler, no board needed:

```bash
make check                      # all the engine tests; prints OK
make video MODE=idle SECS=30    # renders build/idle.mp4 of him idling (needs ffmpeg)
make sheet MODE=faces           # a contact sheet of every face, as build/faces.ppm
```

There are lots of video modes (`touch`, `dizzy`, `sleep`, `clock`, `dance`, `battery`, `bits` for
every idle animation...). They're listed at the top of `tools/render_video.cpp`. This is by far
the quickest way to try a change: edit, `make video`, watch, without flashing anything.

## Reading further

- [docs/how-it-works.md](docs/how-it-works.md): the engine's frame loop, how faces and
  animations are built, how he decides what to do, and how a frame gets onto the screen fast.
- [docs/editing.md](docs/editing.md): changing his look and personality, adding a face or an
  idle animation, timings and thresholds, pins, and the add-ons.

## Licence

Hex is free software under the GNU General Public License v3 (see [LICENSE](LICENSE)). You can
use it, change it and share it, including your changed versions, as long as you keep the same
licence and publish your source when you hand a copy to someone else.

There's one extra term (allowed by section 7(b) of the GPL, details in [NOTICE](NOTICE)): if you
share or sell something based on Hex, credit it somewhere people will see, e.g.
"Based on Hex by The Hex Pet (https://github.com/thehexpet/hex)".

If you'd like to use it in a closed-source product, get in touch about a separate licence.
