# How Hex works

This is the tour I'd give you if you'd just cloned the repo and wanted to find your way around.
It goes from the top (what the firmware does each frame) down into the engine.

## Two halves

**`core/`** is the engine. It's one big C++17 file (`pet.cpp`) plus a few helpers, with no
operating system, hardware or allocation-heavy code in it, so it builds the same for the ESP32 and
for your computer. It owns everything about Hex: his moods, what he's paying attention to, his
memories of you, the physics that make his eyes move, the shapes of his eyes, and drawing them.

**`firmware/`** is the ESP-IDF app. It does the hardware side: reads touch, the motion sensor, the
mics, the battery and the buttons, feeds those to the engine as plain numbers, and pushes what the
engine draws to the screen. It also does the board-only things (Wi-Fi clock sync, saving to flash,
power saving, the serial console).

The line between them is `core/include/pet.h`. If you read one file first, make it that one.

## One frame, from the top

`firmware/main/main.c` runs a loop on core 1 that goes roughly like this:

1. **Senses** (`senses.c`). Touch and the IMU are read by a small task on core 0 while the
   previous frame was drawing, so they're ready. They're turned into the engine's coordinates
   (touch as -1..1 across the face, acceleration in g in screen axes) and handed over with
   `pet_feed_touch`, `pet_feed_motion`, `pet_feed_sound_levels`, `pet_feed_battery` and so on.
   The engine does all the interpreting: the firmware never decides "that was a tap".
2. **`pet_update(pet, dt)`**. The engine moves time on by `dt` seconds. Inside, in order:
   - `senseStep` turns the raw readings into events: taps, double taps, petting, swipes,
     circles, shakes, knocks, flicks, rocking, being thrown, loud bangs, music, the button presses.
   - `behave` decides what he's doing: which expression he's wearing, where he's looking, whether
     an idle animation or a reaction is playing, when to blink, whether he's falling asleep.
   - `physics` runs springs (several small steps per frame) that chase those targets, which is
     where the overshoot, wobble and follow-through come from.
   - `buildScene` turns the current pose into actual polygons in screen pixels.
3. **Dirty rectangles.** `pet_take_dirty_rects` returns the parts of the screen that changed since
   the last frame (up to 12 boxes). Usually that's 15-30% of the screen. Only those get drawn.
4. **Rendering on both cores.** Each box is drawn in 8-row bands. Core 1 draws one band, a helper
   task on core 0 draws the next, and so on. Each has its own scratch memory, so they never wait
   for each other until the end of the frame. Bands go into a full-screen frame buffer in PSRAM.
5. **Sending.** A panel task sends the finished boxes to the screen over QSPI, while the next
   frame is already being worked out into the other frame buffer.
6. **Power** (`power.c`). Picks the frame rate (60 while anything moves fast, 30 while he barely
   drifts, 20 asleep, always 60 on USB), the brightness, and whether to take a nap.

### Not tearing

The panel refreshes its glass top to bottom 60 times a second and pulses a "tearing effect" pin
(GPIO13) at the start of each refresh. If you write to a part of the screen while the refresh is
passing over it, you see half the old frame and half the new one, which on fast eye movements
looks like a double image. So the panel task waits for the pulse and times each write so the
refresh has already gone past those rows. The log counts the frames that missed (`torn N of M`).

Boxes that only cover slow-moving things (the liquid of the battery display, say) are marked
"calm" by the engine and sent without waiting, because tearing there can't be seen and waiting
would cost a whole refresh.

### Naps

On battery, after he's been asleep for a minute, the firmware fades the screen right down and puts
the chip into light sleep. The panel keeps showing its last picture by itself, so nothing needs
drawing. It wakes every 0.4 s to check the motion sensor (picked up?) and every 5 s for USB, and a
touch or BOOT wakes it immediately. Nothing is lost: light sleep isn't a reboot.

## Inside the engine

`pet.cpp` is long, but it's in sections with `// ----- name` dividers, roughly in this order:
expressions, geometry, voice commands, sequences, idle behaviour, then the `pet` struct itself with
its behaviour, memory, clock, mood, style, scene, render, senses and frame sections.

### Poses and expressions

Everything Hex can look like is described by a **pose**: a list of about 23 numbers (`enum PoseCh`)
for each eye. Lid closure and slant, width and height, pupil size, where the pupils look, tilt,
head roll and turn, how far he leans in, how much the top or bottom of the eye flattens, whether
it's squeezed into a chevron, and so on. A neutral pose is all zeros apart from the scales at 1.

An **expression** is a named pose plus a speed and a blink style. They're defined in
`ExprTable` near the top of `pet.cpp` with `defineExpr`, giving only the channels that differ from
neutral, for both eyes or for one:

```cpp
defineExpr(PET_EXPR_HAPPY, "Happy", 1.f,  // smiling domes, pupils sitting low
           {{FLAT_B, 0.9f}, {SCALE_Y, 0.7f}, {SCALE_X, 0.96f}, {LOOK_Y, -0.45f}, {TILT, 19.f}, ...});
```

The public ones (`PET_EXPR_*` in `pet.h`) are the moods a host can ask for. The `XP_*` ones are
internal: poses used inside animations, like a yawn or a sneeze.

**Faces.** A mood isn't a single face. Each expression can have up to ten variants in
`kVariantData`, each a few channel changes on top of the base, and every time a mood is shown he
picks a different one from last time. A mood that's held for a while changes face now and then.
This is most of the reason he doesn't look like he's cycling through a fixed set of stickers.

Morphing between poses is just interpolating those numbers, then the springs smooth the result.

### Sequences

Anything choreographed (waking up, falling asleep, a sneeze, the battery display, each idle
animation) is a **sequence**: an array of `SeqKey`s, each saying *at this many seconds, move to
this pose at this speed, and do this action*. The actions (`enum SeqAct`) are things like a blink,
a bounce, a glance around the room, a shiver, a head roll, a jolt, a haptic buzz, a sound,
sparkles, one eye squashing on its own.

```cpp
constexpr SeqKey kWake[] = {
    {0.00f, XP_GROGGY, 0.28f, ACT_BOUNCE, 0.3f, 0.f},   // eyes crack open, slowly
    {1.00f, -1, 0.f, ACT_BLINK, 0.3f, 1.5f},             // a heavy, slow blink
    ...
    {6.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
```

`-1` for the pose means "keep the one you're in". Every sequence ends with `ACT_END`. Reading a
few of these is the fastest way to get a feel for how he's animated.

**Start-ups** are sequences too, with drawing of their own for the moments before there are eyes.
The very first boot (`kBoot`, `pet_play_boot`) is a speck of light that swells into a ball and
divides into his eyes like a cell; the ball and the split are the eyes themselves, reshaped
(`revealStep`). Every later power-on (`kPowerOn`, `pet_play_poweron`) is the little Saturn: a speck
breathes and pops, swells into a tiny planet with a ring swinging round it, and the ring snaps, its
two ends landing as his eyes. The speck, the pop and the Saturn are flat shapes drawn with the other
overlays (`buildPowerOn`); once the ring's ends have gathered, they're the eyes (`powerOnHalves`).
Waking from a nap is the gentler tired wake-up (`pet_play_wakeup`).

### What he decides to do

When nothing's happening, `behave` keeps him busy:

- **Gaze.** He looks around on his own: glides out to one side over a second or two, lingers,
  drifts back. The pupils move first and the head follows. There's constant small pupil wander and
  a breathing motion so he's never perfectly still.
- **Moods of the moment** (`IdleMood`: cheerful, playful, curious, content, dreamy, bored, sleepy,
  grumpy, lonely). These drift slowly over minutes and colour everything: his resting face, how
  fast he moves, which idle animations he picks. Changing mood has its own little animation ("Perk
  up", "Yawn", "Harrumph").
- **Idle animations** (`kBits[]`, the `IdleBit` table). Each has a weight, the moods it suits,
  whether it's calm or silly, whether he might do it while you're watching, and optionally a
  follow-on animation (catching a fly is sometimes followed by a proud moment). The picker weighs
  all that against his current mood and personality, so a playful Hex sneezes and goes cross-eyed
  far more than a reserved one.
- **Resting spells.** Every so often he settles down for a few seconds: either just chilling,
  staring ahead, or a softer rest where he only does the calm animations.
- **Getting sleepy.** Left alone he gets drowsy, and sooner the later it is. At night he goes to
  bed, and over a few nights he learns roughly when you go to bed and get up.

Anything from the senses (a touch, a noise, being picked up) interrupts all this, and most
reactions are sequences too.

### Memory and personality

`pet_memory.h` holds what persists, about 300 bytes. At first boot he rolls a **temperament**
(how cuddly, bold, playful and sociable he is). On top of that, **trust, confidence and
playfulness** move slowly with how you treat him: petting builds trust, rough handling wears it
down, calm time together builds confidence. They're capped per day and drift back towards his
temperament when you're away, so one bad afternoon doesn't ruin him. The engine asks the host to
save the blob every few minutes after something changes (`pet_memory_should_save`); the firmware
puts it in flash.

### Drawing

`buildScene` works out each eye's outline as a polygon in "face space", then places it on an
imaginary ball that turns with his head, so eyes slide towards the edge and squash as he looks
aside, and the far eye shrinks a little. That's the whole 3D effect. Pupils and lids
are separate polygons clipped to the eye.

`render` fills those polygons with exact-area anti-aliasing (`pet_raster.cpp` works out how much
of each pixel is covered, rather than sampling), composites them into a 16-bit-per-channel band,
then converts to the panel's RGB565 with a little dithering so gradients don't band.

The eyes are always flat two-tone: a body colour and a pupil colour on black. The character comes
from shape and motion, not from shading.

### Settings and looks

Every tweakable number (eye shape and colour, pupil style, 3D amounts, motion speeds, personality
sliders, sense thresholds, sound and clock) is a row in `core/src/pet_params.h`, with a key, a
range and a default. `pet_param_set` / `pet_param_get` read and write them by index;
`pet_param_find("eye.color")` looks one up by key. That's what the serial console's `get` and
`set` use.

A **look** is the subset of those that make up his appearance (the Layout, Shape, Color and Pupil
groups). `pet_presets.cpp` has the hand-made looks and the **roll**: when he gets new
eyes it picks a shape family and a colour palette, each with a rarity, so common looks turn up
often and some are genuinely rare. The generated palettes in `pet_palettes.inc` come from
`scripts/gen_palettes.py`.

## The firmware files

| File | What it does |
|---|---|
| `main.c` | start-up, the frame loop, rendering on both cores, sending to the panel, naps |
| `board.c/h` | the hardware: pins, the display, touch, IMU, power chip, RTC, haptics, external sensor |
| `senses.c/h` | reads the inputs every frame and feeds them to the engine; the BOOT button |
| `orient.c/h` | turning touch and motion to match `BOARD_ROTATION` |
| `audio.c/h` | mics and speaker on one I2S port: sound levels, which side a sound came from, playback |
| `voice.c/h`, `voice_phrases.h` | offline voice commands (ESP-SR) |
| `power.c/h` | frame rate, brightness, when to nap, the "left alone" timeouts |
| `charge.c/h` | battery logging and gentle overnight charging |
| `wallclock.c/h` | the RTC and time zone, the timer, and reading lines from the USB serial port |
| `link.c/h` | the serial commands (`get`, `set`, `state`, ...) |
| `pack.c/h` | Hex packs from the customiser: receiving them over USB, saving them to the `user` partition, loading them at boot |
| `radio.c/h` | Bluetooth, so a board and a Mac's Hex can find each other as friends |
| `wifi_time.c/h` | Wi-Fi setup with the QR code, the daily time sync, and the weather |
| `store.c/h` | everything saved to flash (NVS) |
| `look.c/h`, `pet_look.h` | his eyes at power-on (the reveal at first boot, the little Saturn after), rolling new ones, factory reset |
