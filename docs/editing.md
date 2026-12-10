# Changing Hex

Most changes fall into one of a few kinds. They're roughly in order of how deep into the code you
have to go. Read [how-it-works.md](how-it-works.md) first if you haven't: the words "pose",
"sequence" and "idle bit" below come from there.

Before you flash anything, try it on your computer. `make check` runs the tests, and `make video
MODE=...` renders a clip with the real engine, so you can see a change in seconds (see the
[README](../README.md#pc-tools)).

## Settings you can change live

Every tunable number is a row in `core/src/pet_params.h`, grouped: Layout, Shape, Color and Pupil
(his look), 3D, Motion, Personality, Senses, Sound and Clock. Each row has a key, a range
and a default.

You can change any of them on a running board without rebuilding. Plug it in, open a serial
monitor and type:

```
get                         lists every key with its current value
set motion.eye 20           quicker eyes
set pers.idle 0.3           fewer idle animations
set sense.loud 18           needs a louder room to get bothered
set eye.color 16744448      orange eyes (colours are 0xRRGGBB written as a decimal number)
```

It answers `@hex ok <key> <value>` with the value it actually used (values get clamped to the
row's range). Changes are saved to flash a moment later. Look settings are saved with his eyes;
everything else is kept even through a factory reset.

To change a **default**, edit the number in its row in `pet_params.h`. To add a **new setting**,
add a row there, then read it in `pet.cpp` with `P()[P_YOUR_ID]`. That's all: the console, the
saving and the presets pick it up from the table by themselves. Add new rows at the end of their
group, as the stored settings are matched by key, so old saves still load.

## His look

`firmware/main/pet_look.h` is the list of settings the firmware starts from. By default it has
`#define PET_LOOK_CUSTOM 0`, which means "roll random eyes on first boot".

To give him a fixed look, set `PET_LOOK_CUSTOM` to `1`, change the values you want (eye colour,
pupil shape, squareness and so on), and flash. He'll wear that look on his first boot, and if the
file's contents change in a later flash, the new look replaces his saved eyes. Rolling new eyes
with BOOT still works afterwards.

An easy way to find values you like: set them live over the console, then `get` and copy the
numbers into the file.

The built-in looks (the ones you get by holding BOOT) and the random roll with its rarities are in
`core/src/pet_presets.cpp`. The colour palettes for the roll come from `scripts/gen_palettes.py`;
edit that and run `python3 scripts/gen_palettes.py` to regenerate `core/src/pet_palettes.inc`
(it needs numpy).

## Faces

Each expression is a pose made of about 23 channels per eye (`enum PoseCh` at the top of
`pet.cpp`). They're defined in `ExprTable`:

```cpp
defineExpr(PET_EXPR_SAD, "Sad", 0.6f,  // speed: sad moves slowly
           {{LID_T, 0.3f}, {LID_T_ANG, -0.6f}, {SCALE_X, 1.1f}, {SCALE_Y, 0.82f}, {PUPIL_SZ, 0.45f}, ...});
```

The first list applies to both eyes. Two optional lists after it are for his right eye and his
left eye only. Anything you don't mention stays neutral.

**To tweak an existing face**, change its numbers and render it:

```bash
make sheet MODE=expr     # every expression, settled
make sheet MODE=faces    # every face variant of every expression, one row each
```

**To add a variant** of a mood (another face it can pick when that mood comes up), add a line to
`kVariantData` under the others for that mood:

```cpp
VAR(PET_EXPR_HAPPY), {FLAT_B, 0, 0.8f}, {SPREAD, 0, 0.04f}, {ROLL, 0, -6.f},
```

Each `{channel, eye, value}` changes one channel of the base pose. `eye` is 0 for both, +1 for his
right, -1 for his left. Up to ten variants per expression.

**To add a whole new expression** that only animations use, add an `XP_` name to the enum before
`XP_TOTAL`, and a `defineExpr` for it. Adding a public one (`PET_EXPR_*`, which hosts can ask for)
means adding it to the enum in `pet.h` too, before `PET_EXPR_COUNT`.

Keep to the style if you can: flat shapes, and moods told apart by the *shape* of the eye (domes,
crescents, chevrons, D shapes, one eye doing something different) rather than by just making the
same eyes bigger or smaller.

## Animations

### A new idle animation

1. Write the sequence. Find an existing one that's close (search `pet.cpp` for `kBitSneeze`,
   `kBitWink`, `kBitHum`...) and copy it. Each line is
   `{seconds, pose or -1, speed, action, a, b}`, and it has to end with `ACT_END`. The actions
   and what `a` and `b` mean are listed in `enum SeqAct`.
2. Add it to the end of `kBits[]` with the `BIT(...)` macro. Some entries are looked up by their
   position, so always add at the end (before the "mood turns" block). The fields are:
   - the name (shows up in logs and the `bits` video),
   - the base weight (how often, compared with the others; around 0.4-1.0 is typical) and an extra
     weight that scales with his curiosity,
   - which feeling makes it likelier (`AFF_FOCUS`, `AFF_JOY`, `AFF_TIRED`, `AFF_GRUMPY` or `AFF_NONE`),
   - whether it's calm enough for a resting spell, and whether it's silly (playful pets do the
     silly ones far more),
   - the moods it suits (`M_CURIOUS | M_PLAYFUL`, or 0 for any),
   - whether he might do it while you're watching,
   - optionally the name of another bit to follow on with, and the chance of that,
   - how lonely he has to be first (0 for any time).
3. Watch it: `build/render_video bits 30 466 <index> 1` plays just that one on a loop
   (pipe it into ffmpeg as in `tools/render_video.cpp`), or `make video MODE=bits` for all of them.

### Timings

A lot of the feel is in a few numbers:

- **Blinks**: `blinkValue()` in `pet.cpp` (0.16 s to close, 0.36 s to open, easing in and out as
  the lids come up). How often he blinks is the `pers.blink` setting, and each expression can blink more
  or less often, or more slowly (`blinkStyle` in `ExprTable`).
- **Button**: in the engine's button code (search `PET_BUTTON_TRIPLE`), 0.32 s is how long it
  waits for another press before deciding it was a single click; a hold counts from about 0.9 s, and the
  factory reset takes 6 s.
- **Taps**: two taps within 0.4 s and close together make a double tap (search `sn.second`).
- **Springs**: the Motion settings (`motion.eye`, `motion.head`, `motion.damping`,
  `motion.stretch`) are the live knobs. The spring code itself is `physics()`.
- **Sleepiness, moods, idle pacing**: the Personality settings first (`pers.idle`,
  `pers.attention`, `pers.curious`, `pers.daysleep`), then `behave()`.

### Reacting to something new

Senses come in through `pet_feed_*` and get interpreted in `senseStep()` (the `senses` section of
`pet.cpp`): that's where you'd change what counts as a knock, how loud a bang has to be, or what
being thrown does (`onLand()`). Reactions are usually a sequence started from there.

## Voice commands

The phrases the board listens for are listed in `scripts/voice_phrases.py`. Each has the words to
listen for and, optionally, what it means (so several ways of saying something can map to one
meaning). After editing it:

```bash
python3 -m venv /tmp/g2p && /tmp/g2p/bin/pip install g2p_en
/tmp/g2p/bin/python scripts/voice_phrases.py
```

That rewrites `firmware/main/voice_phrases.h`. The engine turns the meaning into a command in
`parseCommand()` (`pet.cpp`, the `voice commands` section) and acts on it in the `case PET_CMD_...`
switch a little further on. A new kind of command needs a `PET_CMD_` value in `pet.h`, a match in
`parseCommand`, and a case in that switch. Fewer, more distinct phrases are recognised more
reliably than lots of similar ones.

## The board

### Pins and hardware constants

All the pins are at the top of `firmware/main/board.h`, along with the panel's column offset, the
SPI clock, microphone spacing and the haptics options. If you're using a different board, that's
the file to change; `board.c` has the drivers.

Things that might need adjusting on your board, with the fix for each:

1. **Eyes a few pixels off-centre**: `BOARD_LCD_X_GAP` in `board.h`.
2. **Face on its side or upside down**: `BOARD_ROTATION` in `orient.h` (clockwise, in steps of 90).
3. **Red and blue swapped**: `rgb_ele_order` to `LCD_RGB_ELEMENT_ORDER_BGR` in `board.c`.
   Speckled garbage colours: `PET_FMT_RGB565` instead of `PET_FMT_RGB565_SWAPPED` in `main.c`.
4. **Eyes look away from your finger**: flip `mirror_x` / `mirror_y` in `board_touch_init` (fix
   the rotation first).
5. **Motion feels wrong**: the log prints `gravity x y z` every 3 s. Lying face-up should read
   z ≈ +1 and standing upright y ≈ +1. Fix the mapping with the `IMU_SCREEN_*` macros in
   `senses.h`.
6. **Turns the wrong way towards sounds**: `BOARD_MIC_SWAP 1` in `board.h` (or `set
   sense.ears_flip 1` live). If he hardly turns, `BOARD_MIC_SPACING_M` might be wrong.
7. **Too touchy or too dull about noise**: the log prints `sound ... dB (room ... dB)`. Adjust
   `sense.loud` and `sense.startle`.

### Power and battery

`firmware/main/power.h` has the frame rates, brightness levels and timeouts: when he naps (a
minute asleep on battery), when he dozes off untouched in a bag (5 minutes), when he stops
reacting to motion (10 minutes) and when the screen goes very dim (an hour). None of it applies on
USB. To test it quickly, set the timeouts to a few seconds, then put them back.

Charging current is `BOARD_CHARGE_CODE` in `board.c` (300 mA by default, which suits a 650 mAh
cell; go higher only if your cell's datasheet allows it).

## Add-ons

### Speaker

Any small 4-8 Ω, 1-3 W speaker on the board's speaker connector. Volume is `SPEAKER_VOLUME` in
`firmware/main/audio.h`, scaled by the `sound.volume` setting. With no speaker, build with
`-DHEX_NO_AUDIO=1` (or `scripts/flash_device.sh --no-audio`): the amp stays off and there's
nothing to mute, but he still hears and dances.

### Haptics

The firmware looks for either at boot and says which it found in the log:

| | Parts | Wiring |
|---|---|---|
| **Better** | DRV2605L driver board + a 10 mm LRA | VIN to 3V3 (header pin 3), GND (pin 2), SDA to GPIO17 (pin 6), SCL to GPIO18 (pin 7); the LRA on the driver's motor pads |
| **Simplest** | 3 V coin vibration motor, a logic-level N-MOSFET (e.g. AO3400), a 1N4148 diode | GPIO16 (pin 8) through 100 Ω to the gate, motor between 3V3 and the drain, diode across the motor (stripe to 3V3) |

For an LRA, set `BOARD_HAPTIC_LRA_HZ` in `board.h` to its resonant frequency from the datasheet
(usually 170-235 Hz). For an ERM motor on the DRV2605L, set `BOARD_HAPTIC_LRA 0`. Overall
strength is the `sense.haptics` setting.

### Temperature sensor

The board's own temperature reading comes from the IMU, which sits next to the warm ESP32 and
reads several degrees high. An SHT41 or SHT45 breakout on the same four header pins as the
haptic driver (3V3, GND, GPIO17 SDA, GPIO18 SCL; they share the bus) is found automatically.

Put it on a few centimetres of wire away from the board, ideally with a vent to the outside air.
Then calibrate for the heat that still reaches it: run for 15 minutes next to a thermometer, read
`sensor` and `chip` from the log's `temp` line, and set
`TEMP_EXT_K = (sensor - true) / (chip - sensor)` in `firmware/main/senses.h`.

He gets cold below `sense.cold` °C, and also reacts to a quick drop (`sense.chill`), like an open
window, which works even if the absolute reading is a little off.

## Tests

`make check` builds and runs everything in `tools/*_check.cpp`. They feed the engine fake
sensor data and check what comes out: that a poke gets a reaction, that a double press rolls new
eyes, that the dirty rectangles cover everything that changed, that the board's frame budget
fits, and a lot more. If you change behaviour on purpose, a test may need updating with it; the
failure message says which check and why.

To add a test, put it in the function that fits in `tools/core_check.cpp` (or one of the other
check files). The pattern is: make a pet, feed it inputs over simulated time with `pet_update`,
then check the state with `pet_get_state` and friends.
