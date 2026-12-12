/*
 * Hex's eye engine (the DeskPet project) — portable C API.
 *
 * The same engine runs in the macOS studio app and on the device (ESP32-S3 +
 * round AMOLED). It owns behavior, animation and rendering; the host only
 * feeds time + sensor events and pushes pixels to a screen.
 *
 *   pet_t* p = pet_create(466, 466, seed);
 *   every frame:
 *     pet_look_at(p, x, y, 1);            // optional attention target
 *     pet_update(p, dt);
 *     pet_render(p, fb, stride, 0, 0, 466, 466, PET_FMT_RGB565_SWAPPED, 1);
 *
 * Coordinates: "face units" — the display circle has radius 1, origin at the
 * center, +y up.
 */
#ifndef DESKPET_PET_H
#define DESKPET_PET_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pet pet_t;

typedef enum {
    PET_FMT_RGBA8888 = 0,       /* 4 bytes/px, R G B A in memory (PC tools, images) */
    PET_FMT_RGB565 = 1,         /* 2 bytes/px, little-endian */
    PET_FMT_RGB565_SWAPPED = 2, /* 2 bytes/px, byte-swapped (most SPI/QSPI panels) */
} pet_format_t;

/* The expressions it can show. Most have several faces of their own (see
 * pet_expr_variant_count); the ones without a note are what they say. */
typedef enum {
    PET_EXPR_NEUTRAL = 0,
    PET_EXPR_HAPPY,
    PET_EXPR_JOY,
    PET_EXPR_SAD,
    PET_EXPR_ANGRY,
    PET_EXPR_SURPRISED,
    PET_EXPR_SCARED,
    PET_EXPR_SUSPICIOUS,
    PET_EXPR_CURIOUS,
    PET_EXPR_SLEEPY,
    PET_EXPR_ASLEEP,
    PET_EXPR_DIZZY,
    PET_EXPR_WINK,
    PET_EXPR_ANXIOUS,   /* loud room: shrinks back, worried lids, eyes darting about, trembling; slowly calms */
    PET_EXPR_ANNOYED,   /* heavy flat lids, glaring (e.g. after being shaken) */
    PET_EXPR_LOVE,      /* heart eyes: soft and smiling, its pupils beating hearts */
    PET_EXPR_BORED,     /* flat-topped and droopy: nothing's going on */
    PET_EXPR_PROUD,     /* chin up, a pleased half-lidded smile */
    PET_EXPR_POUTY,     /* small, low and looking down, its big pupils welling up a little */
    PET_EXPR_EXCITED,   /* big bright eyes, star pupils, bouncing on the spot */
    PET_EXPR_LAUGHING,  /* squeezed shut into > <, shaking with it */
    PET_EXPR_COUNT
} pet_expr_t;

/* Things that can happen to it, for pet_event(). The raw senses (pet_feed_*)
 * raise most of these by themselves; pet_event is for a host or a test that
 * wants one now. */
typedef enum {
    PET_EVENT_BLINK = 0,
    PET_EVENT_POKE,        /* a tap on the pet */
    PET_EVENT_SHAKE,       /* intensity 0..1 (pet_feed_motion spots real shakes itself) */
    PET_EVENT_WAKE,
    PET_EVENT_SLEEP,
    PET_EVENT_LOUD,        /* intensity 0..1 (pet_feed_sound spots a loud room itself) */
    PET_EVENT_COLD,        /* it shivers (pet_feed_temperature does this itself) */
    PET_EVENT_PET,         /* a stroke, a gentle touch */
    PET_EVENT_LOOK_AROUND,
    PET_EVENT_GIGGLE,      /* double tap */
    PET_EVENT_FLICK,       /* a quick swipe across the face */
    PET_EVENT_BATTERY,     /* show the battery bar for a moment */
    PET_EVENT_COUNT
} pet_event_t;

/* The settings table (see the end of this file, and core/src/pet_params.h where
 * it's defined). Every value is a float, whatever its type. */
typedef enum {
    PET_PARAM_FLOAT = 0,
    PET_PARAM_BOOL,  /* 0 or 1 */
    PET_PARAM_ENUM,  /* 0, 1, 2... indexing `options` */
    PET_PARAM_COLOR, /* 0xRRGGBB as a float (24 bits fit a float exactly) */
} pet_param_type_t;

typedef struct {
    const char* key;     /* stable id, e.g. "pupil.size": what flash storage, the serial console and tests use */
    const char* label;   /* a human name, for a settings screen */
    const char* group;   /* its section; Layout, Shape, Color and Pupil together are the "look" */
    pet_param_type_t type;
    float min, max, def; /* range (pet_param_set clamps to it) and default */
    const char* options; /* enum choices separated by '|' (NULL otherwise) */
} pet_param_info_t;

/* A snapshot of what it's doing right now, from pet_get_state(). Read it after
 * pet_update() when the host wants to react: the firmware checks it to decide
 * how fast to draw, to start and stop the speech recogniser, and to save the
 * mute setting when it changes. */
typedef struct {
    float head_yaw, head_pitch; /* -1..1 */
    float gaze_x, gaze_y;       /* -1..1 */
    float blink;                /* 0 open .. 1 closed */
    int expression;             /* pet_expr_t being shown */
    int asleep;
    float head_roll;            /* degrees, + = counter-clockwise (including any lean to stay upright) */
    int idle_anim;              /* little idle animation playing, -1 = none */
    float joy, energy, focus;   /* how it feels, 0..1 (see pet_set_feel) */
    float battery_ui;           /* 0..1: how much of the battery bar is showing */
    float battery;              /* last fed percent, < 0 = unknown */
    int plugged_in;             /* last fed: on USB / mains power */
    float relaxed;              /* 0..1: in one of its resting spells */
    float timer;                /* seconds left on the timer, < 0 = none */
    int ringing;                /* the timer's alarm is going off */
    int peek;                   /* what its eyes have become: 0 none, 1 the clock, 2 the timer, 3 muted, 4 unmuted */
    int muted;                  /* no sounds (triple-press BOOT, or "be quiet") */
    int listening;              /* 1 = listening to you, 2 = thinking about what it heard */
    int expr_variant;           /* which of the expression's faces (0 = its plain one) */
    float chill;                /* 0..1: a resting spell where it just chills, looking straight ahead */
    int dancing;                /* dancing to music it can hear */
    int dreaming;               /* asleep and dreaming (its eyes flicker under the lids) */
    int holiday;                /* holiday eyes today: see pet_holiday_name (0 = none) */
    int fireworks;              /* fireworks in the sky right now (New Year's midnight) */
    int friend_near;            /* another Hex is near (see pet_friend_near) */
    int playing;                /* with it: 0 nothing, 1 its eyes are visiting the friend, 2 on their way back,
                                   3 the friend's eyes are visiting here, 4 swapped colours, 5 copycat */
    int weather;                /* the weather it knows (pet_weather_t), and whether it's showing it now: */
    int weather_showing;
    int listen_held;            /* 1 while the screen's double-tapped and held: the host listens for words then,
                                   and hands them to pet_heard once it's let go (see pet_listen) */
    int idle_mood;              /* its mood of the moment, left to itself (pet_idle_mood_name): it drifts */
} pet_state_t;

/* What pet_roll came up with: the names of the shape, palette and pupil it
 * picked and their rarity tier, for showing the user or a log. */
typedef struct {
    char shape[24];
    char palette[24];
    char pupil[16];
    char tier[16];
    float one_in; /* how rare the whole combination is: 1 in N */
} pet_roll_t;

/* ---------------------------------------------------------------- lifecycle
 * Create it once, at the screen's size in pixels. `seed` rolls its temperament
 * and everything random about it (the firmware passes a random number; on later
 * boots the saved memory brings its personality back). Then play one of the
 * start-ups below. */
pet_t* pet_create(int width, int height, uint32_t seed);
/* The first boot, once in its life: a speck of light comes alive and swells
 * into a ball, and the ball divides into its eyes like a cell (stretching,
 * pinching in the middle, snapping), the colour of its look flowing in (set
 * the look first). Then its first moments: blinking, looking about, a happy
 * hop when it sees you. `one_in` is that look's rarity (more sparkles when
 * rare). Touch waits until it's done. */
void pet_play_boot(pet_t* pet, float one_in);
/* Which first boot pet_play_boot plays. 0 is its own, the speck of light. 1 is
 * the classic: a black ball bounces round a white screen until it fills it,
 * rings close in and it splits; then the eyes flick through looks, slide off
 * and come back with new ones, and the last pair closes, settles on its own
 * look, wakes up and looks round. Set it before pet_play_boot. */
void pet_set_boot_style(pet_t* pet, int style);
/* Every power-on after the first (pet_play_boot is the first): in the dark a
 * speck of light breathes, quicker and quicker, and pops. It swells into a
 * little Saturn with a ring swinging round it; the ring snaps and its two ends
 * land as the eyes, already wearing its look (so set the look first). A blink,
 * and on with its day: about 3.5 s in all. Touch waits until it's done. The
 * pixel faces have no Saturn and do the tired wake-up instead. */
void pet_play_poweron(pet_t* pet);
/* It starts asleep and does a tired wake-up: the end of a nap, say when you
 * wake the board from its power nap. */
void pet_play_wakeup(pet_t* pet);
/* New eyes, with a show: the eyes run together and melt into the ball of
 * light, it swirls, and it splits again into `values` (a full parameter array,
 * e.g. from pet_roll). `one_in` is the look's rarity: rarer looks get more
 * sparkles. */
void pet_play_reveal(pet_t* pet, const float* values, float one_in);
void pet_destroy(pet_t* pet);
void pet_resize(pet_t* pet, int width, int height); /* the screen's new size in pixels */

/* ---------------------------------------------------------------- every frame
 * Feed the senses (below), call pet_update() once, then draw. Drawing can be
 * the whole screen at once or band by band, and only what changed needs
 * sending: pet_take_dirty_rect(s) says what that is. */
void pet_update(pet_t* pet, float dt_seconds); /* moves everything on by dt: behaviour, springs, timers */
/* Draws a rectangle of the current frame into dst, which points at the
 * rectangle's first pixel. Pass the full screen, or draw it in horizontal bands
 * to save RAM on a microcontroller: bands come out exactly the same as one big
 * render. dither 1 adds a 4x4 ordered dither on the way down to RGB565, which
 * hides banding in the soft edges; 0 rounds. */
void pet_render(pet_t* pet, void* dst, int dst_stride_bytes, int x, int y, int w, int h,
                pet_format_t format, int dither);
/* The panel is mounted turned in its case by 0, 90, 180 or 270 degrees
 * clockwise (its pixels are laid out that way). The pet then draws ready-turned,
 * so the host sends its bands straight to the panel in the panel's own row order,
 * the order the glass refreshes in, and fast moves don't shear. Touch and motion
 * readings aren't turned: the host turns those upright itself before feeding
 * them. 90 and 270 need a square screen. */
void pet_set_screen_turn(pet_t* pet, int degrees);
/* The weather outside (the host fetches it). It shows it on itself, Vector style, when asked:
 * triple-press BOOT (pet_feed_button), or pet_show_weather. Cloudy: clouds drift over its eyes and it's annoyed. Rain: a cloud rains on it, the
 * drops splash on its eyes and it's glum. Thunder: a dark cloud, a bolt and a flash: scared.
 * Snow: flakes, delighted. Clear: a sun with turning rays and a happy squint (a moon at night).
 * Fog: a haze drifts across and it gets sleepy. No words. */
typedef enum {
    PET_WEATHER_NONE = 0,
    PET_WEATHER_CLEAR,
    PET_WEATHER_CLOUDY,
    PET_WEATHER_RAIN,
    PET_WEATHER_THUNDER,
    PET_WEATHER_SNOW,
    PET_WEATHER_FOG,
    PET_WEATHER_COUNT
} pet_weather_t;
void pet_set_weather(pet_t* pet, pet_weather_t weather, float temp_c, int is_day);
void pet_show_weather(pet_t* pet);                                  /* now (if it knows it) */
void pet_preview_weather(pet_t* pet, pet_weather_t weather, int is_day);  /* the Studio: set it and show it */
const char* pet_weather_name(int weather);
/* Union of pixels that changed since the last call. Returns 0 if nothing did. */
int pet_take_dirty_rect(pet_t* pet, int* x, int* y, int* w, int* h);
/* The same, split into up to `max` rectangles (x, y, w, h each in xywh, topmost
 * first) when that's much less to redraw than one box round everything:
 * typically the eyes' box, plus the band where the battery liquid's surface and
 * bubbles are moving while the battery bar is up. Each leaves out what an
 * earlier one already covers, and if there'd be more than `max` the closest are
 * merged. `calm` (may be NULL) gets a flag per rectangle: 1 if it only holds the
 * slow-moving liquid, which can go to the panel without waiting for its refresh
 * (a tear in it wouldn't show). Returns how many. */
int pet_take_dirty_rects(pet_t* pet, int* xywh, int* calm, int max);
/* Makes the next dirty rect the whole screen, e.g. after the panel slept and may
 * have lost its picture. */
void pet_redraw(pet_t* pet);
/* How fast the picture is changing, in pixels a second: the fastest-moving edge
 * of the eyes during the last pet_update(). It reads as very fast whenever
 * anything else is on screen (a friend's eyes, sparkles, hearts, the battery
 * bar, the clock, fireworks). Breathing is a few px/s; a glance, a blink or a
 * hop is hundreds. A host on a battery can draw fewer frames while it's low
 * (firmware/main/power.h does). The ASCII style always reads 0, as it changes
 * on its own 15 Hz tick. */
float pet_screen_motion(const pet_t* pet);

/* ---------------------------------------------------------------- optional: drawing on several cores
 * Give each thread its own scratch and have them draw different rectangles of
 * the same frame. pet_render() and pet_render_with() only read the frame, so
 * this is safe as long as nothing calls pet_update() until they've all
 * finished. Each scratch holds about 12 * w * h + 20 * eye_width * h bytes for
 * the largest rectangle it draws. */
typedef struct pet_scratch pet_scratch_t;
pet_scratch_t* pet_scratch_create(void);
void pet_scratch_destroy(pet_scratch_t* scratch);
size_t pet_scratch_bytes(const pet_scratch_t* scratch); /* memory it holds now (it grows to the biggest band drawn) */
/* Profiling, only in a build with PET_PROFILE defined (otherwise these do
 * nothing). Hand it a cycle counter once; then every so often pet_profile_take
 * writes one line of where the cycles went since the last take, in millions,
 * with drawing split out per scratch, and the counts start again. */
void pet_profile_clock(uint32_t (*cycles)(void));
int pet_profile_take(pet_t* pet, pet_scratch_t* const* scratches, int n, char* out, int cap);
size_t pet_bytes(void);                                 /* what pet_create allocates */
/* pet_render, with a scratch of your own (pet_render uses the pet's built-in one). */
void pet_render_with(const pet_t* pet, pet_scratch_t* scratch, void* dst, int stride, int x, int y, int w, int h,
                     pet_format_t fmt, int dither);
/* What woke it last ("a touch", "being picked up", "a bang", ...; "" if it's
 * asleep or nothing has), for the host's log. Ask when pet_state_t.asleep goes
 * from 1 to 0. */
const char* pet_wake_reason(const pet_t* pet);
/* Some frames need work done before they can be drawn (the classic boot's
 * slime), and it can be shared across cores: after pet_update, run
 * pet_prepare(pet, i) for each i below pet_prepare_count(pet), on any cores at
 * once, and draw once they've all finished. Any part left undone is done while
 * drawing, on one core only, so skipping this is safe, just slower. */
int pet_prepare_count(pet_t* pet);
void pet_prepare(pet_t* pet, int part);

/* ---------------------------------------------------------------- optional: steering it
 * Left alone it lives its own life (auto is on from the start). These are for a
 * host or a test that wants to point its attention somewhere, show a face or
 * trigger something. */
void pet_look_at(pet_t* pet, float x, float y, float strength); /* face units; strength 0 = nothing to look at */
void pet_set_auto(pet_t* pet, int enabled);                     /* its idle life: blinks, wandering, sleep */
void pet_set_expression(pet_t* pet, pet_expr_t expr, float hold_seconds); /* hold <= 0: it becomes the resting mood */
void pet_event(pet_t* pet, pet_event_t event, float intensity);
/* A poke at a spot on the face (-1..1, +y up), e.g. from a mouse click. Touch
 * fed through pet_feed_touch() pokes by itself. */
void pet_poke(pet_t* pet, float x, float y, float intensity);
/* How it feels, 0..1 each. These drift on their own and get nudged by what
 * happens (petting raises joy, shaking lowers it, being left alone tires it),
 * and blend into the resting face, blink rate and tempo. This sets them now;
 * they relax back over the next half-minute or so. */
void pet_set_feel(pet_t* pet, float joy, float energy, float focus);
void pet_get_state(const pet_t* pet, pet_state_t* out);
const char* pet_expr_name(int expr);
/* Each expression has several faces (happy can be domes, a squint, a lopsided
 * grin...). Every showing picks one at random, and a mood that's held changes
 * face now and then. pet_show_expression_variant, below, shows a particular one. */
int pet_expr_variant_count(int expr);
/* Holiday eyes. On New Year's Day, Valentine's Day, Halloween and Christmas
 * Eve and Day its pupils become stars, hearts, pumpkins or snowflakes; through
 * Ramadan they're crescent moons and on Eid eight-point stars (always in a
 * colour that shows up on its eyes), with a little extra now and then
 * (sparkles, hearts, falling snow, twinkling stars). It goes by the date from
 * pet_feed_time; "pers.holidays" turns it off. pet_preview_holiday shows one
 * whatever the date (-1 = back to the date). */
int pet_holiday_count(void); /* including 0, "none" */
const char* pet_holiday_name(int holiday);
void pet_preview_holiday(pet_t* pet, int holiday);
/* ---------------------------------------------------------------- optional: friends
 * A friend is another Hex nearby. The engine doesn't care how the two are
 * connected: the host finds the other one and carries messages both ways,
 * short text lines (under 160 bytes) delivered in order. The engine decides
 * what they get up to: a hello when they meet, and now and then its eyes hop
 * over to visit and play on the friend's screen (or the friend's come here),
 * they swap eye colours for a while, or one does a trick and the other copies
 * it. One friend at a time; "pers.friends" turns it off. */
uint32_t pet_friend_id(const pet_t* pet);                       /* who it is (tell the friend's host) */
void pet_friend_near(pet_t* pet, uint32_t friend_id, int near); /* every couple of seconds while near (8 s without: gone) */
int pet_friend_outbox(pet_t* pet, char* msg, int capacity);     /* the next message to send: 1, or 0 if none */
void pet_friend_inbox(pet_t* pet, const char* msg);             /* a message from the friend */
typedef enum { PET_PLAY_HELLO, PET_PLAY_VISIT, PET_PLAY_INVITE, PET_PLAY_SWAP, PET_PLAY_COPY } pet_play_t;
int pet_friend_play(pet_t* pet, pet_play_t what); /* start a game now (tests, a host's menu); 0: no friend, or busy */

/* New Year's fireworks: at the stroke of midnight (by the fed clock) there's a
 * little show in the sky behind it, and it wakes up to watch. This plays the
 * show now, or in a few seconds if it's asleep, as it wakes up first. */
void pet_play_fireworks(pet_t* pet);
void pet_show_expression_variant(pet_t* pet, pet_expr_t expr, int variant, float hold_seconds); /* -1 = any */
const char* pet_event_name(int event);

/* Little idle animations (looking around, a sigh, a sneeze, a daydream...).
 * With auto on it plays them by itself now and then when nobody is playing
 * with it (see "pers.idle"); this plays one on demand, -1 = a random one. */
int pet_idle_anim_count(void);
const char* pet_idle_anim_name(int index);
void pet_play_idle_anim(pet_t* pet, int index);
/* Its mood of the moment: cheerful, playful, curious, content, dreamy, bored,
 * sleepy, grumpy or lonely. Left to itself the mood drifts every minute or so,
 * nudged by how it's treated, the time of day and its personality, and it shows
 * in everything: the resting face, where it looks and what it makes of it, the
 * little things it gets up to. pet_set_idle_mood pins one so you can see it
 * (-1: back to drifting). */
int pet_idle_mood_count(void);
const char* pet_idle_mood_name(int mood);
void pet_set_idle_mood(pet_t* pet, int mood);

/* ---------------------------------------------------------------- the senses: what the host feeds in
 * Feed the latest readings every frame, before pet_update(). What they mean
 * (poke, stroke, shake, bump, flip, tilt, loud room, sudden noise, cold) is
 * worked out in the engine, so every host reacts the same way. Senses you
 * don't have are simply never fed.
 *
 * The touch gestures it knows:
 *   tap                 a poke
 *   double tap          a giggle
 *   double tap, hold    listen for a voice command (pet_state_t.listen_held)
 *   rub                 petting
 *   press and hold      the battery bar
 *   swipe left / right  a flick (three quick ones make it dizzy)
 *   swipe down          off to sleep
 *   swipe up            perk up
 *   two circles         dizzy */
void pet_feed_touch(pet_t* pet, int down, float x, float y); /* face units, +y up */
/* The accelerometer in g (specific force: lying face-up reads z = +1) and the
 * gyro in deg/s, both in screen axes: x right, y up, z out of the glass. */
void pet_feed_motion(pet_t* pet, float ax, float ay, float az, float gx, float gy, float gz);
/* For a host that can tell you've just gone (say it runs on a computer whose
 * screen just locked): here = 0; and that you're back: here = 1. At night,
 * gone means bed: it settles down to sleep too, and learns that as your
 * bedtime. The board can't tell, so the firmware never calls this. */
void pet_feed_presence(pet_t* pet, int here);
void pet_feed_sound(pet_t* pet, float dbfs); /* the simple way: RMS level of the last ~20 ms in dBFS (0 = full scale) */
/* Better, if the host can: the microphone block by block (~10 ms each, from
 * pet_ear_process; oldest first, the last one just ended). `onsets` may be NULL.
 * It finds the beat in music far more reliably from these than from one level a
 * frame, so dancing works much better. */
void pet_feed_sound_levels(pet_t* pet, const float* dbfs, const float* onsets, int count, float block_seconds);
/* For the host's audio thread; it never touches the pet. Raw microphone
 * samples go in (mono, -1..1), and for each 10 ms block finished it writes the
 * level (dBFS) and the onset: how much the sound just jumped, in dB, averaged
 * over the bass, the middle and the highs. Returns how many blocks it wrote (at
 * most max_blocks). Keep one pet_ear_t per microphone, zeroed to start. Cheap:
 * no buffers, a few filters a sample. */
typedef struct {
    float z[8], energy[4], prev[3][2];
    int n, ready;
} pet_ear_t;
int pet_ear_process(pet_ear_t* ear, const float* samples, int frames, int sample_rate, float* levels, float* onsets,
                    int max_blocks);
/* Which side a sound came from, so it can turn toward it: x from -1 (the
 * screen's left, as you face it) to +1 (its right), strength 0..1 (how sure).
 * Only for a host with two mics; pet_sound_direction works it out. */
void pet_feed_sound_direction(pet_t* pet, float x, float strength);
/* Works that out from a stereo chunk (interleaved, left mic first as you face
 * the screen) from how much sooner the sound reached one mic than the other,
 * `mic_spacing_m` apart. Returns 0 if it can't tell (too quiet). No allocation,
 * and cheap enough for a small mic task. */
int pet_sound_direction(const int16_t* stereo, int frames, int sample_rate, float mic_spacing_m, float* x,
                        float* strength);
/* Being moved around when there's no IMU, e.g. a host that shows it in a
 * window someone is dragging: the acceleration in screen axes, in g. The eyes
 * jiggle with it. With an IMU, pet_feed_motion does this by itself. */
void pet_feed_carried(pet_t* pet, float ax, float ay);

/* ---------------------------------------------------------------- optional: clock and timer
 * Feed the wall clock (UTC seconds and the local offset in minutes) every frame
 * or so; the engine never goes online for it (the firmware syncs over Wi-Fi).
 * Anything to do with the time of day needs it: the body clock, holidays,
 * memories across days.
 *
 * The time and the timer are shown by the eyes turning into the digits: the
 * pupils slip away and each eye melts into two digits (hours from the left eye,
 * minutes from the right; a timer shows minutes : seconds), centred on the
 * screen. They hold a moment and flow back into eyes. A changing digit rolls
 * one step like a reel, up for the clock and down for a countdown. A button
 * click (pet_feed_button) peeks: the timer if one's running, then the clock,
 * then the battery, a click each. */
void pet_feed_time(pet_t* pet, double unix_seconds, int utc_offset_minutes);
void pet_show_time(pet_t* pet);
void pet_show_timer(pet_t* pet);                /* the time left, if a timer is running */
void pet_timer_start(pet_t* pet, float seconds); /* it nods and shows the time it was set for */
void pet_timer_stop(pet_t* pet);                /* cancels it, or silences the alarm */
float pet_timer_remaining(const pet_t* pet);    /* seconds, < 0 = none */
/* Keeping a timer through a power-off: save pet_timer_end() (UTC seconds, 0 =
 * none) and hand it back to pet_timer_restore() after starting up, once
 * pet_feed_time() has been called. One that ran out while it was off still
 * rings if that was in the last 5 minutes, and is forgotten otherwise. */
double pet_timer_end(const pet_t* pet);
void pet_timer_restore(pet_t* pet, double unix_end);
/* Focus sessions ("focus"): a timer of quiet work (it keeps calm and makes no idle sounds),
 * a happy ding at the end, then a 5 minute break (every 4th: 15). When the break's over it
 * perks up and a BOOT click (or "focus") starts the next. seconds 0: the last length (25 min). */
void pet_focus_start(pet_t* pet, float seconds);
/* The alarm clock ("wake me up at 7"): up to 4 alarms, each maybe every day, each on or
 * off. Ringing, a BOOT click snoozes it (9 min) and a touch / "stop" turns it off; nobody
 * there, it snoozes itself (3 times). A one-off that's rung stays in the list, off.
 * "my alarms" (or pet_show_alarms) shows the list on its screen: tap a time to wind it to
 * another, its switch to turn it on or off, the loop beside it for every day, swipe it
 * away to delete it, + for a new one; BOOT or a shake puts it away.
 * Keep them through a power-off: save pet_alarms_get()'s list and hand it back with
 * pet_alarms_restore() once it has the time (that returns 0 until it does). minutes: past
 * midnight, local. */
typedef struct {
    int minutes;
    int daily;
    int on;
    double at;  /* when it next rings, UTC seconds (0: off) */
} pet_alarm_t;
#define PET_ALARMS_MAX 4
void pet_alarm_set(pet_t* pet, int minutes, int daily);  /* a new one (the same time: that one, on) */
void pet_alarm_cancel(pet_t* pet);                        /* the ringing one, or the next one on */
int pet_alarms_get(const pet_t* pet, pet_alarm_t* out, int max);  /* how many there are */
int pet_alarms_restore(pet_t* pet, const pet_alarm_t* alarms, int n);
void pet_show_alarms(pet_t* pet);
/* The soonest it needs to be awake for (a timer, focus session, alarm or reminder; UTC
 * seconds, 0 = nothing): a host that sleeps should wake by then. */
double pet_next_wake(const pet_t* pet);

/* ---------------------------------------------------------------- optional: output besides the picture
 * Sound: little clicks, ticks, chimes and chirps, synthesised here so every
 * host sounds the same ("sound.volume" sets the level). Call it from the audio
 * thread with any buffer size; it's safe alongside pet_update(). It writes mono
 * 16-bit samples and returns 1 if any of them aren't silence. */
int pet_audio_render(pet_t* pet, int16_t* out, int frames, int sample_rate);

/* Haptics: how hard a vibration motor should be running right now, 0..1
 * (scaled by "sense.haptics"). Read it once per frame after pet_update() and
 * drive the motor with it. It holds taps (pokes, knocks), purring while
 * petted, a stutter while it shivers (cold, scared, yawning), a wobble while
 * dizzy, heartbeats in the boot activation, a trembling strain as the ball
 * divides and a pop as it snaps (and a thunk as the eyes land), and a rising buzz during the
 * factory-reset hold. Every pulse is held for at least the frame it falls in. */
float pet_haptic(pet_t* pet);

/* More senses (see "the senses" above). Temperature: "sense.cold" and
 * "sense.chill" set what counts as cold. */
void pet_feed_temperature(pet_t* pet, float celsius);
/* Battery: percent 0..100 (< 0 = no battery at all) and whether it's plugged
 * in. A low battery makes it tired and sleepy and dims its eyes a little,
 * plugging in cheers it up, and the battery bar shows the level. */
void pet_feed_battery(pet_t* pet, float percent, int plugged_in);

/* A physical button (the board's BOOT button): feed its state every frame.
 * A single click the engine uses itself, to peek at the timer, clock and
 * battery. Everything else comes back for the host to act on; the firmware's
 * choices are in brackets:
 *   DOUBLE  a double click (roll new eyes, through pet_play_reveal)
 *   HOLD    held about 1-2 s and let go (the next built-in look)
 *   TRIPLE  three quick presses (mute / unmute)
 *   LONG    held for 6 s (factory reset). Past 2 s the eyes shrink and tremble
 *           as a countdown, and letting go before 6 s cancels it. LONG comes
 *           back once. */
typedef enum {
    PET_BUTTON_NONE = 0,
    PET_BUTTON_CLICK,
    PET_BUTTON_DOUBLE,
    PET_BUTTON_HOLD,
    PET_BUTTON_LONG,
    PET_BUTTON_TRIPLE
} pet_button_t;
pet_button_t pet_feed_button(pet_t* pet, int down);
/* Forget the press under way, because the host used it for something of its
 * own (e.g. BOOT held together with a touch): no click, hold or reset countdown
 * comes of it. Carry on feeding the button; it starts fresh once it's let go. */
void pet_button_cancel(pet_t* pet);
/* Muting from the host: `animate` 1 shows it on the eyes like the triple press
 * does, 0 just sets it (e.g. restoring the saved setting at start-up). */
void pet_set_muted(pet_t* pet, int muted, int animate);
/* No speaker at all (a no-audio build): it stays muted for good, and the
 * triple press and "be quiet" / "unmute" do nothing (no speaker sign either).
 * Set it right after pet_create, before anything can make a sound. */
void pet_set_silent(pet_t* pet, int silent);

/* ---------------------------------------------------------------- optional: voice commands
 * Offline. The host runs the speech recogniser on the device, and only while
 * you're deliberately holding something down (press-to-talk), so it never acts
 * on overheard talk; then it hands over the words. The engine knows the
 * commands and does the rest. It never talks back: it chirps and shows you with
 * its eyes. On the board the press is a double tap and hold on the screen,
 * which the engine spots itself (pet_state_t.listen_held says when to listen).
 * A host with its own talk button uses pet_listen instead.
 *   pet_listen(pet, 1)  the button went down: it perks up (a boop) and its
 *                       pupils bob with your voice while it listens
 *   pet_listen(pet, 0)  the button came up: it waits a moment for the words
 *   pet_heard(pet, s)   what the recognizer heard. Understood: a nod and an
 *                       "mm-hm", then it does it. Not understood: a tilt of the
 *                       head and a "huh?", and it does nothing.
 * "what time is it", "what's the time"     -> shows the time
 * "get a 5 minute timer", "set a timer for 90 seconds", "an hour and a half"
 *                                           -> starts a timer
 * "how long is left", "time left"          -> shows the timer
 * "stop", "cancel the timer"               -> stops it (or the alarm)
 * "be quiet" / "unmute"; "good night"; "good morning"; "good boy", "good job", "love you"
 * "roll a dice"; "flip a coin" / "heads or tails"; "yes or no" / "should I..."
 * "start the stopwatch", "stop the stopwatch", "how long has it been"
 * "focus", "focus for 50 minutes", "pomodoro"; "take a break"
 * "wake me up at 7", "set an alarm for 6:30 am every day", "cancel the alarm", "snooze", "when's my alarm"
 * "remind me in 20 minutes", "remind me at 3", "cancel the reminder"
 * with no time said ("set a timer", "focus", "set an alarm", "remind me"): wind it round the edge, then tap */
typedef enum {
    PET_CMD_NONE = 0,
    PET_CMD_TIME,
    PET_CMD_TIMER,
    PET_CMD_TIME_LEFT,
    PET_CMD_STOP,
    PET_CMD_MUTE,
    PET_CMD_UNMUTE,
    PET_CMD_SLEEP,  /* "good night": it settles down to sleep (and learns that's your bedtime) */
    PET_CMD_PRAISE,
    PET_CMD_MORNING, /* "good morning": a happy hello, a bit less groggy */
    PET_CMD_DICE,    /* "roll a dice": its eyes run together into a die, which tumbles and lands */
    PET_CMD_COIN,    /* "flip a coin", "heads or tails": a coin, flipped (heads a little Saturn, tails his eyes) */
    PET_CMD_YESNO,   /* "yes or no?", "should I...": it has a think, then a tick or a cross */
    PET_CMD_STOPWATCH,      /* "start the stopwatch": counts up; its eyes show it for a moment */
    PET_CMD_STOPWATCH_STOP, /* "stop the stopwatch" (plain "stop" too, with no timer going) */
    PET_CMD_STOPWATCH_SHOW, /* "how long has it been" ("how long is left" too, with no timer going) */
    PET_CMD_FOCUS,      /* "focus (for 50 minutes)": a focus session (25 min if not said), then a break */
    PET_CMD_BREAK,      /* "take a break": a break (5 min if not said) */
    PET_CMD_ALARM,      /* "wake me up at 7": the alarm clock (the time: see PET_CLOCK_ARG) */
    PET_CMD_ALARM_OFF,  /* "cancel the alarm" (or stops it ringing) */
    PET_CMD_ALARM_SHOW, /* "when's my alarm": its eyes show the time it's set for */
    PET_CMD_SNOOZE,     /* "snooze": the alarm again in 9 minutes */
    PET_CMD_REMIND,     /* "remind me in 20 minutes": a gentle nudge then (the seconds) */
    PET_CMD_REMIND_AT,  /* "remind me at 3": a gentle nudge then (the time: see PET_CLOCK_ARG) */
    PET_CMD_REMIND_OFF, /* "cancel the reminder" */
    PET_CMD_ALARMS,     /* "my alarms": the list (tap a time to wind it, its switch for on / off, swipe away) */
    PET_CMD_DIAL,       /* "set a timer", "focus", "set an alarm", "remind me" with no time said: its eyes show
                           one (the last used) and you wind it round the edge to any time, then tap or BOOT.
                           The number: 0 a timer, 1 a focus session, 2 the alarm, 3 a reminder; + 10 every day */
    PET_CMD_GAME        /* "play a game", "maze": a new maze every time; tilt him to roll the ball to the goal */
} pet_command_t;
/* An alarm or reminder's time, as pet_parse_command gives it: minutes past midnight
 * (local), + 1440 if it was sure of am / pm (otherwise whichever comes next), + 2880 if
 * it's every day. */
#define PET_CLOCK_ARG_MIN(v) ((int)(v) % 1440)
#define PET_CLOCK_ARG_FIXED(v) ((((int)(v) / 1440) & 1) != 0)
#define PET_CLOCK_ARG_DAILY(v) ((int)(v) >= 2880)
void pet_listen(pet_t* pet, int listening);
pet_command_t pet_heard(pet_t* pet, const char* words);
/* The command table on its own, with no side effects: which command, and for
 * a timer, how long. Handy for testing phrases. */
pet_command_t pet_parse_command(const char* words, float* timer_seconds);

/* ---------------------------------------------------------------- optional: memory and personality
 * Every pet has a temperament (rolled from its seed at pet_create, or by
 * pet_memory_new) and grows a bond with you: trust, confidence and playfulness
 * change slowly, over days, with how it's treated. It remembers the days you've
 * spent together, when it last saw you (and greets you by how long you were
 * gone), its favourite spot to be petted, the hours you're usually around,
 * milestones and birthdays. Rough handling makes it sulk: a one-off lasts
 * seconds to a few minutes (how long is up to its temperament), building up to
 * hours if you keep at it, and trust and petting shorten it. None of it is
 * shown as UI; it's all in how it behaves.
 *
 * It needs the wall clock (pet_feed_time) for anything across days or power
 * cycles. The host keeps a blob of up to PET_MEMORY_MAX bytes:
 *   at start-up:  pet_memory_load() the saved blob (nothing saved: it's new);
 *   every frame:  if (pet_memory_should_save()) save pet_memory_save()'s bytes
 *                 (it asks every few minutes once something changed, when it
 *                 falls asleep, and soon after anything big);
 *   factory reset: pet_memory_new() with a fresh seed: a brand-new personality. */
#define PET_MEMORY_MAX 512
int pet_memory_save(pet_t* pet, void* out, int capacity); /* bytes written (0 = too small) */
int pet_memory_load(pet_t* pet, const void* data, int size); /* 1 = remembered; 0 = not valid, unchanged */
void pet_memory_new(pet_t* pet, uint32_t seed);
int pet_memory_should_save(const pet_t* pet);
/* A time machine for tests and renders: as if `seconds` went by with nobody around. */
void pet_memory_time_travel(pet_t* pet, double seconds);

/* Everything it remembers, as numbers, for tests, logs and curious hosts. */
typedef struct {
    /* temperament (who it is, rolled once), 0..1 */
    float cuddly, bold, playful, sociable;
    float sulk_minutes; /* how long a one-off sulk lasts, by nature */
    /* the bond (grows with how you treat it), 0..1, and where each settles if left alone */
    float trust, confidence, playfulness;
    float trust_base, confidence_base, playfulness_base;
    float grudge_left; /* seconds of sulking left (0 = none) */
    double born, last_seen; /* UTC seconds, 0 = not known */
    float away;             /* seconds since someone was last around */
    int days_together, streak;
    unsigned pets, pokes, shakes, giggles, flicks, scares;
    float spot[9];      /* seconds of petting per spot, 3 x 3 from the top-left */
    int favourite_spot; /* 0..8, -1 = none yet */
    float hours[24];    /* how often you're around at each local hour, 0..1 */
    int usual_hour;     /* -1 = no routine yet */
    int waiting;        /* 1 = it's your usual time and it's watching for you; 2 = you didn't come: mopey */
    /* your nights as it has learned them, in minutes after local midnight (a bedtime past midnight is
     * over 1440, getting up before midnight is under 0), and how many nights it learned from (0: guesses) */
    float bed_minute, wake_minute;
    int nights_learned;
    float night; /* 0..1: how far into its night it is now (sleepy at your bedtime, groggy when you get up) */
} pet_memory_info_t;
void pet_get_memory(const pet_t* pet, pet_memory_info_t* out);

/* What its senses make of things right now, for tests and for tuning the "sense.*" settings. */
typedef struct {
    float sound_db, room_db; /* current level and the learned background level */
    float loudness;          /* 0..1, how far over the room's level */
    float shake;             /* 0..1 motion energy */
    float gravity[3];        /* smoothed, screen axes */
    int touching, face_down, upside_down;
    int has_sound, has_motion, has_temperature;
    float temperature;
} pet_senses_t;
void pet_get_senses(const pet_t* pet, pet_senses_t* out);

/* ---------------------------------------------------------------- for tests
 * As if it had already been running this much longer (for uptime checks). */
void pet_debug_age(pet_t* pet, double seconds);
/* As if it were thrown up `height_m` (or, with `dropped`, fell that far),
 * spinning `spins` times in the air, then caught. It goes in through the motion
 * sense, so the real detection runs. */
void pet_debug_toss(pet_t* pet, float height_m, float spins, int dropped);
/* Pixel bounds of an eye's body (eye 0 = screen-left) and its pupil. */
int pet_debug_eye_bounds(const pet_t* pet, int eye, float body[4], float pupil[4]);

/* ---------------------------------------------------------------- the settings table
 * Every tunable thing about its look, motion, personality and senses is a
 * numbered parameter (the list is in core/src/pet_params.h). Look them up by
 * key with pet_param_find, e.g. pet_param_find("pers.blink"), and save them by
 * key too: the numbers can change between versions, the keys don't. */
int pet_param_count(void);
const pet_param_info_t* pet_param_info(int index);
int pet_param_find(const char* key); /* -1 if there's no such key */
float pet_param_get(const pet_t* pet, int index);
void pet_param_set(pet_t* pet, int index, float value); /* takes effect at once, clamped to the range */
void pet_params_reset(pet_t* pet);                       /* everything back to its default */
/* Animates to a full set of values (pet_param_count() floats). Continuous
 * values morph over `seconds`; shapes and on/off switches swap behind a blink. */
void pet_params_transition(pet_t* pet, const float* values, float seconds);

/* Built-in looks (core/src/pet_presets.cpp). pet_preset_values writes a full
 * set of values: the defaults, with the preset's look on top. */
int pet_preset_count(void);
const char* pet_preset_name(int index);
void pet_preset_values(int index, float* out_values);
/* A random new look, gacha style: a shape, a palette and a pupil, each with its
 * own odds. It rewrites only the look's values in io_values (the Layout, Shape,
 * Color and Pupil groups) and leaves the rest, so personality and
 * tuning survive. The same seed always gives the same look. */
void pet_roll(uint32_t seed, float* io_values, pet_roll_t* out);

/* ---- Hex packs: the owner's own poses, animations, idles and reactions (made in the customiser's Animate
 * studio; the format is in core/src/pet_custom.h). */
int pet_custom_load(pet_t* pet, const uint8_t* bytes, size_t len); /* 1 loaded, 0 refused (len 0: back to how he came) */
int pet_custom_play(pet_t* pet, int clip);                          /* 1 if it started */
int pet_custom_play_from(pet_t* pet, int clip, float from);         /* ...from `from` seconds in */
int pet_custom_seek(pet_t* pet, int clip, float at);               /* paused `at` seconds in, as playing shows it there
                                                                       (its actions too); still until stop, hold or play */
void pet_custom_stop(pet_t* pet);
int pet_custom_playing(pet_t* pet);                                 /* the clip playing, or -1 */
void pet_custom_hold(pet_t* pet, const float* pose);                /* hold a pose still: 48 floats (left eye's 24
                                                                       channels, then the right's); NULL lets go */
int pet_custom_trigger(pet_t* pet, int trigger, int detail);        /* as if it happened (trying reactions out) */
/* His own animations, for the studio to show and copy: ids 0..pet_story_count()-1 (some unused: NULL name). */
int pet_story_count(void);
const char* pet_story_name(int id);                                 /* "group|name", or NULL */
int pet_story_keys(int id, float* out, int max);                    /* keys as 7 floats: at, face, speed, act, a, b, c */
int pet_face_total(void);                                           /* every face, the 21 public ones first */
const char* pet_face_name(int face);
void pet_face_pose(int face, float* out);                           /* 48 floats, as pet_custom_hold (as he came) */

#ifdef __cplusplus
}
#endif

#endif
