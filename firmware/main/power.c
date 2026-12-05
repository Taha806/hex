// The power plan (see power.h for what it decides and the numbers to tune).
#include "power.h"

#include <math.h>

static struct {
    float smooth;     // seconds of 60 fps left: anything that moves keeps it at 60 for a moment after
    float asleep;     // seconds asleep in a row, on battery
    float face_down;  // ...of them face-down
    float untouched;  // seconds since a touch, BOOT or a hard shake (naps count)
    float doze_at;    // ...when to tell him to doze off (again)
} s;

static void touched(void) {
    s.untouched = 0.f;
    s.doze_at = POWER_DOZE_AFTER_S;
}

void power_reset(void) {
    s.smooth = 1.f;
    s.asleep = s.face_down = 0.f;
    touched();
}

void power_after_nap(bool by_you, float napped_s) {
    const float untouched = s.untouched + napped_s, doze_at = s.doze_at;
    power_reset();
    if (!by_you) {  // the timer or USB woke him, so he still counts as left alone
        s.untouched = untouched;
        s.doze_at = doze_at;
    }
}

void power_shaken(void) { touched(); }

void power_step(const pet_state_t* st, const pet_senses_t* sn, float motion, bool button, float dt,
                power_plan_t* out) {
    const bool battery = !st->plugged_in && st->battery >= 0.f;
    const bool busy = st->ringing || st->playing || st->friend_near || st->fireworks;  // never nap or doze through these
    if (sn->touching || button) touched();
    else s.untouched += dt;
    out->motion = !battery || s.untouched < POWER_MOTION_OFF_S;
    s.asleep = (battery && st->asleep) ? s.asleep + dt : 0.f;
    s.face_down = (s.asleep > 0.f && sn->face_down) ? s.face_down + dt : 0.f;

    if (motion > POWER_STILL_PX_S || sn->touching) s.smooth = 0.3f;  // stay at 60 fps for 0.3 s after
    else s.smooth = fmaxf(0.f, s.smooth - dt);
    out->fps = !battery || s.smooth > 0.f ? POWER_FPS : st->asleep ? POWER_FPS_ASLEEP : POWER_FPS_STILL;

    int b = st->asleep ? POWER_BRIGHTNESS_ASLEEP : battery ? POWER_BRIGHTNESS_BATTERY : POWER_BRIGHTNESS;
    if (battery && st->battery < 25.f) b = b * (60 + (int)(st->battery * 1.6f)) / 100;  // below 25%: down to 60% brightness at empty
    if (battery && s.untouched >= POWER_DIM_AFTER_S && b > POWER_BRIGHTNESS_DIM) b = POWER_BRIGHTNESS_DIM;

    // Not with a timer due to ring in the next 30 s: he'd only have to wake straight back up.
    // Face-down for 3 s counts as put away, so he naps sooner.
    const bool timer_soon = st->timer >= 0.f && st->timer < 30.f;
    out->nap = battery && st->asleep && !busy && !timer_soon &&
               (s.asleep >= POWER_NAP_AFTER_S || s.face_down >= 3.f);
    if (out->nap) b = POWER_BRIGHTNESS_DIM;
    out->brightness = b;

    out->doze = battery && !st->asleep && !busy && s.untouched >= s.doze_at;
    if (out->doze) s.doze_at = s.untouched + 30.f;  // if he doesn't drop off (busy with something), ask again in 30 s
}

static float len3(const float* v) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

bool power_shake_step(power_shake_t* d, const float a[3], const float g[3], float dt) {
    const float now = fabsf(len3(a) - 1.f) + (g ? len3(g) / 400.f : 0.f);
    d->e += (now - d->e) * (1.f - expf(-dt / 0.25f));
    d->t = d->e > POWER_SHAKE_G ? d->t + dt : 0.f;
    if (d->t < POWER_SHAKE_S) return false;
    d->e = d->t = 0.f;
    return true;
}

void power_nap_start(power_nap_t* n, bool still) {
    n->have = false;
    n->still = still ? POWER_PICKUP_STILL_S : 0.f;
}

bool power_nap_hard(const float a[3]) { return fabsf(len3(a) - 1.f) > POWER_NAP_SHAKE_G; }

bool power_nap_shaken(const float (*a)[3], int count) {
    int hard = 0;
    for (int i = 0; i < count; i++) hard += power_nap_hard(a[i]);
    return hard >= 3;
}

static float dist3(const float* a, const float* b) {
    const float x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
    return sqrtf(x * x + y * y + z * z);
}

bool power_nap_moved(power_nap_t* n, const float a[3], float dt) {
    if (!n->have) {
        for (int i = 0; i < 3; i++) n->base[i] = n->last[i] = a[i];
        n->have = true;
        return false;
    }
    const float step = dist3(a, n->last);
    for (int i = 0; i < 3; i++) n->last[i] = a[i];
    // Thresholds in g: under 0.05 g between checks and 0.12 g from where it settled is lying still.
    // A slow tilt passes the first test every time but still adds up against the second.
    if (step < 0.05f && dist3(a, n->base) < 0.12f) {
        n->still += dt;
        return false;
    }
    const bool picked_up = n->still >= POWER_PICKUP_STILL_S && (step > 0.1f || dist3(a, n->base) > 0.25f);
    if (step >= 0.05f) {  // moving: wherever it settles next becomes the new resting position
        n->still = 0.f;
        for (int i = 0; i < 3; i++) n->base[i] = a[i];
    }
    return picked_up;
}
