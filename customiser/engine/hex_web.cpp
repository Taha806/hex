// The website's live Hex: the open-source engine (github.com/thehexpet/hex, core/) compiled to WebAssembly.
// The page calls these to run him and to tell him what's going on (the cursor, clicks, shakes, the time); it
// draws the RGBA frame he renders into a <canvas>. Build: ./engine/build.sh (needs Emscripten).
#include "pet.h"
#include <emscripten/emscripten.h>
#include <vector>

static pet_t* P = nullptr;
static std::vector<unsigned char> frame;
static int S = 0;

extern "C" {

// make him: a square screen of `size` pixels; returns where his frames are written (size*size RGBA)
EMSCRIPTEN_KEEPALIVE unsigned char* hex_init(int size, unsigned seed) {
    S = size; P = pet_create(S, S, seed); frame.assign((size_t)S * S * 4, 0);
    // on a website he stays up and about: no napping on a visitor, whatever the hour
    int i = pet_param_find("pers.daysleep"); if (i >= 0) pet_param_set(P, i, 3600.f);
    i = pet_param_find("pers.bodyclock"); if (i >= 0) pet_param_set(P, i, 0.f);
    pet_set_auto(P, 1);
    pet_feed_presence(P, 1);
    return frame.data();
}

// a step of his life, then his frame
EMSCRIPTEN_KEEPALIVE void hex_tick(float dt) {
    if (!P) return;
    pet_update(P, dt);
    pet_render(P, frame.data(), S * 4, 0, 0, S, S, PET_FMT_RGBA8888, 0);
}

EMSCRIPTEN_KEEPALIVE void hex_time(double unix_seconds, int utc_offset_minutes) { if (P) pet_feed_time(P, unix_seconds, utc_offset_minutes); }
// something to look at, in face units (+y up); strength 0: nothing
EMSCRIPTEN_KEEPALIVE void hex_look(float x, float y, float strength) { if (P) pet_look_at(P, x, y, strength); }
EMSCRIPTEN_KEEPALIVE void hex_touch(int down, float x, float y) { if (P) pet_feed_touch(P, down, x, y); }
EMSCRIPTEN_KEEPALIVE void hex_shake(float intensity) { if (P) pet_event(P, PET_EVENT_SHAKE, intensity); }
EMSCRIPTEN_KEEPALIVE void hex_expr(int expr, float hold) { if (P) pet_set_expression(P, (pet_expr_t)expr, hold); }
EMSCRIPTEN_KEEPALIVE void hex_show_time(void) { if (P) pet_show_time(P); }
EMSCRIPTEN_KEEPALIVE void hex_presence(int here) { if (P) pet_feed_presence(P, here); }
// set a look parameter by key (e.g. "eye.color" with a 0xRRGGBB value)
EMSCRIPTEN_KEEPALIVE int hex_param(const char* key, float value) {
    if (!P) return 0;
    int i = pet_param_find(key); if (i < 0) return 0;
    pet_param_set(P, i, value); return 1;
}
EMSCRIPTEN_KEEPALIVE float hex_param_get(const char* key) {
    if (!P) return 0;
    int i = pet_param_find(key); return i < 0 ? 0.f : pet_param_get(P, i);
}
// changing his look smoothly: stage any number of values, then commit them as one morph over `seconds`
// (continuous values glide; shapes and switches swap behind a blink)
static std::vector<float> staged;
EMSCRIPTEN_KEEPALIVE int hex_stage(const char* key, float value) {
    if (!P) return 0;
    int i = pet_param_find(key); if (i < 0) return 0;
    if (staged.empty()) {
        staged.resize(pet_param_count());
        for (int k = 0; k < (int)staged.size(); k++) staged[k] = pet_param_get(P, k);
    }
    staged[i] = value; return 1;
}
EMSCRIPTEN_KEEPALIVE void hex_commit(float seconds) {
    if (!P || staged.empty()) return;
    pet_params_transition(P, staged.data(), seconds);
    staged.clear();
}
// what he's up to, for debugging from the console: "asleep expression mood blink energy"
EMSCRIPTEN_KEEPALIVE const char* hex_debug(void) {
    static char out[96];
    if (!P) return "";
    pet_state_t st; pet_get_state(P, &st);
    snprintf(out, sizeof out, "a%d e%d m%d b%.2f en%.2f", st.asleep, st.expression, st.idle_mood, st.blink, st.energy);
    return out;
}
// brand-new random eyes with the reveal (like double-clicking BOOT); returns "shape|palette|pupil|tier|one_in"
EMSCRIPTEN_KEEPALIVE const char* hex_roll(unsigned seed) {
    static char out[128];
    if (!P) return "";
    std::vector<float> v(pet_param_count());
    for (int k = 0; k < (int)v.size(); k++) v[k] = pet_param_get(P, k);
    pet_roll_t r; pet_roll(seed, v.data(), &r);
    pet_play_reveal(P, v.data(), r.one_in);
    snprintf(out, sizeof out, "%s|%s|%s|%s|%.0f", r.shape, r.palette, r.pupil, r.tier, r.one_in);
    return out;
}

// The line-up of his looks: lots of little Hexes at once (not the live one), each wearing the look `seed` rolls
// (the same look hex_roll(seed) gives) and living his own idle life: blinks, glances, moods. The page ticks the
// ones on screen and draws their frames.
struct Mini {
    pet_t* p;
    int n;
    std::vector<unsigned char> px;
    char name[128];
};
static std::vector<Mini*> minis;
// a new one: returns its id. `expr` is the face he starts with (held a moment), (lx, ly) where he first looks
EMSCRIPTEN_KEEPALIVE int hex_mini_new(int size, unsigned seed, int expr, float lx, float ly) {
    Mini* m = new Mini();
    m->n = size;
    m->p = pet_create(size, size, seed);
    std::vector<float> v(pet_param_count());
    pet_preset_values(0, v.data());
    pet_roll_t r; pet_roll(seed, v.data(), &r);
    pet_params_transition(m->p, v.data(), 0);
    // up and about, like the live one: no napping on a visitor
    int i = pet_param_find("pers.daysleep"); if (i >= 0) pet_param_set(m->p, i, 3600.f);
    i = pet_param_find("pers.bodyclock"); if (i >= 0) pet_param_set(m->p, i, 0.f);
    pet_set_auto(m->p, 1);
    pet_feed_presence(m->p, 1);
    for (int f = 0; f < 40; f++) {
        if (f == 4 && (lx != 0.f || ly != 0.f)) pet_look_at(m->p, lx, ly, 1.f);
        if (f == 8 && expr > 0) pet_set_expression(m->p, (pet_expr_t)expr, 2.5f);
        pet_update(m->p, 1.f / 60.f);
    }
    if (lx != 0.f || ly != 0.f) pet_look_at(m->p, 0.f, 0.f, 0.f);  // (then he's free to look about)
    m->px.assign((size_t)size * size * 4, 0);
    pet_render(m->p, m->px.data(), size * 4, 0, 0, size, size, PET_FMT_RGBA8888, 0);
    snprintf(m->name, sizeof m->name, "%s|%s|%s|%s|%.0f", r.shape, r.palette, r.pupil, r.tier, r.one_in);
    minis.push_back(m);
    return (int)minis.size() - 1;
}
static Mini* mini(int id) { return id >= 0 && id < (int)minis.size() ? minis[id] : nullptr; }
EMSCRIPTEN_KEEPALIVE const char* hex_mini_name(int id) { Mini* m = mini(id); return m ? m->name : ""; }
EMSCRIPTEN_KEEPALIVE unsigned char* hex_mini_frame(int id) { Mini* m = mini(id); return m ? m->px.data() : nullptr; }
// a step of his life, then his frame
EMSCRIPTEN_KEEPALIVE void hex_mini_tick(int id, float dt) {
    Mini* m = mini(id); if (!m) return;
    pet_update(m->p, dt);
    pet_render(m->p, m->px.data(), m->n * 4, 0, 0, m->n, m->n, PET_FMT_RGBA8888, 0);
}
EMSCRIPTEN_KEEPALIVE void hex_mini_look(int id, float x, float y, float strength) { Mini* m = mini(id); if (m) pet_look_at(m->p, x, y, strength); }
EMSCRIPTEN_KEEPALIVE void hex_mini_expr(int id, int expr, float hold) { Mini* m = mini(id); if (m) pet_set_expression(m->p, (pet_expr_t)expr, hold); }
EMSCRIPTEN_KEEPALIVE void hex_mini_time(double unix_seconds, int utc_offset_minutes) {
    for (Mini* m : minis) pet_feed_time(m->p, unix_seconds, utc_offset_minutes);
}

}
