// The desktop app's engine: the website's glue (website/engine/hex_web.cpp: run him, look, touch, set values,
// roll) plus what an app that's always running needs: the settings table to build the customiser from, the
// presets, his memory (saved between launches, like the board keeps it in flash) and his sounds.
// Build: ./engine/build.sh (needs Emscripten).
#include "hex_web.cpp"

#include <algorithm>
#include <string>

extern "C" {

// ---- the settings table, for the customiser: "key|label|group|type|min|max|default|options"
EMSCRIPTEN_KEEPALIVE int hex_param_count(void) { return pet_param_count(); }
EMSCRIPTEN_KEEPALIVE const char* hex_param_info(int i) {
    static std::string out;
    const pet_param_info_t* p = pet_param_info(i);
    if (!p) return "";
    char num[96];
    snprintf(num, sizeof num, "|%d|%g|%g|%g|", (int)p->type, p->min, p->max, p->def);
    out = std::string(p->key) + "|" + p->label + "|" + p->group + num + (p->options ? p->options : "");
    return out.c_str();
}

// ---- every value at once (pet_param_count() floats), and a whole set to morph to
static std::vector<float> all;
EMSCRIPTEN_KEEPALIVE float* hex_values(void) {
    all.resize(pet_param_count());
    for (int k = 0; k < (int)all.size(); k++) all[k] = P ? pet_param_get(P, k) : 0.f;
    return all.data();
}
// the page writes into hex_values()'s array, then calls this
EMSCRIPTEN_KEEPALIVE void hex_values_apply(float seconds) {
    if (!P || all.empty()) return;
    pet_params_transition(P, all.data(), seconds);
}

// ---- built-in looks. Applying one changes only his look (Layout, Shape, Color, Pupil), never his
// personality or how he moves.
EMSCRIPTEN_KEEPALIVE int hex_preset_count(void) { return pet_preset_count(); }
EMSCRIPTEN_KEEPALIVE const char* hex_preset_name(int i) { return pet_preset_name(i); }
static bool isLook(const char* g) {
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil");
}
// the full set of values preset `i` gives him now (his look from the preset, everything else as it is)
static std::vector<float> preset;
EMSCRIPTEN_KEEPALIVE float* hex_preset_values(int i) {
    int n = pet_param_count();
    std::vector<float> pre(n);
    preset.resize(n);
    pet_preset_values(i, pre.data());
    for (int k = 0; k < n; k++) preset[k] = isLook(pet_param_info(k)->group) ? pre[k] : (P ? pet_param_get(P, k) : pre[k]);
    return preset.data();
}
EMSCRIPTEN_KEEPALIVE void hex_preset_apply(int i, float seconds) {
    if (!P) return;
    int n = pet_param_count();
    std::vector<float> pre(n), v(n);
    pet_preset_values(i, pre.data());
    for (int k = 0; k < n; k++) v[k] = isLook(pet_param_info(k)->group) ? pre[k] : pet_param_get(P, k);
    pet_params_transition(P, v.data(), seconds);
}

// what hex_roll(seed) would give, without playing it: "shape|palette|pupil|tier|one_in"
EMSCRIPTEN_KEEPALIVE const char* hex_roll_peek(unsigned seed) {
    static char out[128];
    std::vector<float> v(pet_param_count());
    for (int k = 0; k < (int)v.size(); k++) v[k] = P ? pet_param_get(P, k) : 0.f;
    pet_roll_t r; pet_roll(seed, v.data(), &r);
    snprintf(out, sizeof out, "%s|%s|%s|%s|%.0f", r.shape, r.palette, r.pupil, r.tier, r.one_in);
    return out;
}

// the full set of values hex_roll(seed) would morph him into (pet_param_count() floats)
static std::vector<float> rolled;
EMSCRIPTEN_KEEPALIVE float* hex_roll_values(unsigned seed) {
    rolled.resize(pet_param_count());
    for (int k = 0; k < (int)rolled.size(); k++) rolled[k] = P ? pet_param_get(P, k) : 0.f;
    pet_roll_t r; pet_roll(seed, rolled.data(), &r);
    return rolled.data();
}

// ---- his memory: who he is and the bond he's grown with you. Save when hex_memory_due() says so.
static std::vector<unsigned char> mem(16384);
static int memLen = 0;
EMSCRIPTEN_KEEPALIVE int hex_memory_due(void) { return P ? pet_memory_should_save(P) : 0; }
// returns the bytes (length from hex_memory_len)
EMSCRIPTEN_KEEPALIVE unsigned char* hex_memory_save(void) {
    memLen = P ? pet_memory_save(P, mem.data(), (int)mem.size()) : 0;
    return mem.data();
}
EMSCRIPTEN_KEEPALIVE int hex_memory_len(void) { return memLen; }
// the page copies the saved bytes into hex_memory_buf(), then calls this; 1 = he remembers you
EMSCRIPTEN_KEEPALIVE unsigned char* hex_memory_buf(void) { return mem.data(); }
EMSCRIPTEN_KEEPALIVE int hex_memory_load(int len) {
    if (!P || len <= 0 || len > (int)mem.size()) return 0;
    return pet_memory_load(P, mem.data(), len);
}

// a new screen size (the window was resized): the same Hex, values and memory carried over, no start-up;
// returns where his frames are written now
EMSCRIPTEN_KEEPALIVE unsigned char* hex_resize(int size, unsigned seed) {
    if (!P) return hex_init(size, seed);
    int n = pet_param_count();
    std::vector<float> v(n);
    for (int k = 0; k < n; k++) v[k] = pet_param_get(P, k);
    int len = pet_memory_save(P, mem.data(), (int)mem.size());
    pet_destroy(P);
    S = size; P = pet_create(S, S, seed); frame.assign((size_t)S * S * 4, 0);
    for (int k = 0; k < n; k++) pet_param_set(P, k, v[k]);
    if (len > 0) pet_memory_load(P, mem.data(), len);
    pet_set_auto(P, 1);
    pet_feed_presence(P, 1);
    return frame.data();
}

// ---- start-ups: his very first one (the speck of light); every later launch, the power-on (a speck pops, swells
// into a little Saturn, and its ring lands as his eyes); or the tired wake-up (the end of a nap)
EMSCRIPTEN_KEEPALIVE void hex_play_boot(float one_in) { if (P) pet_play_boot(P, one_in); }
EMSCRIPTEN_KEEPALIVE void hex_play_wakeup(void) { if (P) pet_play_wakeup(P); }
EMSCRIPTEN_KEEPALIVE void hex_play_poweron(void) { if (P) pet_play_poweron(P); }

// ---- sound: his own little sounds (the engine synthesises them), mono 16-bit
static std::vector<int16_t> pcm;
EMSCRIPTEN_KEEPALIVE int16_t* hex_audio(int frames, int rate) {
    if ((int)pcm.size() < frames) pcm.resize(frames);
    if (P) pet_audio_render(P, pcm.data(), frames, rate);
    else std::fill(pcm.begin(), pcm.end(), 0);
    return pcm.data();
}
EMSCRIPTEN_KEEPALIVE void hex_mute(int muted) { if (P) pet_set_muted(P, muted, 0); }
// a click on him at (x, y) in face units: he looks there and reacts
EMSCRIPTEN_KEEPALIVE void hex_poke(float x, float y, float strength) { if (P) pet_poke(P, x, y, strength); }
EMSCRIPTEN_KEEPALIVE void hex_event(int ev, float intensity) { if (P) pet_event(P, (pet_event_t)ev, intensity); }
// his window being dragged about (acceleration in g, screen axes, y up): his eyes jiggle with it
EMSCRIPTEN_KEEPALIVE void hex_carried(float ax, float ay) { if (P) pet_feed_carried(P, ax, ay); }

}

// (the customiser: his moods by name, so the preview can follow the real Hex's)
extern "C" {
EMSCRIPTEN_KEEPALIVE int hex_expr_count(void) { return PET_EXPR_COUNT; }
EMSCRIPTEN_KEEPALIVE const char* hex_expr_name(int e) { return pet_expr_name(e); }
}

// (the Animate studio: Hex packs, his own animations and faces to copy)
extern "C" {
EMSCRIPTEN_KEEPALIVE int hex_custom_load(const uint8_t* bytes, int len) { return P ? pet_custom_load(P, bytes, (size_t)len) : 0; }
EMSCRIPTEN_KEEPALIVE int hex_custom_play(int clip) { return P ? pet_custom_play(P, clip) : 0; }
EMSCRIPTEN_KEEPALIVE int hex_custom_play_from(int clip, float from) { return P ? pet_custom_play_from(P, clip, from) : 0; }
EMSCRIPTEN_KEEPALIVE int hex_custom_seek(int clip, float at) { return P ? pet_custom_seek(P, clip, at) : 0; }
EMSCRIPTEN_KEEPALIVE void hex_custom_stop(void) { if (P) pet_custom_stop(P); }
EMSCRIPTEN_KEEPALIVE int hex_custom_playing(void) { return P ? pet_custom_playing(P) : -1; }
EMSCRIPTEN_KEEPALIVE void hex_custom_hold(const float* pose) { if (P) pet_custom_hold(P, pose); }
EMSCRIPTEN_KEEPALIVE int hex_custom_trigger(int trigger, int detail) { return P ? pet_custom_trigger(P, trigger, detail) : 0; }
EMSCRIPTEN_KEEPALIVE int hex_story_count(void) { return pet_story_count(); }
EMSCRIPTEN_KEEPALIVE const char* hex_story_name(int id) { const char* s = pet_story_name(id); return s ? s : ""; }
EMSCRIPTEN_KEEPALIVE int hex_story_keys(int id, float* out, int max) { return pet_story_keys(id, out, max); }
EMSCRIPTEN_KEEPALIVE int hex_face_total(void) { return pet_face_total(); }
EMSCRIPTEN_KEEPALIVE const char* hex_face_name(int face) { return pet_face_name(face); }
EMSCRIPTEN_KEEPALIVE void hex_face_pose(int face, float* out) { pet_face_pose(face, out); }
}
