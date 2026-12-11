// Hex packs (core/src/pet_custom.h): a pack built here is loaded, played, triggered and refused when it's bad.
// Run by `make check`.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <vector>

#include "pet.h"

namespace {
struct W {
    std::vector<uint8_t> b;
    void u8(int v) { b.push_back((uint8_t)v); }
    void u16(int v) { u8(v & 255), u8(v >> 8 & 255); }
    void u32(uint32_t v) { u16((int)(v & 0xffff)), u16((int)(v >> 16)); }
    void f32(float f) { uint32_t u; std::memcpy(&u, &f, 4); u32(u); }
    void name(const char* s) { u8((int)std::strlen(s)); for (const char* c = s; *c; c++) u8(*c); }
    void section(int tag, const W& s) { u8(tag), u32((uint32_t)s.b.size()), b.insert(b.end(), s.b.begin(), s.b.end()); }
};
std::vector<uint8_t> pack(const W& body) {
    uint32_t h = 2166136261u;
    for (uint8_t c : body.b) h = (h ^ c) * 16777619u;
    W out;
    out.u8('H'), out.u8('X'), out.u8('P'), out.u8(1);
    out.u32((uint32_t)body.b.size()), out.u32(h);
    out.b.insert(out.b.end(), body.b.begin(), body.b.end());
    return out.b;
}
int fails = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) fails++;
}
std::vector<uint8_t> frame(pet_t* p) {
    std::vector<uint8_t> fb(240 * 240 * 4);
    pet_render(p, fb.data(), 240 * 4, 0, 0, 240, 240, PET_FMT_RGBA8888, 1);
    return fb;
}
}  // namespace

int main() {
    pet_t* p = pet_create(240, 240, 7);
    for (int i = 0; i < 600; i++) pet_update(p, 1.f / 60.f);  // (past the boot)

    // two poses (wide open; squeezed shut), a clip between them with a Bézier, a blink and a buzz, a poke rule,
    // an idle, and a redo of idle bit 0 (Look around)
    W poses, clips, idles, rules, redos;
    poses.u16(2);
    poses.name("Wide"), poses.u8(2), poses.u8(6), poses.u8(0), poses.f32(1.6f), poses.u8(8), poses.u8(0), poses.f32(1.4f);
    poses.name("Shut"), poses.u8(1), poses.u8(0), poses.u8(0), poses.f32(1.f);
    clips.u16(1);
    clips.name("Boop"), clips.f32(1.0f), clips.u8(0);
    clips.u16(2);
    clips.f32(0.f), clips.u16(0), clips.u8(2), clips.f32(0.4f), clips.f32(0.f), clips.f32(0.2f), clips.f32(1.f);
    clips.f32(0.8f), clips.u16(1), clips.u8(0), clips.f32(0), clips.f32(0), clips.f32(1), clips.f32(1);
    clips.u16(2);
    clips.f32(0.2f), clips.u8(1), clips.f32(0.1f), clips.f32(1.f), clips.f32(0.f);   // ACT_BLINK
    clips.f32(0.5f), clips.u8(16), clips.f32(0.5f), clips.f32(0.1f), clips.f32(0.f);  // ACT_BUZZ
    clips.u16(0);
    idles.u8(0), idles.u16(1), idles.u16(0), idles.f32(1.f), idles.u16(0), idles.u8(1);
    rules.u16(1);
    rules.u8(0), rules.u16(0xffff), rules.u8(0), rules.u16(0), rules.u8(0), rules.u8(100), rules.u16(0), rules.u8(1), rules.u16(0), rules.u16(0);
    redos.u16(1), redos.u16(0), redos.u16(0);
    W body;
    body.section(1, poses), body.section(3, clips), body.section(4, idles), body.section(5, rules), body.section(6, redos);
    body.section(99, W{{1, 2, 3}});  // (a section from a newer app: skipped)
    std::vector<uint8_t> good = pack(body);

    std::vector<uint8_t> bad = good;
    bad.back() ^= 1;
    check(pet_custom_load(p, bad.data(), bad.size()) == 0, "a damaged pack is refused");
    std::vector<uint8_t> cut(good.begin(), good.end() - 3);
    check(pet_custom_load(p, cut.data(), cut.size()) == 0, "a cut-off pack is refused");
    check(pet_custom_load(p, good.data(), good.size()) == 1, "a good pack loads");
    std::printf("     (%zu bytes)\n", good.size());

    const std::vector<uint8_t> before = frame(p);
    check(pet_custom_play(p, 0) == 1 && pet_custom_playing(p) == 0, "a clip plays");
    for (int i = 0; i < 24; i++) pet_update(p, 1.f / 60.f);
    check(frame(p) != before, "and changes how he looks");
    for (int i = 0; i < 60; i++) pet_update(p, 1.f / 60.f);
    check(pet_custom_playing(p) == -1, "and ends by itself");
    check(pet_custom_play(p, 5) == 0, "a clip that isn't there doesn't play");

    for (int i = 0; i < 300; i++) pet_update(p, 1.f / 60.f);
    pet_event(p, PET_EVENT_POKE, 0.6f);
    check(pet_custom_playing(p) == 0, "a poke plays the owner's reaction instead");
    pet_custom_stop(p);
    check(pet_custom_playing(p) == -1, "and stops when asked");

    for (int i = 0; i < 300; i++) pet_update(p, 1.f / 60.f);
    pet_play_idle_anim(p, 0);
    check(pet_custom_playing(p) == 0, "a redone idle plays the owner's version");
    pet_custom_stop(p);

    float pose[48];
    pet_face_pose(PET_EXPR_SURPRISED, pose);
    pet_custom_hold(p, pose);
    pet_update(p, 1.f / 60.f);
    for (int i = 0; i < 30; i++) pet_update(p, 1.f / 60.f);
    const std::vector<uint8_t> held = frame(p);
    for (int i = 0; i < 120; i++) pet_update(p, 1.f / 60.f);
    check(frame(p) == held, "a held pose stays perfectly still (no blinks, glances or breathing)");
    {  // the same pose held on a Hex in another mood looks the same: his mood's touches stay off it
        pet_t* q = pet_create(240, 240, 7);
        for (int i = 0; i < 6; i++) pet_event(q, PET_EVENT_POKE, 1.f), pet_update(q, 0.3f);
        pet_set_expression(q, PET_EXPR_ANGRY, 0.f);
        for (int i = 0; i < 600; i++) pet_update(q, 1.f / 60.f);
        pet_custom_hold(q, pose);
        for (int i = 0; i < 151; i++) pet_update(q, 1.f / 60.f);
        const std::vector<uint8_t> other = frame(q);
        size_t diff = 0;
        for (size_t i = 0; i < other.size(); i++) diff += other[i] != held[i];
        if (diff) {
            int x0 = 999, y0 = 999, x1 = -1, y1 = -1;
            for (size_t i = 0; i < other.size(); i++)
                if (other[i] != held[i]) { int px = (int)(i / 4) % 240, py = (int)(i / 4) / 240; x0 = std::min(x0, px), x1 = std::max(x1, px), y0 = std::min(y0, py), y1 = std::max(y1, py); }
            std::printf("    (%zu bytes differ, in x %d..%d y %d..%d)\n", diff, x0, x1, y0, y1);
        }
        check(diff == 0, "a held pose ignores his mood");
        pet_destroy(q);
    }
    {  // what plays is what was held: a clip showing one pose looks just like that pose held still (paused)
        W ps, cs;
        ps.u16(1), ps.name("Wide"), ps.u8(2), ps.u8(6), ps.u8(0), ps.f32(1.5f), ps.u8(0), ps.u8(0), ps.f32(0.4f);
        cs.u16(2), cs.name("Hold"), cs.f32(3.f), cs.u8(1), cs.u16(1);
        cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.u16(0), cs.u16(0);
        cs.name("Once"), cs.f32(1.f), cs.u8(0), cs.u16(1);  // (not looping: its pose shows to the very end)
        cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.u16(0), cs.u16(0);
        W bd;
        bd.section(1, ps), bd.section(3, cs);
        const std::vector<uint8_t> pk = pack(bd);
        pet_t* a = pet_create(240, 240, 7);
        pet_t* b = pet_create(240, 240, 7);
        for (pet_t* x : {a, b}) {
            for (int i = 0; i < 600; i++) pet_update(x, 1.f / 60.f);
            pet_custom_load(x, pk.data(), pk.size());
        }
        float want[48];
        pet_face_pose(PET_EXPR_NEUTRAL, want);
        for (int e = 0; e < 2; e++) want[e * 24 + 6] = 1.5f, want[e * 24 + 0] = 0.4f;
        pet_custom_hold(a, want);
        pet_custom_play(b, 0);
        for (int i = 0; i < 90; i++) pet_update(a, 1.f / 60.f), pet_update(b, 1.f / 60.f);
        const std::vector<uint8_t> fa = frame(a), fb = frame(b);
        size_t diff = 0;
        int most = 0;
        for (size_t i = 0; i < fa.size(); i++) diff += fa[i] != fb[i], most = std::max(most, std::abs(fa[i] - fb[i]));
        if (diff) std::printf("    (%zu bytes differ, by at most %d of 255: edge rounding)\n", diff, most);
        check(most <= 24, "a playing clip shows its pose just as it looks paused");
        pet_custom_play(b, 1);
        for (int i = 0; i < 58; i++) pet_update(a, 1.f / 60.f), pet_update(b, 1.f / 60.f);
        const std::vector<uint8_t> ea = frame(a), eb = frame(b);
        int most2 = 0;
        for (size_t i = 0; i < ea.size(); i++) most2 = std::max(most2, std::abs(ea[i] - eb[i]));
        check(most2 <= 24, "its last pose shows fully right up to its end");
        for (int i = 0; i < 30; i++) pet_update(b, 1.f / 60.f);
        check(pet_custom_playing(b) == -1, "then he's handed back");
        pet_destroy(a), pet_destroy(b);
    }
    {  // started part-way in (play from the playhead): from then on, just as if it had played from the start
        W ps, cs;
        ps.u16(2), ps.name("Wide"), ps.u8(1), ps.u8(6), ps.u8(0), ps.f32(1.5f), ps.name("Tall"), ps.u8(1), ps.u8(7), ps.u8(0), ps.f32(1.5f);
        cs.u16(1), cs.name("Two"), cs.f32(3.f), cs.u8(0), cs.u16(2);
        cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.f32(2.f), cs.u16(1), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.u16(0), cs.u16(0);
        W bd;
        bd.section(1, ps), bd.section(3, cs);
        const std::vector<uint8_t> pk = pack(bd);
        pet_t* a = pet_create(240, 240, 7);
        pet_t* b = pet_create(240, 240, 7);
        for (pet_t* x : {a, b}) {
            for (int i = 0; i < 600; i++) pet_update(x, 1.f / 60.f);
            pet_custom_load(x, pk.data(), pk.size());
        }
        pet_custom_play(a, 0);
        for (int i = 0; i < 90; i++) pet_update(a, 1.f / 60.f), pet_update(b, 1.f / 60.f);  // (a is 1.5 s in)
        check(pet_custom_play_from(b, 0, 1.5f) == 1, "a clip can start part-way in");
        for (int i = 0; i < 45; i++) pet_update(a, 1.f / 60.f), pet_update(b, 1.f / 60.f);  // (both 2.25 s in)
        const std::vector<uint8_t> fa = frame(a), fb = frame(b);
        int most = 0;
        for (size_t i = 0; i < fa.size(); i++) most = std::max(most, std::abs(fa[i] - fb[i]));
        check(most <= 24, "and from there looks just as if it had played from the start");
        pet_destroy(a), pet_destroy(b);
    }
    {  // the studio's play, stop, hold, play: no frame of his own face sneaks in between (a smile's lower lid showed
       // for a frame or two when a clip started from a held pose)
        W ps, cs;
        ps.u16(2), ps.name("Smile"), ps.u8(1), ps.u8(3), ps.u8(0), ps.f32(0.6f), ps.name("Plain"), ps.u8(1), ps.u8(3), ps.u8(0), ps.f32(0.f);
        cs.u16(2);
        cs.name("Smile"), cs.f32(1.f), cs.u8(0), cs.u16(1), cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1), cs.u16(0), cs.u16(0);
        cs.name("Plain"), cs.f32(2.f), cs.u8(0), cs.u16(1), cs.f32(0.f), cs.u16(1), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1), cs.u16(0), cs.u16(0);
        W bd;
        bd.section(1, ps), bd.section(3, cs);
        const std::vector<uint8_t> pk = pack(bd);
        pet_t* x = pet_create(240, 240, 5);
        for (int i = 0; i < 600; i++) pet_update(x, 1.f / 60.f);
        pet_custom_load(x, pk.data(), pk.size());
        pet_custom_play(x, 0);
        for (int i = 0; i < 50; i++) pet_update(x, 1.f / 60.f);
        pet_custom_stop(x);
        float plain[48];
        pet_face_pose(PET_EXPR_NEUTRAL, plain);
        for (int e = 0; e < 2; e++) plain[e * 24 + 3] = 0.f;
        pet_custom_hold(x, plain);
        for (int i = 0; i < 60; i++) pet_update(x, 1.f / 60.f);
        const std::vector<uint8_t> held = frame(x);
        pet_custom_play(x, 1);
        size_t worst = 0;
        for (int i = 0; i < 30; i++) {
            pet_update(x, 1.f / 60.f);
            const std::vector<uint8_t> f = frame(x);
            size_t n = 0;
            for (size_t j = 0; j < f.size(); j++) n += std::abs(f[j] - held[j]) > 24;
            worst = std::max(worst, n);
        }
        std::printf("    (most changed from the held pose in its first half second: %zu bytes)\n", worst);
        check(worst < 200, "a clip started from a held pose carries straight on from it (no frame of his own face)");
        pet_destroy(x);
    }
    {  // played from the studio's paused pose, a clip ends paused on its last frame: his own look (his mood's
       // lower lid, blinks) doesn't come back for a moment before the studio shows the end again
        pet_t* q = pet_create(240, 240, 7);
        for (int i = 0; i < 600; i++) pet_update(q, 1.f / 60.f);
        pet_custom_load(q, good.data(), good.size());
        float hp[48];
        pet_face_pose(PET_EXPR_NEUTRAL, hp);
        pet_custom_hold(q, hp);
        for (int i = 0; i < 30; i++) pet_update(q, 1.f / 60.f);
        pet_custom_play(q, 0);
        for (int i = 0; i < 61; i++) pet_update(q, 1.f / 60.f);  // (just past its 1 s)
        const std::vector<uint8_t> end = frame(q);
        bool same = true;
        for (int i = 0; i < 90; i++) { pet_update(q, 1.f / 60.f); same = same && frame(q) == end; }
        check(same, "played from a paused pose, it ends paused on its last frame");
        pet_custom_hold(q, nullptr);
        for (int i = 0; i < 90; i++) pet_update(q, 1.f / 60.f);
        check(frame(q) != end, "and let go, he lives again");
        pet_destroy(q);
    }
    {  // on the way from open eyes to his ∩ squint the lower lid's cut (an in-between of LID_B) never shows: a
       // clip shows no more of it than its two poses have, so mid-way he looks just like open eyes there
        W ps, cs;
        ps.u16(2);
        ps.name("Open"), ps.u8(0);
        ps.name("Squint"), ps.u8(1), ps.u8(3), ps.u8(0), ps.f32(1.f);
        auto mk = [&](int second) {
            W c;
            c.u16(1);
            c.name("Go"), c.f32(1.f), c.u8(0);
            c.u16(2);
            c.f32(0.f), c.u16(0), c.u8(0), c.f32(0), c.f32(0), c.f32(1), c.f32(1);
            c.f32(1.f), c.u16((uint16_t)second), c.u8(0), c.f32(0), c.f32(0), c.f32(1), c.f32(1);
            c.u16(0), c.u16(0);
            W b;
            b.section(1, ps), b.section(3, c);
            return pack(b);
        };
        auto at = [&](const std::vector<uint8_t>& pk, float t) {
            pet_t* q = pet_create(240, 240, 7);
            for (int i = 0; i < 600; i++) pet_update(q, 1.f / 60.f);
            pet_custom_load(q, pk.data(), pk.size());
            pet_custom_seek(q, 0, t);
            const std::vector<uint8_t> f = frame(q);
            pet_destroy(q);
            return f;
        };
        const std::vector<uint8_t> toSquint = mk(1), stay = mk(0);
        size_t diff = 0;
        for (float t : {0.2f, 0.25f, 0.3f}) {  // (past its 0.15 s blend in; from 0.3 his squint itself starts)
            const std::vector<uint8_t> a = at(toSquint, t), b = at(stay, t);
            size_t d = 0;
            for (size_t i = 0; i < a.size(); i++) d += a[i] != b[i];
            diff += d;
        }
        std::printf("    (%zu bytes differ)\n", diff);
        check(diff <= 8, "no cut lower lid flashes up on the way to his squint");  // (a few edge pixels)
        {  // but a lower lid the owner set does show as it plays (not only paused)
            W p2;
            p2.u16(2);
            p2.name("Open"), p2.u8(0);
            p2.name("Lifted"), p2.u8(1), p2.u8(3), p2.u8(0), p2.f32(0.3f);
            auto mk2 = [&](int pose) {
                W c;
                c.u16(1);
                c.name("Stay"), c.f32(1.f), c.u8(0);
                c.u16(2);
                c.f32(0.f), c.u16((uint16_t)pose), c.u8(0), c.f32(0), c.f32(0), c.f32(1), c.f32(1);
                c.f32(1.f), c.u16((uint16_t)pose), c.u8(0), c.f32(0), c.f32(0), c.f32(1), c.f32(1);
                c.u16(0), c.u16(0);
                W b;
                b.section(1, p2), b.section(3, c);
                return pack(b);
            };
            auto playAt = [&](const std::vector<uint8_t>& pk) {
                pet_t* q = pet_create(240, 240, 7);
                for (int i = 0; i < 600; i++) pet_update(q, 1.f / 60.f);
                pet_custom_load(q, pk.data(), pk.size());
                pet_custom_play(q, 0);
                for (int i = 0; i < 30; i++) pet_update(q, 1.f / 60.f);
                const std::vector<uint8_t> f = frame(q);
                pet_destroy(q);
                return f;
            };
            const std::vector<uint8_t> lifted = playAt(mk2(1)), open = playAt(mk2(0));
            size_t d = 0;
            for (size_t i = 0; i < lifted.size(); i++) d += lifted[i] != open[i];
            std::printf("    (%zu bytes differ)\n", d);
            check(d > 2000, "a lower lid the owner lifted shows while playing");
        }
    }
    {  // the clip's own switches: 8 over his own face (its changes added on), 4 his life carries on over it
        auto clipPack = [](int flags, float wide = 1.5f) {
            W ps, cs;
            ps.u16(1), ps.name("Wide"), ps.u8(1), ps.u8(6), ps.u8(0), ps.f32(wide);
            cs.u16(1), cs.name("Steady"), cs.f32(4.f), cs.u8((uint8_t)flags), cs.u16(2);
            cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
            cs.f32(4.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
            cs.u16(0), cs.u16(0);
            W bd;
            bd.section(1, ps), bd.section(3, cs);
            return pack(bd);
        };
        auto fresh = [](const std::vector<uint8_t>& pk) {
            pet_t* x = pet_create(240, 240, 11);
            for (int i = 0; i < 600; i++) pet_update(x, 1.f / 60.f);
            pet_custom_load(x, pk.data(), pk.size());
            return x;
        };
        const std::vector<uint8_t> over = clipPack(8 | 4), overNarrow = clipPack(8 | 4, 0.7f), plain = clipPack(0), life = clipPack(4);
        auto px = [](const std::vector<uint8_t>& x, const std::vector<uint8_t>& y) {
            size_t n = 0;
            for (size_t i = 0; i < x.size(); i++) n += std::abs(x[i] - y[i]) > 24;
            return n;
        };
        pet_t* a = fresh(over);
        pet_t* b = fresh(overNarrow);
        pet_t* c = fresh(plain);
        pet_t* d = fresh(clipPack(0, 0.7f));
        for (pet_t* x : {a, b, c, d}) pet_custom_play(x, 0);
        for (int i = 0; i < 60; i++) for (pet_t* x : {a, b, c, d}) pet_update(x, 1.f / 60.f);
        check(frame(a) == frame(b), "played over his face, a steady clip leaves his face as it is (whatever its pose)");
        check(px(frame(c), frame(d)) > 500, "(played as its own face, its pose shows)");
        pet_t* q = fresh(plain);
        pet_t* l = fresh(life);
        pet_custom_play(q, 0), pet_custom_play(l, 0);
        int qMoves = 0, lMoves = 0;
        std::vector<uint8_t> q0, l0;
        for (int i = 0; i < 200; i++) {
            pet_update(q, 1.f / 60.f), pet_update(l, 1.f / 60.f);
            if (i == 20) q0 = frame(q), l0 = frame(l);
            if (i > 20 && i % 10 == 0) qMoves = std::max(qMoves, (int)px(frame(q), q0)), lMoves = std::max(lMoves, (int)px(frame(l), l0));
        }
        std::printf("    (most changed over 3 s: %d bytes with his life off, %d with it on)\n", qMoves, lMoves);
        check(lMoves > 4 * qMoves + 50, "with his life on he keeps moving (blinks, breathing) over a steady clip, unlike with it off");
        for (pet_t* x : {a, b, c, d, q, l}) pet_destroy(x);
    }
    {  // paused part-way in (the studio's timeline, pet_custom_seek): just as playing shows it there, actions too,
       // and still while paused
        W ps, cs;
        ps.u16(1), ps.name("Wide"), ps.u8(1), ps.u8(6), ps.u8(0), ps.f32(1.3f);
        cs.u16(1), cs.name("Look"), cs.f32(3.f), cs.u8(0), cs.u16(1);
        cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.u16(3);
        cs.f32(0.4f), cs.u8(7), cs.f32(0.9f), cs.f32(0.3f), cs.f32(0.4f);  // look right, gliding
        cs.f32(0.9f), cs.u8(2), cs.f32(1.f), cs.f32(0), cs.f32(0);          // a bounce
        cs.f32(1.0f), cs.u8(1), cs.f32(0.1f), cs.f32(1.f), cs.f32(0);       // a blink
        cs.u16(0);
        W bd;
        bd.section(1, ps), bd.section(3, cs);
        const std::vector<uint8_t> pk = pack(bd);
        pet_t* a = pet_create(240, 240, 7);
        pet_t* b = pet_create(240, 240, 7);
        for (pet_t* x : {a, b}) {
            for (int i = 0; i < 600; i++) pet_update(x, 1.f / 60.f);
            pet_custom_load(x, pk.data(), pk.size());
        }
        pet_custom_play(a, 0);
        for (int i = 0; i < 63; i++) pet_update(a, 1.f / 60.f);  // (1.05 s in: looking right, mid-bounce, mid-blink)
        check(pet_custom_seek(b, 0, 1.05f) == 1, "an animation can be paused part-way in");
        const std::vector<uint8_t> fa = frame(a), fb = frame(b);
        int most = 0;
        size_t diff = 0;
        for (size_t i = 0; i < fa.size(); i++) diff += fa[i] != fb[i], most = std::max(most, std::abs(fa[i] - fb[i]));
        if (diff) std::printf("    (%zu bytes differ, by at most %d of 255)\n", diff, most);
        check(most <= 40 && diff < fa.size() / 50, "paused, he looks just as playing shows him there (its actions too)");
        pet_t* c = pet_create(240, 240, 7);
        for (int i = 0; i < 600; i++) pet_update(c, 1.f / 60.f);
        pet_custom_load(c, pk.data(), pk.size());
        pet_custom_seek(c, 0, 0.2f);  // (before the look: eyes ahead)
        const std::vector<uint8_t> fc = frame(c);
        size_t changed = 0;
        for (size_t i = 0; i < fa.size(); i++) changed += fa[i] != fc[i];
        check(changed > fa.size() / 100, "and the look shows (different from before it)");
        for (int i = 0; i < 60; i++) pet_update(b, 1.f / 60.f);
        check(frame(b) == fb, "and he stays just so while paused");
        pet_custom_hold(b, nullptr);
        check(pet_custom_playing(b) == -1, "let go of: the animation ends and he goes on");
        pet_destroy(a), pet_destroy(b), pet_destroy(c);
    }
    {  // as on the board: whatever state he's in when it starts (tilted, hearing music, mid-idle, asleep,
       // face down, showing his battery, just poked), the animation plays just as it does on a calm Hex
        W ps, cs;
        ps.u16(1), ps.name("Wide"), ps.u8(2), ps.u8(6), ps.u8(0), ps.f32(1.5f), ps.u8(0), ps.u8(0), ps.f32(0.4f);
        cs.u16(1), cs.name("Hold"), cs.f32(3.f), cs.u8(1), cs.u16(1);
        cs.f32(0.f), cs.u16(0), cs.u8(0), cs.f32(0), cs.f32(0), cs.f32(1), cs.f32(1);
        cs.u16(0), cs.u16(0);
        W bd;
        bd.section(1, ps), bd.section(3, cs);
        const std::vector<uint8_t> pk = pack(bd);
        struct Case {
            const char* what;
            void (*before)(pet_t*);
            void (*feed)(pet_t*, int);
        };
        static const Case cases[] = {
            {"tilted, hearing music, mid-idle", [](pet_t* x) { pet_play_idle_anim(x, 0); },
             [](pet_t* x, int i) { pet_feed_motion(x, 0.35f, -0.2f, 0.9f, 4.f, -3.f, 1.f), pet_feed_sound(x, -38.f + 6.f * std::sin(i * 0.3f)); }},
            {"asleep", [](pet_t* x) { pet_event(x, PET_EVENT_SLEEP, 1.f); }, nullptr},
            {"face down", nullptr, [](pet_t* x, int) { pet_feed_motion(x, 0.f, 0.f, -1.f, 0.f, 0.f, 0.f); }},
            {"showing his battery", [](pet_t* x) { pet_event(x, PET_EVENT_BATTERY, 1.f); }, nullptr},
            {"just poked", [](pet_t* x) { pet_event(x, PET_EVENT_POKE, 1.f); }, nullptr},
            {"cold and shivering", [](pet_t* x) { pet_event(x, PET_EVENT_COLD, 1.f); }, nullptr},
        };
        for (const Case& k : cases) {
            pet_t* calm = pet_create(240, 240, 7);
            pet_t* busy = pet_create(240, 240, 11);
            auto step = [&](int i) {
                pet_update(calm, 1.f / 60.f);
                if (k.feed) k.feed(busy, i);
                pet_update(busy, 1.f / 60.f);
            };
            for (int i = 0; i < 900; i++) step(i);
            if (k.before) k.before(busy);
            for (int i = 0; i < 90; i++) step(i);
            for (pet_t* x : {calm, busy}) pet_custom_load(x, pk.data(), pk.size()), pet_custom_play(x, 0);
            for (int i = 0; i < 60; i++) step(i);
            const std::vector<uint8_t> fc = frame(calm), fbz = frame(busy);
            size_t diff = 0;
            int most = 0;
            for (size_t i = 0; i < fc.size(); i++) diff += fc[i] != fbz[i], most = std::max(most, std::abs(fc[i] - fbz[i]));
            if (most > 24) std::printf("    (%zu bytes differ, by up to %d)\n", diff, most);
            char what[96];
            std::snprintf(what, sizeof what, "it plays the same on a Hex that's %s", k.what);
            check(most <= 24, what);
            pet_destroy(calm), pet_destroy(busy);
        }
    }
    pet_custom_hold(p, nullptr);
    check(held != before, "a held pose shows");

    check(pet_story_count() > 64 && pet_story_name(64) && std::strstr(pet_story_name(64), "Wake"), "his animations are listed");
    float keys[7 * 64];
    check(pet_story_keys(64, keys, 64) > 2, "and their keys can be copied");
    check(pet_face_total() > 21 && std::strlen(pet_face_name(1)) > 0, "his faces are listed");

    check(pet_custom_load(p, nullptr, 0) == 1 && pet_custom_play(p, 0) == 0, "an empty pack puts him back");
    pet_destroy(p);
    std::printf(fails ? "%d failed\n" : "all good\n", fails);
    return fails ? 1 : 0;
}
