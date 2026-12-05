// The ASCII face's art (look.style = ASCII). This style is its own design, not a filter over the
// vector eyes: its shapes are hand-made sprites on a chunky grid (kPixN big pixels across), and
// pet.cpp (buildPixel) draws each big pixel as two characters picked by what it is: an edge
// (/ \ | - _, by which neighbours are inside), the eye's fill (=, or - where it's shaded), a pupil
// (@, with a * glint) or a little extra (tears, bubbles, sparkles).
//
// Every sprite is the screen-left eye; the right eye is its mirror image unless a face gives it one
// of its own. In the rows, '.' is nothing, 'E' the eye and 'D' its shaded underside. To change a
// face, edit its rows here (they needn't all be the same width as other sprites, but every row of
// one sprite must be); which sprite each expression uses is decided in pet.cpp.
#pragma once

#include <cstdint>
#include <cstring>

namespace dp {

constexpr int kPixN = 23;      // big pixels across the screen: fewer makes it chunkier
constexpr float kPixHz = 15.f;  // it moves on a game-like 15 Hz tick, a whole big pixel at a time

enum PixPupil : int8_t { PUP_NONE = -1, PUP_NORMAL, PUP_BIG, PUP_SMALL, PUP_DOT };

struct PixSprite {
    const char* rows[14];  // up to 14 rows, top first
    int8_t pupil;  // what size the pupil is (PUP_NONE: none shows, e.g. shut or smiling arcs)
    int8_t px, py;  // where it rests, in big pixels from the middle (+ toward the nose, + down)
};

// ---- eyes
// open, in different builds
constexpr PixSprite kPixNeutral = {{"..EEEEE..", ".EEEEEEE.", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                    "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixRound = {{"...EEE...", ".EEEEEEE.", ".EEEEEEE.", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                  "EEEEEEEEE", ".EEEEEEE.", ".DDDDDDD.", "...DDD..."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixBlock = {{".EEEEEEE.", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                  "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixWide = {{"...EEEE...", ".EEEEEEEE.", ".EEEEEEEE.", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", ".EEEEEEEE.", ".DDDDDDDD.", "...DDDD..."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixTall = {{"..EEE..", ".EEEEE.", "EEEEEEE", "EEEEEEE", "EEEEEEE", "EEEEEEE", "EEEEEEE",
                                 "EEEEEEE", "EEEEEEE", "EEEEEEE", ".DDDDD.", "..DDD.."}, PUP_DOT, 0, 0};
// smiling: the cheeks push the bottom up
constexpr PixSprite kPixHappy = {{"..EEEEE..", ".EEEEEEE.", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEE...EEE"}, PUP_NORMAL, 0, -1};
constexpr PixSprite kPixGlad = {{"..EEEEE..", ".EEEEEEE.", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EE.....EE"}, PUP_NORMAL, 0, -1};
constexpr PixSprite kPixDelight = {{"...EEEE...", ".EEEEEEEE.", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", "EEEEEEEEEE", "EEE....EEE"}, PUP_BIG, 0, -1};
constexpr PixSprite kPixSly = {{"EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEE...EEE"}, PUP_NORMAL, 1, -1};
// shut, smiling: arcs
constexpr PixSprite kPixJoy = {{"...EEE...", "..EEEEE..", ".EEE.EEE.", "EEE...EEE", "EE.....EE"}, PUP_NONE, 0, 0};
constexpr PixSprite kPixArch = {{"..EEEEE..", ".EEEEEEE.", "EEE...EEE", "EE.....EE", "E.......E"}, PUP_NONE, 0, 0};
constexpr PixSprite kPixBeam = {{"....EE....", "...EEEE...", "..EEEEEE..", ".EEE..EEE.", "EEE....EEE", "EE......EE"}, PUP_NONE, 0, 0};
// lids: sad (the inner corner raised), worried, angry (the inner corner down), heavy, squinting
constexpr PixSprite kPixSad = {{".......EE", ".....EEEE", "...EEEEEE", ".EEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_NORMAL, 0, 1};
constexpr PixSprite kPixGlum = {{".....EEEE", "...EEEEEE", ".EEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.",
                                 "..DDDDD.."}, PUP_NORMAL, 0, 1};
constexpr PixSprite kPixWorried = {{"......EE.", "....EEEEE", "..EEEEEEE", ".EEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                    "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_SMALL, 0, 0};
constexpr PixSprite kPixAngry = {{"EE.......", "EEEE.....", "EEEEEE...", "EEEEEEEE.", "EEEEEEEEE", "EEEEEEEEE",
                                  "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_SMALL, 1, 1};
constexpr PixSprite kPixFurious = {{"EEE......", "EEEEEE...", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE",
                                    "EEEEEEEEE", ".DDDDDDD."}, PUP_SMALL, 1, 0};
constexpr PixSprite kPixHeavy = {{"EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixLidded = {{"EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.",
                                   "..DDDDD.."}, PUP_NORMAL, 0, 0};
constexpr PixSprite kPixSleepy = {{"...EEEEEE", ".EEEEEEEE", "EEEEEEEEE", "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."},
                                  PUP_NORMAL, 0, 1};
constexpr PixSprite kPixDrowsy = {{".EEEEEEEE", "EEEEEEEEE", ".DDDDDDD.", "..DDDDD.."}, PUP_NORMAL, 0, 1};
// shut: asleep (a bowl), squeezed (> <)
constexpr PixSprite kPixShut = {{"E.......E", ".EE...EE.", "..EEEEE.."}, PUP_NONE, 0, 0};
constexpr PixSprite kPixChevron = {{"EE.......", ".EEE.....", "...EEE...", ".....EEE.", "...EEE...", ".EEE.....", "EE......."}, PUP_NONE, 0, 0};  // > (laughing)
constexpr PixSprite kPixSqueeze = {{"EE.....", "..EE...", "....EEE", "..EE...", "EE....."}, PUP_NONE, 0, 0};

// ---- pupils
// These aren't mirrored, so the glint is at the top left in both eyes. 'P' is the pupil and 'H' its
// highlight. kPixPupil is indexed by PixPupil; the others stand in for the look's own pupil shape
// (pupil.shape) at normal size.
struct PixArt {
    const char* rows[8];
};
constexpr PixArt kPixPupil[] = {
    {{"HPPP", "PPPP", "PPPP", "PPPP"}},            // normal (round)
    {{".HPP.", "HPPPP", "PPPPP", "PPPPP", ".PPP."}},  // big
    {{"HP", "PP"}},                                 // small
    {{"P"}},                                        // dot
};
constexpr PixArt kPixPupilSlit = {{"HP", "PP", "PP", "PP", "PP"}};
constexpr PixArt kPixPupilRing = {{".PP.", "P..P", "P..P", ".PP."}};
constexpr PixArt kPixPupilHeart = {{"PP.PP", "PPPPP", ".PPP.", "..P.."}};
// dizzy: a pixel swirl, four frames
constexpr PixArt kPixSwirl[4] = {{{"PP.", "..P", "P.."}}, {{"..P", "P.P", ".P."}}, {{"..P", "P..", ".PP"}},
                                 {{".P.", "P.P", "P.."}}};

// ---- the extras
// Each letter is a kind of pixel with its own colour: 'S' sparkle, 'R' heart, 'A' anger, 'W' white
// (the battery and speaker signs), 'Y' the charging bolt.
constexpr PixArt kPixSparkle[3] = {{{"S"}}, {{".S.", "SSS", ".S."}}, {{"S.S", "...", "S.S"}}};
constexpr PixArt kPixHeart = {{"R.R", "RRR", ".R."}};
constexpr PixArt kPixVein = {{"A.A", ".A.", "A.A"}};  // a cross-shaped anger vein
constexpr PixArt kPixBattery = {{"WWWWWWWWWW.", "W........WW", "W........WW", "W........WW", "WWWWWWWWWW."}};
constexpr PixArt kPixBolt = {{"..Y", ".YY", "YYY", "YY.", "Y.."}};
constexpr PixArt kPixSpeaker = {{"...W", "..WW", "WWWW", "WWWW", "..WW", "...W"}};
// The clock: digits three big pixels wide and five tall, 0-9 and then '-'. Each is written in
// octal, one digit per row from the top, each row's three bits left to right: 075557 is
// 111 / 101 / 101 / 101 / 111, a zero.
constexpr uint16_t kPixDigit[11] = {075557, 022222, 071747, 071717, 055711, 074717, 074757, 071111, 075757, 075717,
                                     000700};
inline bool pixDigitOn(int d, int x, int y) { return (kPixDigit[d] >> (3 * (4 - y) + (2 - x))) & 1; }

// ---- the characters
// A little stroke font of my own, so the face doesn't need a font file: each glyph is a few strokes
// in its cell (x 0..10 across, y 0..20 down), drawn as lines with round ends. Strokes are separated
// by ';' and points by spaces; "a cx cy rx ry from to" is an elliptical arc (degrees, clockwise from
// the right). A character used anywhere in the face needs a glyph here.
struct AsciiGlyph {
    char ch;
    const char* path;
};
constexpr AsciiGlyph kAsciiGlyphs[] = {
    {'-', "2,10 8,10"},
    {'_', "1,18 9,18"},
    {'|', "5,3 5,17"},
    {'/', "8.4,3 1.6,17"},
    {'\\', "1.6,3 8.4,17"},
    {'.', "5,16.3 5,16.7"},
    {',', "5.3,15.4 4.2,19"},
    {'\'', "5,3 5,7.5"},
    {':', "5,7.6 5,8;5,13.6 5,14"},
    {'=', "2,8.2 8,8.2;2,12.6 8,12.6"},
    {'+', "2,10.5 8,10.5;5,7.4 5,13.6"},
    {'*', "5,6.8 5,13.6;2.3,8.5 7.7,11.9;7.7,8.5 2.3,11.9"},
    {'#', "3.7,4.5 3.1,16.5;6.9,4.5 6.3,16.5;1.6,8.4 8.8,8.4;1.2,12.6 8.4,12.6"},
    {'@', "a 5 11 3.9 5.6 -20 330;a 5.3 11.4 1.6 2.4 0 360;6.9,11.4 7.4,14 8.6,14.6"},
    {'o', "a 5 13 3 3.6 0 360"},
    {'O', "a 5 10.5 3.6 6.4 0 360"},
    {'(', "a 8.8 10.5 4.6 7.6 115 245"},
    {')', "a 1.2 10.5 4.6 7.6 -65 65"},
    {'<', "8,5.5 2,11 8,16.5"},
    {'3', "a 4.4 7.6 3.4 3 -150 90;a 4.4 13.6 3.6 3.2 -90 150"},
    {'%', "8.2,4.5 1.8,16.5;a 2.9 6.4 1.4 1.8 0 360;a 7.1 14.6 1.4 1.8 0 360"},
    {'^', "2,9 5,4.5 8,9"},
    {'~', "1.5,11 3,9.5 5,10.5 7,11.5 8.5,10"},
};
constexpr int kAsciiGlyphN = (int)(sizeof(kAsciiGlyphs) / sizeof(kAsciiGlyphs[0]));
constexpr float kAsciiStroke = 2.1f;           // stroke width, in the glyph's x units: thicker reads bolder
constexpr char kAsciiScramble[] = "#%*+=@~:^<";  // for new eyes the characters churn through these (symbols only)

// A sprite's size: its width from the first row, its height from how many rows are filled in.
inline int pixW(const char* const* rows, int n) { return n && rows[0] ? (int)std::strlen(rows[0]) : 0; }
inline int pixH(const char* const* rows, int max) {
    int h = 0;
    while (h < max && rows[h]) h++;
    return h;
}

}  // namespace dp
