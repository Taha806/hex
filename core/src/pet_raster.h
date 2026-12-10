#pragma once
// The rasteriser: turns the eye outlines (polygons in pixel coordinates, built
// in pet.cpp) into exact-area anti-aliased coverage, 0..1 per pixel, which
// pet.cpp then blends into colours. It's the signed-area accumulation that
// font rasterisers use: each edge adds its signed area to the cells it crosses,
// and a running sum along each row turns that into coverage. Coverage is only
// worked out inside a shape's pixel bounds, so the cost scales with the eye's
// size, not the screen's.
//
// Frames are drawn in bands (and on two cores), so the same shapes are
// rasterised many times a frame, clipped to different rows. The Arena keeps
// what it can between bands: each shape's bounds, and for long outlines which
// runs of edges reach which rows.

#include <vector>

#include "pet_math.h"

// The rasteriser's inner functions go in the ESP32's internal instruction RAM, out of the flash
// cache both cores share. Core 0 also runs the interrupts and the panel and sensor tasks, and they
// kept evicting the rasteriser from the cache, so core 0's band of each pair drew at half speed.
#if defined(ESP_PLATFORM)
#define PET_HOT __attribute__((section(".iram1.pet")))
#else
#define PET_HOT
#endif

// Big tables that are only dipped into, not streamed through for every pixel, go in the ESP32's
// PSRAM (it's cached), as the fast internal RAM is short.
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define PET_COLD_BSS EXT_RAM_BSS_ATTR
#else
#define PET_COLD_BSS
#endif

namespace dp {

// One closed outline: n points, the last joined back to the first.
struct Contour {
    const V2* pts = nullptr;
    int n = 0;
};

// Coverage of one shape inside its pixel box, 0..1 per pixel. Rows are `stride` floats apart
// (two more than w, as the accumulation spills a little past the right edge). at() reads 0 outside.
struct Cov {
    int x0 = 0, y0 = 0, w = 0, h = 0, stride = 0;
    float* data = nullptr;
    inline float at(int x, int y) const {
        x -= x0;
        y -= y0;
        if ((unsigned)x >= (unsigned)w || (unsigned)y >= (unsigned)h) return 0.f;
        return data[y * stride + x];
    }
};

Box contourBounds(const Contour* cs, int nc);

// The shapes' generation number, bumped whenever any pet rebuilds its shapes. Anything worked out
// from a shape (its bounds, its runs) is good until the next bump: a frame is drawn in many bands,
// but its shapes don't change in between.
uint32_t shapeGeneration();
void bumpShapeGeneration();

// A bump allocator for coverage buffers, reset (begin) for each eye. It also remembers the bounds of
// the shapes it's been asked about this generation, looked up by the outline's pointer and size.
// One per scratch, so each core has its own and nothing is shared.
class Arena {
public:
    Box bounds(const Contour* cs, int nc) {
        if (nc <= 0 || !cs[0].pts) return contourBounds(cs, nc);
        const uint32_t gen = shapeGeneration();
        for (BoundsMemo& m : memo_)
            if (m.gen == gen && m.pts == cs[0].pts && m.n == cs[0].n && m.nc == nc) return m.box;
        BoundsMemo& m = memo_[next_];
        next_ = (next_ + 1) % kMemo;
        m = {cs[0].pts, cs[0].n, nc, gen, contourBounds(cs, nc)};
        return m.box;
    }
    // A long outline's edges in runs of kRun, with each run's lowest and highest y, so a band only
    // reads the runs that reach it. Kept for this generation; nullptr for outlines too short (or too
    // long) to be worth it.
    static constexpr int kRun = 8, kMaxRuns = 32;
    struct Runs {
        const V2* pts = nullptr;
        int n = 0;
        uint32_t gen = 0;
        float y0[kMaxRuns], y1[kMaxRuns];
    };
    const Runs* runs(const Contour& c);
    void begin(size_t floats) {
        if (buf_.size() < floats) {  // grows to exactly the biggest need (a vector's growth would double it)
            std::vector<float> grown(floats);
            buf_.swap(grown);
        }
        used_ = 0;
    }
    float* alloc(size_t n);  // n zeroed floats, or nullptr if begin() didn't reserve enough
    size_t bytes() const { return buf_.capacity() * sizeof(float); }

private:
    struct BoundsMemo {
        const V2* pts;
        int n, nc;
        uint32_t gen;
        Box box;
    };
    static constexpr int kMemo = 24;
    BoundsMemo memo_[kMemo] = {};
    int next_ = 0;
    static constexpr int kRunsMemo = 12;
    Runs runs_[kRunsMemo];
    int nextRuns_ = 0;
    std::vector<float> buf_;
    size_t used_ = 0;
};
// Rasterises contours (pixel coordinates) clipped to `clip`. Overlapping contours with opposite
// winding cut holes. False if there's nothing inside the clip, or no room in the arena.
bool rasterFill(const Contour* cs, int nc, const Box& clip, Arena& arena, Cov& out);
// The union of shapes that overlap: each contour is filled on its own and the most covered wins,
// so where two edges run together they stay properly anti-aliased instead of adding up. Needs
// twice the memory of rasterFill. boxes (optional) is each contour's bounds, worked out once by the
// caller, so a band can skip the many contours that don't reach it without reading their points.
bool rasterUnion(const Contour* cs, int nc, const Box& clip, Arena& arena, Cov& out, const Box* boxes = nullptr);

}  // namespace dp
