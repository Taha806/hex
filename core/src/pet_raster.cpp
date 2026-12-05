// The rasteriser (see pet_raster.h for the idea). Everything here is on the hot path of every
// frame, which is why it avoids library floor/ceil and skips edges that can't touch the band.
#include "pet_raster.h"

#include <atomic>
#include <cstring>

namespace dp {

static std::atomic<uint32_t> gShapeGen{1};  // starts at 1, so an empty memo slot (gen 0) never matches
uint32_t shapeGeneration() { return gShapeGen.load(std::memory_order_acquire); }
void bumpShapeGeneration() { gShapeGen.fetch_add(1, std::memory_order_acq_rel); }

PET_HOT const Arena::Runs* Arena::runs(const Contour& c) {
    if (!c.pts || c.n < 4 * kRun || c.n > kRun * kMaxRuns) return nullptr;
    const uint32_t gen = shapeGeneration();
    for (const Runs& r : runs_)
        if (r.gen == gen && r.pts == c.pts && r.n == c.n) return &r;
    Runs& r = runs_[nextRuns_];
    nextRuns_ = (nextRuns_ + 1) % kRunsMemo;
    r.pts = c.pts;
    r.n = c.n;
    r.gen = gen;
    for (int k = 0, i0 = 0; i0 < c.n; k++, i0 += kRun) {
        const int i1 = std::min(i0 + kRun, c.n);
        float lo = c.pts[i0].y, hi = lo;
        for (int i = i0 + 1; i <= i1; i++) {  // up to i1 inclusive: a run's last edge ends at the next run's first point
            const float y = c.pts[i % c.n].y;
            lo = std::min(lo, y);
            hi = std::max(hi, y);
        }
        r.y0[k] = lo;
        r.y1[k] = hi;
    }
    return &r;
}

PET_HOT float* Arena::alloc(size_t n) {
    if (used_ + n > buf_.size()) return nullptr;
    float* p = buf_.data() + used_;
    std::memset(p, 0, n * sizeof(float));
    used_ += n;
    return p;
}

// floor and ceil for values >= 0, inline (on a microcontroller floorf and ceilf are function calls)
static inline int floorPos(float v) { return (int)v; }
static inline int ceilPos(float v) {
    const int i = (int)v;
    return (float)i < v ? i + 1 : i;
}

// Accumulates one segment (absolute pixel coordinates) into a buffer whose pixel (0,0) sits at
// (ox, oy). x must already lie in [ox, ox + w]. For each row it crosses, the segment adds its
// height in that row (signed by direction) spread over the cells it passes through, by area; the
// row's running sum later turns that into coverage. Every row's edge position is worked out from
// the segment's endpoints in absolute coordinates, so drawing a frame in bands gives bit-identical
// results to drawing it whole.
PET_HOT static void accLine(float* a, int stride, int w, int h, float ox, float oy, float x0, float y0, float x1,
                    float y1) {
    if (y0 == y1) return;
    float dir = 1.f;
    if (y0 > y1) {
        dir = -1.f;
        std::swap(x0, x1);
        std::swap(y0, y1);
    }
    const float top = oy, bottom = oy + (float)h;
    if (y1 <= top || y0 >= bottom) return;
    const float dxdy = (x1 - x0) / (y1 - y0);
    const float fw = (float)w;
    const int rStart = y0 - oy > 0.f ? floorPos(y0 - oy) : 0;  // safe: y0 < bottom and y1 > top here
    const int rEnd = std::min(h, ceilPos(y1 - oy));
    for (int r = rStart; r < rEnd; r++) {
        const float ya = std::max(oy + (float)r, y0), yb = std::min(oy + (float)(r + 1), y1);
        if (yb <= ya) continue;
        float* row = a + r * stride;
        const float xs = x0 + (ya - y0) * dxdy - ox, xe = x0 + (yb - y0) * dxdy - ox;
        const float d = (yb - ya) * dir;
        const float xa = clampf(std::min(xs, xe), 0.f, fw);
        const float xb = clampf(std::max(xs, xe), 0.f, fw);
        const int xai = floorPos(xa), xbi = ceilPos(xb);  // both already clamped to >= 0
        const float xaf = (float)xai, xbc = (float)xbi;
        if (xbi <= xai + 1) {  // within one cell: split between it and the next by the mean x
            const float xmf = 0.5f * (xa + xb) - xaf;
            row[xai] += d - d * xmf;
            row[xai + 1] += d * xmf;
        } else {  // across several cells: a triangle in the first and last, even strips between
            const float s = 1.f / (xb - xa);
            const float x0f = xa - xaf;
            const float a0 = 0.5f * s * (1.f - x0f) * (1.f - x0f);
            const float x1f = xb - xbc + 1.f;
            const float am = 0.5f * s * x1f * x1f;
            row[xai] += d * a0;
            if (xbi == xai + 2) {
                row[xai + 1] += d * (1.f - a0 - am);
            } else {
                const float a1 = s * (1.5f - x0f);
                row[xai + 1] += d * (a1 - a0);
                for (int xi = xai + 2; xi < xbi - 1; xi++) row[xi] += d * s;
                const float a2 = a1 + (float)(xbi - xai - 3) * s;
                row[xbi - 1] += d * (1.f - a2 - am);
            }
            row[xbi] += d * am;
        }
    }
}

// Splits a segment at the box's left and right edges. Pieces left of the box act like a vertical
// edge on its border (they cover every pixel to their right); pieces right of it can't be seen.
PET_HOT static void accSegment(float* a, int stride, int w, int h, float ox, float oy, V2 p0, V2 p1) {
    // Nothing in these rows, which is most of an outline when drawing in bands: no work at all.
    if (p0.y == p1.y || std::max(p0.y, p1.y) <= oy || std::min(p0.y, p1.y) >= oy + (float)h) return;
    const float left = ox, right = ox + (float)w;
    if (std::min(p0.x, p1.x) >= right) return;  // all to the right: it would only add past the last column
    const float dx = p1.x - p0.x, dy = p1.y - p0.y;
    if (std::min(p0.x, p1.x) >= left && std::max(p0.x, p1.x) <= right) {  // all inside: no splits
        accLine(a, stride, w, h, ox, oy, p0.x, p0.y, p1.x, p1.y);
        return;
    }
    float ts[4];
    int nt = 0;
    ts[nt++] = 0.f;
    if (dx != 0.f) {
        float ta = (left - p0.x) / dx, tb = (right - p0.x) / dx;
        if (ta > tb) std::swap(ta, tb);
        if (ta > 0.f && ta < 1.f) ts[nt++] = ta;
        if (tb > 0.f && tb < 1.f) ts[nt++] = tb;
    }
    ts[nt++] = 1.f;
    for (int i = 0; i + 1 < nt; i++) {
        // Endpoints at t = 0 and 1 keep the original coordinates, so rows shared with a neighbouring
        // band come out identical.
        float xa = i == 0 ? p0.x : p0.x + dx * ts[i], ya = i == 0 ? p0.y : p0.y + dy * ts[i];
        float xb = i + 2 == nt ? p1.x : p0.x + dx * ts[i + 1], yb = i + 2 == nt ? p1.y : p0.y + dy * ts[i + 1];
        const float xm = 0.5f * (xa + xb);
        if (xm <= left) xa = xb = left;
        else if (xm >= right) xa = xb = right;
        accLine(a, stride, w, h, ox, oy, xa, ya, xb, yb);
    }
}

// The pixel box round some contours, with a pixel to spare on the right and bottom.
Box contourBounds(const Contour* cs, int nc) {
    float x0 = 1e30f, y0 = 1e30f, x1 = -1e30f, y1 = -1e30f;
    for (int c = 0; c < nc; c++) {
        for (int i = 0; i < cs[c].n; i++) {
            const V2 p = cs[c].pts[i];
            x0 = std::min(x0, p.x);
            y0 = std::min(y0, p.y);
            x1 = std::max(x1, p.x);
            y1 = std::max(y1, p.y);
        }
    }
    if (x1 < x0) return {};
    return {(int)std::floor(x0), (int)std::floor(y0), (int)std::ceil(x1) + 1, (int)std::ceil(y1) + 1};
}

PET_HOT bool rasterFill(const Contour* cs, int nc, const Box& clip, Arena& arena, Cov& out) {
    out = Cov{};
    const Box b = intersect(arena.bounds(cs, nc), clip);
    if (b.empty()) return false;
    out.x0 = b.x0;
    out.y0 = b.y0;
    out.w = b.x1 - b.x0;
    out.h = b.y1 - b.y0;
    out.stride = out.w + 2;
    out.data = arena.alloc((size_t)out.stride * out.h);
    if (!out.data) {
        out = Cov{};
        return false;
    }
    const float top = (float)b.y0, bottom = (float)b.y1;
    for (int c = 0; c < nc; c++) {
        const int n = cs[c].n;
        const Arena::Runs* r = arena.runs(cs[c]);
        for (int k = 0, i0 = 0; i0 < n; k++, i0 += Arena::kRun) {
            if (r && (r->y1[k] <= top || r->y0[k] >= bottom)) continue;  // this run misses these rows
            const int i1 = r ? std::min(i0 + Arena::kRun, n) : n;
            for (int i = i0; i < i1; i++)
                accSegment(out.data, out.stride, out.w, out.h, (float)b.x0, (float)b.y0, cs[c].pts[i],
                           cs[c].pts[(i + 1) % n]);
            if (!r) break;
        }
    }
    for (int y = 0; y < out.h; y++) {
        float* row = out.data + y * out.stride;
        float acc = 0.f;
        for (int x = 0; x < out.w; x++) {
            acc += row[x];
            const float c = std::fabs(acc);
            // Inside a shape the sum can land a hair under 1, and the blend wouldn't treat that as
            // solid. It is, so round it up.
            row[x] = c > 0.99999f ? 1.f : c;
        }
    }
    return true;
}

bool rasterUnion(const Contour* cs, int nc, const Box& clip, Arena& arena, Cov& out) {
    out = Cov{};
    const Box b = intersect(arena.bounds(cs, nc), clip);
    if (b.empty()) return false;
    out.x0 = b.x0;
    out.y0 = b.y0;
    out.w = b.x1 - b.x0;
    out.h = b.y1 - b.y0;
    out.stride = out.w + 2;
    out.data = arena.alloc((size_t)out.stride * out.h);
    float* tmp = out.data ? arena.alloc((size_t)out.stride * out.h) : nullptr;
    if (!tmp) {
        out = Cov{};
        return false;
    }
    for (int c = 0; c < nc; c++) {
        const Box cb = intersect(arena.bounds(&cs[c], 1), b);
        if (cb.empty()) continue;
        const int w = cb.x1 - cb.x0, h = cb.y1 - cb.y0, stride = w + 2;
        for (int i = 0; i < cs[c].n; i++)
            accSegment(tmp, stride, w, h, (float)cb.x0, (float)cb.y0, cs[c].pts[i], cs[c].pts[(i + 1) % cs[c].n]);
        for (int y = 0; y < h; y++) {
            float* row = tmp + y * stride;
            float* dst = out.data + (cb.y0 - b.y0 + y) * out.stride + (cb.x0 - b.x0);
            float acc = 0.f;
            for (int x = 0; x < w; x++) {
                acc += row[x];
                const float v = std::min(std::fabs(acc), 1.f);
                if (v > dst[x]) dst[x] = v;
            }
        }
        std::memset(tmp, 0, sizeof(float) * (size_t)stride * h);  // clean for the next contour
    }
    return true;
}

}  // namespace dp
