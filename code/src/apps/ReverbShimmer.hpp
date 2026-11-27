/*
MIT License

Copyright (c) 2026 FX Wizard Plus contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

/**
 * @file ReverbShimmer.hpp
 * @brief Fixed-point plate reverb (Dattorro topology) and granular pitch shifter
 *        for the Kastle 2 / Citadel FX Wizard Plus.
 *
 * Both classes allocate NO memory. They work on raw int16 buffers that are
 * borrowed from the FX Wizard's existing long-delay lines (2 x 50800 samples),
 * so the RAM footprint of the firmware does not grow.
 *
 * All math is integer (the RP2040 has no FPU). Samples are Q15 values held
 * in int32_t, gains are Q15 (32767 = 1.0), delay lengths in 16.16 fixed point.
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace fxplus
{

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static inline int32_t sat16(int32_t x)
{
    return x > 32767 ? 32767 : (x < -32768 ? -32768 : x);
}

/** Q15 multiply with rounding. |a| must stay below 65536. */
static inline int32_t mulq(int32_t a, int32_t b)
{
    return (a * b + 16384) >> 15;
}

/** Smooth cubic soft clipper, unity gain at small levels, saturates at +-1.0. */
static inline int32_t softclip(int32_t x)
{
    // scale by 2/3 so that the curve (3x - x^3)/2 has slope 1 at zero
    x = (x * 2) / 3;
    if (x > 32767)
        return 32767;
    if (x < -32767)
        return -32767;
    const int32_t x2 = (x * x) >> 15;
    const int32_t x3 = (x2 * x) >> 15;
    return (3 * x - x3) >> 1;
}

/** Tiny xorshift random generator. */
struct Rng
{
    uint32_t s = 0x13572468u;
    inline uint32_t next()
    {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
};

/** Circular int16 delay line on a borrowed buffer. */
struct Line
{
    int16_t *buf = nullptr;
    uint32_t size = 0;
    uint32_t w = 0; // index of the next write

    void attach(int16_t *b, uint32_t s)
    {
        buf = b;
        size = s;
        w = 0;
    }

    void clear()
    {
        for (uint32_t i = 0; i < size; i++)
        {
            buf[i] = 0;
        }
        w = 0;
    }

    inline void write(int32_t x)
    {
        buf[w] = static_cast<int16_t>(sat16(x));
        if (++w >= size)
        {
            w = 0;
        }
    }

    /** Sample written d writes ago (d = 1 is the newest). 1 <= d < size. */
    inline int32_t tap(uint32_t d) const
    {
        int32_t i = static_cast<int32_t>(w) - static_cast<int32_t>(d);
        if (i < 0)
        {
            i += static_cast<int32_t>(size);
        }
        return buf[i];
    }

    /** Fractional tap, d16 in 16.16 samples, linear interpolation. */
    inline int32_t tapFrac(uint32_t d16) const
    {
        const uint32_t di = d16 >> 16;
        const int32_t f = static_cast<int32_t>((d16 & 0xFFFFu) >> 1);
        const int32_t a = tap(di);
        const int32_t b = tap(di + 1);
        return a + (((b - a) * f) >> 15);
    }
};

/** Schroeder allpass on a Line, read-before-write. */
static inline int32_t allpass(Line &l, uint32_t d, int32_t g, int32_t x)
{
    const int32_t v = l.tap(d);
    const int32_t u = sat16(x + mulq(g, v));
    l.write(u);
    return sat16(v - mulq(g, u));
}

/** Allpass with a fractional (modulated) delay. */
static inline int32_t allpassFrac(Line &l, uint32_t d16, int32_t g, int32_t x)
{
    const int32_t v = l.tapFrac(d16);
    const int32_t u = sat16(x + mulq(g, v));
    l.write(u);
    return sat16(v - mulq(g, u));
}

// ---------------------------------------------------------------------------
// Plate reverb (Dattorro 1997 topology, lengths rescaled to 44.1 kHz)
// ---------------------------------------------------------------------------

class PlateReverb
{
public:
    /** Largest room size in 16.16 (1.3 x the classic plate). */
    static constexpr uint32_t kMaxSize16 = 85197;
    static constexpr uint32_t kMinSize16 = 16384; // 0.25
    static constexpr uint32_t kMaxPredelay = 4410; // 100 ms

    /**
     * Carves all delay lines out of @p buf. Needs about 47.6k samples.
     * @return false if the buffer is too small (the reverb then stays silent).
     */
    bool attach(int16_t *buf, uint32_t len)
    {
        int16_t *p = buf;
        auto take = [&p](Line &l, uint32_t n) {
            l.attach(p, n);
            p += n;
        };
        take(pre_, kMaxPredelay + 2);
        take(ap1_, 210 + 2);
        take(ap2_, 159 + 2);
        take(ap3_, 562 + 2);
        take(ap4_, 410 + 2);
        take(ap5_, scaled(996));
        take(d1_, scaled(6598));
        take(ap6_, scaled(2667));
        take(d2_, scaled(5512));
        take(ap7_, scaled(1345));
        take(d3_, scaled(6249));
        take(ap8_, scaled(3936));
        take(d4_, scaled(4687));

        const uint32_t used = static_cast<uint32_t>(p - buf);
        ok_ = used <= len;
        if (ok_)
        {
            clear();
        }
        return ok_;
    }

    void clear()
    {
        if (!ok_)
        {
            return;
        }
        Line *lines[] = {&pre_, &ap1_, &ap2_, &ap3_, &ap4_, &ap5_, &d1_, &ap6_, &d2_, &ap7_, &d3_, &ap8_, &d4_};
        for (Line *l : lines)
        {
            l->clear();
        }
        bw_ = lp_l_ = lp_r_ = tank_l_ = tank_r_ = 0;
    }

    // --- parameters (safe to call from the UI loop) ---
    void setDecay(int32_t q15) { decay_ = q15; }
    void setDamping(int32_t q15) { damp_ = q15; } // 32767 = no damping (bright)
    void setSize(uint32_t size16)
    {
        size_target16_ = static_cast<int32_t>(size16 < kMinSize16 ? kMinSize16 : (size16 > kMaxSize16 ? kMaxSize16 : size16));
    }
    void setPredelay(uint32_t samples) { predelay_ = samples < 1 ? 1 : (samples > kMaxPredelay ? kMaxPredelay : samples); }
    void setModDepth(int32_t depth_q8) { mod_depth_q8_ = depth_q8 < 0 ? 0 : (depth_q8 > 24 * 256 ? 24 * 256 : depth_q8); }
    void setFreeze(bool f) { freeze_ = f; }

    /** Mono in, stereo out. */
    inline void process(int32_t in, int32_t &out_l, int32_t &out_r)
    {
        if (!ok_)
        {
            out_l = out_r = 0;
            return;
        }

        // slew the size so that size changes become a smooth tape-like glide
        size16_ += (size_target16_ - size16_) >> 10;
        const uint32_t sz = static_cast<uint32_t>(size16_);

        const bool frz = freeze_;
        const int32_t decay = frz ? kFreezeDecay : decay_;
        const int32_t damp = frz ? 32767 : damp_;
        const int32_t x = frz ? 0 : mulq(sat16(in), kInputGain);

        // predelay + input bandwidth filter
        const int32_t p = pre_.tap(predelay_);
        pre_.write(x);
        bw_ += mulq(kBandwidth, p - bw_);

        // input diffusion
        int32_t d = allpass(ap1_, 210, kIn1, bw_);
        d = allpass(ap2_, 159, kIn1, d);
        d = allpass(ap3_, 562, kIn2, d);
        d = allpass(ap4_, 410, kIn2, d);

        // triangle LFO for tank modulation
        lfo_ += kLfoInc;
        const int32_t t = static_cast<int32_t>(lfo_ >> 16);
        const int32_t tri = (t < 32768) ? (t * 2 - 32768) : (98303 - t * 2);
        const int32_t mod16 = ((mod_depth_q8_ * tri) >> 15) << 8; // signed, 16.16 samples

        // left half of the tank
        const int32_t in_l = sat16(d + mulq(decay, tank_r_));
        const int32_t a_l = allpassFrac(ap5_, clampD(996u * sz, mod16), kDec1, in_l);
        const int32_t t1_l = d1_.tapFrac(6598u * sz);
        d1_.write(a_l);
        lp_l_ += mulq(damp, t1_l - lp_l_);
        const int32_t b_l = allpass(ap6_, S(2667, sz), kDec2, mulq(lp_l_, decay));
        const int32_t new_l = d2_.tapFrac(5512u * sz);
        d2_.write(b_l);

        // right half of the tank (inverted modulation)
        const int32_t in_r = sat16(d + mulq(decay, tank_l_));
        const int32_t a_r = allpassFrac(ap7_, clampD(1345u * sz, -mod16), kDec1, in_r);
        const int32_t t1_r = d3_.tapFrac(6249u * sz);
        d3_.write(a_r);
        lp_r_ += mulq(damp, t1_r - lp_r_);
        const int32_t b_r = allpass(ap8_, S(3936, sz), kDec2, mulq(lp_r_, decay));
        const int32_t new_r = d4_.tapFrac(4687u * sz);
        d4_.write(b_r);

        tank_l_ = new_l;
        tank_r_ = new_r;

        // Dattorro output taps (scaled to 44.1 kHz and to the room size)
        const int32_t l = d3_.tap(S(394, sz)) + d3_.tap(S(4407, sz)) - ap8_.tap(S(2835, sz)) + d4_.tap(S(2958, sz)) - d1_.tap(S(2949, sz)) - ap6_.tap(S(277, sz)) - d2_.tap(S(1580, sz));
        const int32_t r = d1_.tap(S(523, sz)) + d1_.tap(S(5374, sz)) - ap6_.tap(S(1820, sz)) + d2_.tap(S(3961, sz)) - d3_.tap(S(3128, sz)) - ap8_.tap(S(496, sz)) - d4_.tap(S(179, sz));

        out_l = sat16((l * kOutGainNum) >> 4);
        out_r = sat16((r * kOutGainNum) >> 4);
    }

private:
    static constexpr uint32_t kMargin = 40;
    static constexpr uint32_t scaled(uint32_t base) { return ((base * kMaxSize16) >> 16) + kMargin; }
    static inline uint32_t S(uint32_t base, uint32_t sz)
    {
        const uint32_t v = (base * sz) >> 16;
        return v < 1 ? 1 : v;
    }
    static inline uint32_t clampD(uint32_t base16, int32_t mod16)
    {
        int32_t v = static_cast<int32_t>(base16) + mod16;
        return static_cast<uint32_t>(v < 65536 ? 65536 : v);
    }

    static constexpr int32_t kIn1 = 24576;        // 0.75
    static constexpr int32_t kIn2 = 20480;        // 0.625
    static constexpr int32_t kDec1 = -22938;      // -0.70
    static constexpr int32_t kDec2 = 16384;       // 0.50
    static constexpr int32_t kBandwidth = 26214;  // 0.80
    static constexpr int32_t kInputGain = 19661;  // 0.60
    static constexpr int32_t kFreezeDecay = 32751; // 0.9995 -> practically infinite
    static constexpr int32_t kOutGainNum = 6;     // output = taps * 6/16
    static constexpr uint32_t kLfoInc = 77900;    // ~0.8 Hz at 44.1 kHz

    Line pre_, ap1_, ap2_, ap3_, ap4_, ap5_, d1_, ap6_, d2_, ap7_, d3_, ap8_, d4_;
    bool ok_ = false;

    int32_t bw_ = 0, lp_l_ = 0, lp_r_ = 0, tank_l_ = 0, tank_r_ = 0;
    uint32_t lfo_ = 0;
    int32_t size16_ = 65536;

    volatile int32_t decay_ = 22938;
    volatile int32_t damp_ = 22938;
    volatile int32_t size_target16_ = 65536;
    volatile uint32_t predelay_ = 600;
    volatile int32_t mod_depth_q8_ = 8 * 256;
    volatile bool freeze_ = false;
};

// ---------------------------------------------------------------------------
// Granular pitch shifter (2 overlapping Hann-windowed grains, random spray)
// ---------------------------------------------------------------------------

/** Hann window, 256 segments + guard point. Filled once by initHann(). */
inline int16_t g_hann[257] = {0};
inline bool g_hann_ready = false;

inline void initHann()
{
    if (g_hann_ready)
    {
        return;
    }
    for (int i = 0; i <= 256; i++)
    {
        const float ph = 6.2831853f * static_cast<float>(i) / 256.0f;
        const float w = 0.5f - 0.5f * std::cos(ph);
        g_hann[i] = static_cast<int16_t>(w * 32767.0f);
    }
    g_hann_ready = true;
}

class GrainShifter
{
public:
    static constexpr int kGrains = 2;

    void attach(int16_t *buf, uint32_t size, uint32_t seed)
    {
        line_.attach(buf, size);
        size16_ = size << 16;
        rng_.s = seed ? seed : 1u;
        clear();
    }

    void clear()
    {
        line_.clear();
        for (auto &g : grains_)
        {
            g.on = false;
        }
        hop_ = 0;
    }

    /**
     * @param ratio16 playback ratio in 16.16 (65536 = unison, 131072 = +1 octave)
     * @param len     grain length in samples
     * @param spray   random start offset range in samples
     */
    void setParams(uint32_t ratio16, uint32_t len, uint32_t spray)
    {
        ratio16_ = ratio16;
        len_ = len < 64 ? 64 : len;
        spray_ = spray;
    }

    void setFreeze(bool f) { freeze_ = f; }

    inline int32_t process(int32_t in)
    {
        if (!freeze_)
        {
            line_.write(in);
        }

        if (hop_ == 0)
        {
            startGrain();
            hop_ = cur_len_ / kGrains;
            if (hop_ < 1)
            {
                hop_ = 1;
            }
        }
        hop_--;

        int32_t sum = 0;
        for (auto &g : grains_)
        {
            if (!g.on)
            {
                continue;
            }
            // interpolated read
            const uint32_t i = g.pos16 >> 16;
            uint32_t j = i + 1;
            if (j >= line_.size)
            {
                j = 0;
            }
            const int32_t f = static_cast<int32_t>((g.pos16 & 0xFFFFu) >> 1);
            const int32_t a = line_.buf[i];
            const int32_t b = line_.buf[j];
            const int32_t s = a + (((b - a) * f) >> 15);

            // interpolated window
            const uint32_t wi = g.win >> 24;
            const int32_t wf = static_cast<int32_t>((g.win >> 9) & 0x7FFFu);
            const int32_t w = g_hann[wi] + (((g_hann[wi + 1] - g_hann[wi]) * wf) >> 15);
            sum += (s * w) >> 15;

            g.pos16 += g.inc;
            if (g.pos16 >= size16_)
            {
                g.pos16 -= size16_;
            }
            const uint32_t nw = g.win + g.win_inc;
            if (nw < g.win)
            {
                g.on = false; // window finished
            }
            g.win = nw;
        }
        // 2 Hann windows at 1/2 hop sum to exactly 1.0
        return sat16(sum);
    }

private:
    struct Grain
    {
        uint32_t pos16 = 0;
        uint32_t inc = 65536;
        uint32_t win = 0;
        uint32_t win_inc = 0;
        bool on = false;
    };

    void startGrain()
    {
        uint32_t len = len_;
        const uint32_t ratio = ratio16_;
        uint32_t spray = spray_;
        const uint32_t avail = line_.size - 256;
        if (spray > avail / 2)
        {
            spray = avail / 2;
        }
        // upward shifts eat buffer distance: keep the read head behind the write head
        if (ratio > 65536)
        {
            const uint32_t maxlen = static_cast<uint32_t>((static_cast<uint64_t>(avail - spray) << 16) / (ratio - 65536));
            if (len > maxlen)
            {
                len = maxlen;
            }
        }
        if (len < 64)
        {
            len = 64;
        }
        cur_len_ = len;

        uint32_t dist = 64 + (spray ? rng_.next() % (spray + 1) : 0);
        if (ratio > 65536)
        {
            dist += static_cast<uint32_t>((static_cast<uint64_t>(len) * (ratio - 65536)) >> 16);
        }
        if (dist > line_.size - 2)
        {
            dist = line_.size - 2;
        }
        int32_t start = static_cast<int32_t>(line_.w) - static_cast<int32_t>(dist);
        if (start < 0)
        {
            start += static_cast<int32_t>(line_.size);
        }

        Grain &g = grains_[next_];
        next_ = (next_ + 1) % kGrains;
        g.pos16 = static_cast<uint32_t>(start) << 16;
        g.inc = ratio;
        g.win = 0;
        g.win_inc = 0xFFFFFFFFu / len;
        g.on = true;
    }

    Line line_;
    uint32_t size16_ = 0;
    Grain grains_[kGrains];
    int next_ = 0;
    uint32_t hop_ = 0;
    uint32_t cur_len_ = 4410;
    Rng rng_;

    volatile uint32_t ratio16_ = 131072;
    volatile uint32_t len_ = 4410;
    volatile uint32_t spray_ = 0;
    volatile bool freeze_ = false;
};

} // namespace fxplus
