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
 * @brief Fixed-point plate reverb (Dattorro topology), granular pitch shifter
 *        and grain cloud (MOSAIC)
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

// The hot audio code (process functions) is force-inlined into the mode functions, which the
// app places in RAM with FASTCODE - running it from flash is too slow on the RP2040.
// (Inline functions themselves must not carry FASTCODE: "section type conflict".)
#if __has_include("common/fastcode.hpp")
#include "common/fastcode.hpp"
#endif
#ifndef FASTCODE
#define FASTCODE
#endif
#define FXP_INLINE inline __attribute__((always_inline))

namespace fxplus
{

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

FXP_INLINE int32_t sat16(int32_t x)
{
    return x > 32767 ? 32767 : (x < -32768 ? -32768 : x);
}

/** Q15 multiply with rounding. |a| must stay below 65536. */
FXP_INLINE int32_t mulq(int32_t a, int32_t b)
{
    return (a * b + 16384) >> 15;
}

/** Smooth cubic soft clipper, unity gain at small levels, saturates at +-1.0. */
FXP_INLINE int32_t softclip(int32_t x)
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
    FXP_INLINE uint32_t next()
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

    FXP_INLINE void write(int32_t x)
    {
        buf[w] = static_cast<int16_t>(sat16(x));
        if (++w >= size)
        {
            w = 0;
        }
    }

    /** Sample written d writes ago (d = 1 is the newest). 1 <= d < size. */
    FXP_INLINE int32_t tap(uint32_t d) const
    {
        int32_t i = static_cast<int32_t>(w) - static_cast<int32_t>(d);
        if (i < 0)
        {
            i += static_cast<int32_t>(size);
        }
        return buf[i];
    }

    /** Fractional tap, d16 in 16.16 samples, linear interpolation. */
    FXP_INLINE int32_t tapFrac(uint32_t d16) const
    {
        // one index computation for both neighbours (same result as two tap() calls)
        const uint32_t di = d16 >> 16;
        const int32_t f = static_cast<int32_t>((d16 & 0xFFFFu) >> 1);
        int32_t i = static_cast<int32_t>(w) - static_cast<int32_t>(di);
        if (i < 0)
        {
            i += static_cast<int32_t>(size);
        }
        // the older neighbour sits one sample further back, i.e. at i - 1
        int32_t j = i - 1;
        if (j < 0)
        {
            j += static_cast<int32_t>(size);
        }
        const int32_t a = buf[i];
        const int32_t b = buf[j];
        return a + (((b - a) * f) >> 15);
    }
};

/** Schroeder allpass on a Line, read-before-write. */
FXP_INLINE int32_t allpass(Line &l, uint32_t d, int32_t g, int32_t x)
{
    const int32_t v = l.tap(d);
    const int32_t u = sat16(x + mulq(g, v));
    l.write(u);
    return sat16(v - mulq(g, u));
}

/** Allpass with a fractional (modulated) delay. */
FXP_INLINE int32_t allpassFrac(Line &l, uint32_t d16, int32_t g, int32_t x)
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
    FXP_INLINE void process(int32_t in, int32_t &out_l, int32_t &out_r)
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
    static FXP_INLINE uint32_t S(uint32_t base, uint32_t sz)
    {
        const uint32_t v = (base * sz) >> 16;
        return v < 1 ? 1 : v;
    }
    static FXP_INLINE uint32_t clampD(uint32_t base16, int32_t mod16)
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
        pa_ = pb_ = po_ = 0;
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

    /**
     * Tone control for clean upward shifts: a 2-pole lowpass before the grain buffer
     * (anti-aliasing, so octaves up do not fold back as metallic noise) and a 1-pole after it.
     * 32767 = filter off.
     */
    void setTone(int32_t pre_q15, int32_t post_q15)
    {
        pre_ = pre_q15 < 1000 ? 1000 : (pre_q15 > 32767 ? 32767 : pre_q15);
        post_ = post_q15 < 1000 ? 1000 : (post_q15 > 32767 ? 32767 : post_q15);
    }

    FXP_INLINE int32_t process(int32_t in)
    {
        if (!freeze_)
        {
            pa_ += mulq(pre_, sat16(in) - pa_);
            pb_ += mulq(pre_, pa_ - pb_);
            line_.write(pb_);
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
        po_ += mulq(post_, sat16(sum) - po_);
        return sat16(po_);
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

    int32_t pa_ = 0, pb_ = 0, po_ = 0;
    volatile int32_t pre_ = 32767;
    volatile int32_t post_ = 32767;
    volatile uint32_t ratio16_ = 131072;
    volatile uint32_t len_ = 4410;
    volatile uint32_t spray_ = 0;
    volatile bool freeze_ = false;
};

// ---------------------------------------------------------------------------
// Grain cloud ("MOSAIC" mode): up to 8 stereo grains with per-grain pitch,
// direction and pan, random spray, freeze with scanning read head.
// ---------------------------------------------------------------------------

class GrainCloud
{
public:
    static constexpr int kMaxGrains = 8;

    void attach(int16_t *buf_l, int16_t *buf_r, uint32_t size)
    {
        l_.attach(buf_l, size);
        r_.attach(buf_r, size);
        size16_ = size << 16;
        clear();
    }

    void clear()
    {
        l_.clear();
        r_.clear();
        for (auto &g : g_)
        {
            g.on = false;
        }
        hop_ = 0;
        scan16_ = 0;
        was_frozen_ = false;
        jump_req_ = false;
    }

    /** Playback ratio in 16.16 (65536 = original pitch). */
    void setPitch(uint32_t ratio16) { ratio16_ = ratio16; }

    /** Grain length in samples and number of overlapping grains (1..8). */
    void setTexture(uint32_t len, int32_t grains)
    {
        len_ = len < 128 ? 128 : len;
        grains_ = grains < 1 ? 1 : (grains > kMaxGrains ? kMaxGrains : grains);
    }

    /** 0..32767: spray, stereo spread, reverse grains, octave jumps, timing jitter. */
    void setChaos(int32_t q15) { chaos_ = q15 < 0 ? 0 : (q15 > 32767 ? 32767 : q15); }

    void setFreeze(bool f) { freeze_ = f; }

    /** While frozen: jump the scan head to a new random place (e.g. on clock). */
    void jump() { jump_req_ = true; }

    FXP_INLINE void process(int32_t in_l, int32_t in_r, int32_t &out_l, int32_t &out_r)
    {
        const bool frz = freeze_;
        if (frz != was_frozen_)
        {
            if (frz)
            {
                // start scanning half a buffer behind the newest sample
                int32_t s = static_cast<int32_t>(l_.w) - static_cast<int32_t>(l_.size / 2);
                if (s < 0)
                {
                    s += static_cast<int32_t>(l_.size);
                }
                scan16_ = static_cast<uint32_t>(s) << 16;
            }
            was_frozen_ = frz;
        }

        if (!frz)
        {
            l_.write(in_l);
            r_.write(in_r);
        }
        else
        {
            if (jump_req_)
            {
                jump_req_ = false;
                scan16_ = (rng_.next() % l_.size) << 16;
            }
            scan16_ += kScanInc;
            if (scan16_ >= size16_)
            {
                scan16_ -= size16_;
            }
        }

        if (hop_ == 0)
        {
            startGrain(frz);
            hop_ = nextHop();
        }
        hop_--;

        int32_t sum_l = 0;
        int32_t sum_r = 0;
        for (auto &g : g_)
        {
            if (!g.on)
            {
                continue;
            }
            const uint32_t i = g.pos16 >> 16;
            uint32_t j = i + 1;
            if (j >= l_.size)
            {
                j = 0;
            }
            const int32_t f = static_cast<int32_t>((g.pos16 & 0xFFFFu) >> 1);
            const int32_t al = l_.buf[i];
            const int32_t ar = r_.buf[i];
            const int32_t sl = al + (((l_.buf[j] - al) * f) >> 15);
            const int32_t sr = ar + (((r_.buf[j] - ar) * f) >> 15);

            const uint32_t wi = g.win >> 24;
            const int32_t wf = static_cast<int32_t>((g.win >> 9) & 0x7FFFu);
            const int32_t w = g_hann[wi] + (((g_hann[wi + 1] - g_hann[wi]) * wf) >> 15);

            sum_l += (((sl * w) >> 15) * g.gl) >> 15;
            sum_r += (((sr * w) >> 15) * g.gr) >> 15;

            // advance read position (forward or reverse)
            if (g.inc >= 0)
            {
                g.pos16 += static_cast<uint32_t>(g.inc);
                if (g.pos16 >= size16_)
                {
                    g.pos16 -= size16_;
                }
            }
            else
            {
                const uint32_t d = static_cast<uint32_t>(-g.inc);
                g.pos16 = (g.pos16 >= d) ? g.pos16 - d : g.pos16 + size16_ - d;
            }

            const uint32_t nw = g.win + g.win_inc;
            if (nw < g.win)
            {
                g.on = false;
            }
            g.win = nw;
        }

        const int64_t gain = kGain[grains_];
        out_l = softclip(static_cast<int32_t>((static_cast<int64_t>(sum_l) * gain) >> 15));
        out_r = softclip(static_cast<int32_t>((static_cast<int64_t>(sum_r) * gain) >> 15));
    }

private:
    struct Grain
    {
        uint32_t pos16 = 0;
        int32_t inc = 65536;
        uint32_t win = 0;
        uint32_t win_inc = 0;
        int32_t gl = 32767;
        int32_t gr = 32767;
        bool on = false;
    };

    uint32_t nextHop()
    {
        const uint32_t base = cur_len_ / static_cast<uint32_t>(grains_);
        const uint32_t jit = static_cast<uint32_t>((static_cast<uint64_t>(base) * static_cast<uint32_t>(chaos_)) >> 16); // up to +-50 %
        uint32_t hop = base - jit + (jit ? rng_.next() % (2 * jit + 1) : 0);
        return hop < 16 ? 16 : hop;
    }

    void startGrain(bool frz)
    {
        int active = 0;
        int free_slot = -1;
        for (int k = 0; k < kMaxGrains; k++)
        {
            if (g_[k].on)
            {
                active++;
            }
            else if (free_slot < 0)
            {
                free_slot = k;
            }
        }
        cur_len_ = len_;
        if (active >= grains_ || free_slot < 0)
        {
            return;
        }

        const int32_t chaos = chaos_;
        uint32_t ratio = ratio16_;
        uint32_t len = len_;

        // random octave jumps above 60 % chaos (up to 30 % of the grains)
        if (chaos > 19660)
        {
            const uint32_t prob = static_cast<uint32_t>(chaos - 19660) * 3 / 2; // 0..19660 of 65536
            const uint32_t rnd = rng_.next();
            if ((rnd & 0xFFFFu) < prob)
            {
                ratio = (rnd & 0x10000u) ? ratio * 2 : ratio / 2;
            }
        }
        if (ratio > 262144)
        {
            ratio = 262144;
        }
        if (ratio < 8192)
        {
            ratio = 8192;
        }

        // reverse grains: up to 50 % at full chaos
        const bool rev = (rng_.next() & 0xFFFFu) < static_cast<uint32_t>(chaos);

        const uint32_t avail = l_.size - 512;
        uint32_t spray = static_cast<uint32_t>((static_cast<uint64_t>(kMaxSpray) * static_cast<uint32_t>(chaos)) >> 15);
        if (spray > avail / 2)
        {
            spray = avail / 2;
        }

        uint32_t start;
        if (!frz)
        {
            // how fast the read head moves towards / away from the write head
            const uint32_t towards = (!rev && ratio > 65536) ? ratio - 65536 : 0;
            const uint32_t away = rev ? 65536 + ratio : (ratio < 65536 ? 65536 - ratio : 0);
            const uint32_t total = towards + away;
            if (total > 0)
            {
                const uint32_t maxlen = static_cast<uint32_t>((static_cast<uint64_t>(avail - 64 - spray) << 16) / total);
                if (len > maxlen)
                {
                    len = maxlen;
                }
            }
            if (len < 128)
            {
                len = 128;
            }
            uint32_t dist = 64 + static_cast<uint32_t>((static_cast<uint64_t>(len) * towards) >> 16);
            if (spray)
            {
                dist += rng_.next() % (spray + 1);
            }
            int32_t s = static_cast<int32_t>(l_.w) - static_cast<int32_t>(dist);
            if (s < 0)
            {
                s += static_cast<int32_t>(l_.size);
            }
            start = static_cast<uint32_t>(s);
        }
        else
        {
            int32_t s = static_cast<int32_t>(scan16_ >> 16);
            if (spray)
            {
                s -= static_cast<int32_t>(rng_.next() % (spray + 1));
            }
            if (s < 0)
            {
                s += static_cast<int32_t>(l_.size);
            }
            start = static_cast<uint32_t>(s);
        }

        // random pan, width grows with chaos
        const int32_t p = static_cast<int32_t>(((static_cast<int64_t>(rng_.next() & 0xFFFFu) - 32768) * chaos) >> 15);

        Grain &g = g_[free_slot];
        g.pos16 = start << 16;
        g.inc = rev ? -static_cast<int32_t>(ratio) : static_cast<int32_t>(ratio);
        g.win = 0;
        g.win_inc = 0xFFFFFFFFu / len;
        g.gl = 32767 - (p > 0 ? p : 0);
        g.gr = 32767 - (p < 0 ? -p : 0);
        g.on = true;
    }

    // overlap gain ~1.6/sqrt(N), index = number of grains
    static constexpr int32_t kGain[kMaxGrains + 1] = {0, 52429, 37073, 30270, 26214, 23447, 21404, 19816, 18536};
    static constexpr uint32_t kMaxSpray = 35280;  // 0.8 s
    static constexpr uint32_t kScanInc = 32768;   // frozen: scan at half speed (time-stretch)

    Line l_, r_;
    uint32_t size16_ = 0;
    Grain g_[kMaxGrains];
    uint32_t hop_ = 0;
    uint32_t cur_len_ = 4410;
    uint32_t scan16_ = 0;
    bool was_frozen_ = false;
    Rng rng_;

    volatile uint32_t ratio16_ = 65536;
    volatile uint32_t len_ = 4410;
    volatile int32_t grains_ = 4;
    volatile int32_t chaos_ = 0;
    volatile bool freeze_ = false;
    volatile bool jump_req_ = false;
};

} // namespace fxplus
