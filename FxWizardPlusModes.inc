
// ===========================================================================
// FX Wizard Plus - REVERB and SHIMMER modes
// (appended to the copied AppFxWizardPlus.cpp by apply_fxwizard_plus.py)
// ===========================================================================

namespace
{
// SHIMMER intervals selected by TIME (left -> right), 16.16 playback ratios
constexpr uint32_t kShimmerRatios[] = {
    32768,  // -12 semitones
    43740,  //  -7
    49097,  //  -5
    65536,  //   0  (pure granular texture)
    87480,  //  +5
    98193,  //  +7
    131072, // +12  (classic shimmer)
    196386, // +19
    262144, // +24
};
constexpr int32_t kShimmerSteps = static_cast<int32_t>(sizeof(kShimmerRatios) / sizeof(kShimmerRatios[0]));

// MOSAIC pitch: chromatic, -12 .. +12 semitones
constexpr uint32_t kSemitoneRatios[] = {
    32768, 34716, 36781, 38968, 41285, 43740, 46341, 49097, 52016, 55109, 58386, 61858, 65536,
    69433, 73562, 77936, 82570, 87480, 92682, 98193, 104032, 110218, 116772, 123715, 131072};
constexpr int32_t kSemitoneSteps = static_cast<int32_t>(sizeof(kSemitoneRatios) / sizeof(kSemitoneRatios[0]));


/** One shared copy of the reverb in RAM for REVERB and SHIMMER (the RAM code area is only 16 KB). */
FASTCODE void rs_reverb(fxplus::PlateReverb &rev, int32_t in, int32_t &out_l, int32_t &out_r)
{
    rev.process(in, out_l, out_r);
}

/** Pot value (POT_MIN..POT_MAX) -> 0..32767 */
inline int32_t rs_norm(int32_t v)
{
    const int64_t n = (static_cast<int64_t>(v) - POT_MIN) * 32767 / (POT_MAX - POT_MIN);
    return static_cast<int32_t>(n < 0 ? 0 : (n > 32767 ? 32767 : n));
}

/** a + (b - a) * x, x in 0..32767 */
inline int32_t rs_lerp(int32_t a, int32_t b, int32_t x)
{
    return a + static_cast<int32_t>((static_cast<int64_t>(b - a) * x) >> 15);
}

/** Glide between the entries of a ratio table; x in 0..32767 spans the whole table.
 *  No jumps between neighbouring steps, so turning TIME never clicks. */
inline uint32_t rs_table(const uint32_t *tbl, int32_t count, int32_t x)
{
    const int64_t pos = static_cast<int64_t>(x) * (count - 1); // 0 .. (count-1) * 32767
    int32_t idx = static_cast<int32_t>(pos >> 15);
    if (idx >= count - 1)
    {
        return tbl[count - 1];
    }
    const int32_t frac = static_cast<int32_t>(pos & 32767);
    const int64_t a = tbl[idx];
    const int64_t b = tbl[idx + 1];
    return static_cast<uint32_t>(a + (((b - a) * frac) >> 15));
}
} // namespace

void AppFxWizardPlus::ReverbShimmerAttach()
{
    fxplus::initHann();

    // REVERB lives in the left long-delay buffer (needs ~47.6k of 50.8k samples)
    reverb_.attach(delay_left_->GetRawBuffer(), static_cast<uint32_t>(delay_left_->GetMaxLength()));

    // Grain buffers: the right long-delay buffer split in two (2 x 0.57 s)
    const uint32_t half = static_cast<uint32_t>(delay_right_->GetMaxLength()) / 2;
    grains_l_.attach(delay_right_->GetRawBuffer(), half, 0x1234567u);
    grains_r_.attach(delay_right_->GetRawBuffer() + half, half, 0x7654321u);

    // MOSAIC uses both long-delay buffers completely (2 x 1.15 s, stereo)
    const size_t len_l = delay_left_->GetMaxLength();
    const size_t len_r = delay_right_->GetMaxLength();
    cloud_.attach(delay_left_->GetRawBuffer(), delay_right_->GetRawBuffer(),
                  static_cast<uint32_t>(len_l < len_r ? len_l : len_r));

    rs_ready_ = false;
    rs_active_ = false;
}

void AppFxWizardPlus::ModeReverbShimmerInit()
{
    // Audio keeps passing dry signal while the shared buffers are wiped
    rs_ready_ = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);

    cloud_.clear(); // wipes both shared buffers completely
    reverb_.clear();
    grains_l_.clear();
    grains_r_.clear();
    rs_grain_l_ = 0;
    rs_grain_r_ = 0;
    rs_fade_ = 0;
    rs_freeze_ = false;
    rs_sm_init_ = false; // controls snap to their current position on mode entry

    std::atomic_signal_fence(std::memory_order_seq_cst);
    rs_ready_ = true;
}

FASTCODE void AppFxWizardPlus::RsMix(int32_t wet_l, int32_t wet_r)
{
    // smooth dry/wet and fade the wet signal in after a mode change
    rs_mix_ += (rs_mix_target_ - rs_mix_) >> 7;
    if (rs_fade_ < 32767)
    {
        rs_fade_ += 16;
        if (rs_fade_ > 32767)
        {
            rs_fade_ = 32767;
        }
    }
    const int32_t wet_gain = fxplus::mulq(rs_mix_, rs_fade_);
    const int32_t dry_gain = 32767 - rs_mix_;

    output_left_ = fxplus::sat16(fxplus::mulq(fxplus::sat16(input_left_), dry_gain) + fxplus::mulq(fxplus::sat16(wet_l), wet_gain));
    output_right_ = fxplus::sat16(fxplus::mulq(fxplus::sat16(input_right_), dry_gain) + fxplus::mulq(fxplus::sat16(wet_r), wet_gain));
}

FASTCODE void AppFxWizardPlus::ModeReverb()
{
    if (!rs_ready_)
    {
        output_left_ = input_left_;
        output_right_ = input_right_;
        return;
    }
    int32_t rl;
    int32_t rr;
    rs_reverb(reverb_, (input_left_ + input_right_) >> 1, rl, rr);
    RsMix(rl, rr);
}

FASTCODE void AppFxWizardPlus::ModeShimmer()
{
    if (!rs_ready_)
    {
        output_left_ = input_left_;
        output_right_ = input_right_;
        return;
    }

    // Classic shimmer: the pitch shifter sits only inside the reverb's feedback loop.
    // The input gets 6 dB headroom so hot eurorack levels never hit the soft clipper.
    const int32_t grains_mono = (rs_grain_l_ + rs_grain_r_) >> 1;
    const int32_t in_mono = (fxplus::sat16(input_left_) + fxplus::sat16(input_right_)) >> 2;
    const int32_t rev_in = fxplus::softclip(in_mono + fxplus::mulq(rs_shimmer_fb_, grains_mono));

    int32_t rl;
    int32_t rr;
    rs_reverb(reverb_, rev_in, rl, rr);

    // grains are cut from the reverb tail only (anti-alias filtered inside the shifter),
    // so the octave blooms smoothly in the tail instead of doubling the dry signal
    // one (mono) shifter is enough: the shimmer feedback is mono anyway, and it halves the CPU load
    rs_grain_l_ = grains_l_.process((rl + rr) >> 1);
    rs_grain_r_ = rs_grain_l_;

    // +3.5 dB make-up for the input headroom, plus a little of the shifted tail directly
    const int32_t direct = rs_shimmer_fb_ >> 1;
    RsMix((rl * 3 >> 1) + fxplus::mulq(rs_grain_l_, direct),
          (rr * 3 >> 1) + fxplus::mulq(rs_grain_r_, direct));
}

FASTCODE void AppFxWizardPlus::ModeMosaic()
{
    if (!rs_ready_)
    {
        output_left_ = input_left_;
        output_right_ = input_right_;
        return;
    }
    int32_t wl;
    int32_t wr;
    cloud_.process(fxplus::sat16(input_left_), fxplus::sat16(input_right_), wl, wr);
    RsMix(wl, wr);
}

void AppFxWizardPlus::UiReverbShimmer(int32_t dry_wet, int32_t feedback, int32_t time, int32_t stereo, bool clock_triggered)
{
    // We mix dry/wet ourselves (smoothly), so the global mix is fully wet
    // and the global feedback path is switched off.
    SetDryWet(Q15_MAX);
    feedback_volume_ = Q15_ZERO;
    feedback_delay_ = 100;

    // Anti-zipper: glide the control values instead of jumping to them.
    // Turning a knob (or a square LFO on it) then changes the sound smoothly
    // instead of stepping, which is what made the pot sound like a crackle.
    const int32_t raw_a = rs_norm(dry_wet);
    const int32_t raw_f = rs_norm(feedback);
    const int32_t raw_t = rs_norm(time);
    const int32_t raw_s = rs_norm(stereo);
    if (!rs_sm_init_)
    {
        rs_sm_a_ = raw_a;
        rs_sm_f_ = raw_f;
        rs_sm_t_ = raw_t;
        rs_sm_s_ = raw_s;
        rs_sm_init_ = true;
    }
    else
    {
        rs_sm_a_ += (raw_a - rs_sm_a_) >> 3;
        rs_sm_f_ += (raw_f - rs_sm_f_) >> 4;
        rs_sm_t_ += (raw_t - rs_sm_t_) >> 4;
        rs_sm_s_ += (raw_s - rs_sm_s_) >> 4;
    }
    const int32_t a = rs_sm_a_;
    const int32_t f = rs_sm_f_;
    const int32_t t = rs_sm_t_;
    const int32_t s = rs_sm_s_;

    rs_mix_target_ = a;

    (void)clock_triggered;

    if (mode_ == Mode::REVERB)
    {
        // FEEDBACK = decay time, 0.30 .. 0.995 (one continuous curve, no jump at the top)
        const int32_t decay = rs_lerp(9830, 32604, f);
        reverb_.setDecay(decay);
        reverb_.setDamping(rs_lerp(29491, 19661, f)); // long tails get darker
        // TIME = room size (small room .. huge hall) and predelay
        reverb_.setSize(static_cast<uint32_t>(rs_lerp(16384, 85197, t)));
        reverb_.setPredelay(static_cast<uint32_t>(rs_lerp(100, 3500, t)));
        // STEREO (SHIFT + FEEDBACK MOD) = tank modulation / chorus depth
        reverb_.setModDepth(rs_lerp(0, 24 * 256, s));
        reverb_.setFreeze(rs_freeze_);
    }
    else if (mode_ == Mode::MOSAIC)
    {
        // TIME = pitch, chromatic -12 .. +12 semitones (TIME CV / stepped CV can sequence it)
        // glides between the semitone ratios, so no step clicks while turning
        cloud_.setPitch(rs_table(kSemitoneRatios, kSemitoneSteps, t));

        // FEEDBACK = texture: few long grains (left) .. many tiny grains (right)
        const int32_t inv = 32767 - f;
        const uint32_t len = 660 + static_cast<uint32_t>((((inv * inv) >> 15) * 11025) >> 15); // 265 ms .. 15 ms
        const int32_t grains = 2 + ((f * 7) >> 15);                                             // 2 .. 8
        cloud_.setTexture(len, grains);

        // STEREO = chaos: spray, stereo spread, reverse grains, octave jumps, timing jitter
        cloud_.setChaos(s);

        // TRIG = freeze; while frozen the read head scans at half speed (time-stretch),
        // every clock pulse throws it to a new random spot
        cloud_.setFreeze(rs_freeze_);
        if (clock_triggered && rs_freeze_)
        {
            cloud_.jump();
        }
    }
    else // SHIMMER
    {
        reverb_.setDecay(rs_lerp(27853, 31457, f)); // 0.85 .. 0.96
        reverb_.setDamping(24576);
        reverb_.setSize(72090);                     // 1.1 x plate
        reverb_.setPredelay(800);
        reverb_.setModDepth(5 * 256);
        reverb_.setFreeze(false);

        // FEEDBACK = how much of the pitched tail goes back into the reverb (0 = plain reverb)
        rs_shimmer_fb_ = rs_lerp(0, 19661, f); // max 0.6

        // TIME = interval
        int32_t step = (t * kShimmerSteps) >> 15;
        if (step >= kShimmerSteps)
        {
            step = kShimmerSteps - 1;
        }
        const uint32_t ratio = kShimmerRatios[step];

        // STEREO: first 35 % = clean shimmer (160 ms grains, no randomness),
        // above that it morphs into a granular cloud (short grains, random spray)
        uint32_t len = 7000;
        uint32_t spray = 0;
        if (s > 11469)
        {
            const int32_t mm = static_cast<int32_t>((static_cast<int64_t>(s - 11469) << 15) / (32767 - 11469));
            len = static_cast<uint32_t>(rs_lerp(7000, 1100, mm));   // 160 ms .. 25 ms
            spray = static_cast<uint32_t>(rs_lerp(0, 11000, mm));   // 0 .. 250 ms
        }
        grains_l_.setParams(ratio, len, spray);
        grains_r_.setParams(ratio, len, spray);
        grains_l_.setTone(16384, 22938);  // anti-alias ~3.5 kHz 2-pole before, ~7 kHz after
        grains_r_.setTone(16384, 22938);

        // TRIG = freeze the grain buffer (granular freeze)
        grains_l_.setFreeze(rs_freeze_);
        grains_r_.setFreeze(rs_freeze_);
    }
}
