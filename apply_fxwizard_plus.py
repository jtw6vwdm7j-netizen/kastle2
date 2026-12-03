#!/usr/bin/env python3
"""
FX Wizard Plus - patch script for the Bastl Kastle 2 / Citadel repository.

Creates  code/src/apps/FxWizardPlus/  as a COPY of the official FX Wizard app
and adds two new modes:

    slot 2 (cyan)    REVERB   - replaces the flanger
    slot 10 (light blue) SHIMMER  - granular pitch shifter feeding a reverb
    slot 11 (warm white) MOSAIC   - granular cloud (pitch, texture, chaos, freeze/scan)

Nothing outside the new folder is modified. The official FX Wizard sources
stay untouched, so you can always build or flash the original again.

Usage:
    python3 apply_fxwizard_plus.py /path/to/kastle2
    python3 apply_fxwizard_plus.py /path/to/kastle2 --force   # overwrite an existing FxWizardPlus
"""

import re
import shutil
import sys
from pathlib import Path

APP_ID = "0x5B"  # community range 0x1x-0x9x, see APP_LIST.md

HERE = Path(__file__).resolve().parent


def die(msg):
    print(f"\n[FEHLER] {msg}\nAbgebrochen - am Original wurde nichts verändert.")
    sys.exit(1)


def sub_once(text, pattern, repl, what, flags=0):
    """Regex substitution that must match exactly once."""
    matches = list(re.finditer(pattern, text, flags))
    if len(matches) != 1:
        die(f"Anker für '{what}' {len(matches)}x gefunden (erwartet: 1). "
            "Vermutlich hat Bastl den FX-Wizard-Code geändert.")
    return re.sub(pattern, repl, text, count=1, flags=flags)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    force = "--force" in sys.argv
    if len(args) != 1:
        print(__doc__)
        sys.exit(1)

    repo = Path(args[0]).expanduser().resolve()
    apps = repo / "code" / "src" / "apps"
    src = apps / "FxWizard"
    dst = apps / "FxWizardPlus"
    ddl = repo / "code" / "src" / "common" / "dsp" / "utility" / "AdvancedDynamicDelayLine.hpp"

    for p in (src / "AppFxWizard.cpp", src / "AppFxWizard.hpp", src / "main.cpp", ddl, HERE / "ReverbShimmer.hpp"):
        if not p.exists():
            die(f"Datei nicht gefunden: {p}")

    if dst.exists():
        if not force:
            die(f"{dst} existiert schon. Mit --force überschreiben.")
        shutil.rmtree(dst)

    # Work on in-memory copies first, write only when everything matched.
    files = {}
    for f in src.iterdir():
        if f.is_file():
            files[f.name] = f.read_bytes()

    def txt(name):
        return files[name].decode("utf-8")

    hpp = txt("AppFxWizard.hpp")
    cpp = txt("AppFxWizard.cpp")
    main_cpp = txt("main.cpp")

    # ------------------------------------------------------------------ renames
    def rename_common(s):
        s = re.sub(r"\bAppFxWizard\b", "AppFxWizardPlus", s)
        s = s.replace("apps/FxWizard/", "apps/FxWizardPlus/")
        s = s.replace('"AppFxWizard.hpp"', '"AppFxWizardPlus.hpp"')
        s = re.sub(r"\bAdvancedDynamicDelayLine\b", "PlusDelayLine", s)
        s = s.replace("Mode::FLANGER", "Mode::REVERB")
        return s

    hpp = rename_common(hpp)
    cpp = rename_common(cpp)
    main_cpp = rename_common(main_cpp)

    # ------------------------------------------------------------------ header
    hpp = sub_once(hpp, r'#include "common/dsp/utility/PlusDelayLine\.hpp"',
                   '#include "PlusDelayLine.hpp"', "include delay line")
    hpp = sub_once(hpp, r'(#include "cc\.hpp"\n)',
                   r'\1#include "ReverbShimmer.hpp"\n', "include cc.hpp")
    hpp = sub_once(hpp, r"FLANGER,(\s*)// CYAN", r"REVERB,\1 // CYAN  (FX Wizard Plus)", "enum FLANGER")
    hpp = sub_once(hpp, r"(SHIFTER,\s*// LIGHT PINK\n)",
                   r"\1        SHIMMER,  // LIGHT BLUE (FX Wizard Plus)\n        MOSAIC,   // WARM WHITE (FX Wizard Plus)\n", "enum SHIFTER")
    hpp = sub_once(hpp, r"(WS2812::LIGHT_PINK,\n)(\s*\};)",
                   r"\1        WS2812::LIGHT_BLUE,\n        WS2812::WARM_WHITE,\n\2", "LED colors")
    hpp = sub_once(hpp, r"return 0xB1;", f"return {APP_ID}; // FX Wizard Plus (own EEPROM space)", "app id")

    members = """
    // ---------------- FX Wizard Plus: Reverb + Shimmer ----------------
    fxplus::PlateReverb reverb_;
    fxplus::GrainShifter grains_l_;
    fxplus::GrainShifter grains_r_;
    fxplus::GrainCloud cloud_;
    volatile bool rs_ready_ = false;   // buffers cleared and attached
    volatile bool rs_freeze_ = false;  // toggled by TRIG / MIDI note
    bool rs_active_ = false;           // one of our modes is running
    volatile int32_t rs_mix_target_ = 0;
    volatile int32_t rs_shimmer_fb_ = 0;
    int32_t rs_mix_ = 0;
    int32_t rs_fade_ = 0;
    int32_t rs_sm_a_ = 0;              // smoothed control values (anti-zipper)
    int32_t rs_sm_f_ = 0;
    int32_t rs_sm_t_ = 0;
    int32_t rs_sm_s_ = 0;
    bool rs_sm_init_ = false;
    int32_t rs_grain_l_ = 0;
    int32_t rs_grain_r_ = 0;
    void ReverbShimmerAttach();
    void ModeReverbShimmerInit();
    void ModeReverb();
    void ModeShimmer();
    void ModeMosaic();
    bool IsPlusMode() const { return mode_ == Mode::REVERB || mode_ == Mode::SHIMMER || mode_ == Mode::MOSAIC; }
    void RsMix(int32_t wet_l, int32_t wet_r);
    void UiReverbShimmer(int32_t dry_wet, int32_t feedback, int32_t time, int32_t stereo, bool clock_triggered);
    // -------------------------------------------------------------------

"""
    hpp = sub_once(hpp, r"(\n)([ \t]*void ModeInit\(\);)", lambda m: m.group(1) + members + m.group(2),
                   "declaration ModeInit")

    # ------------------------------------------------------------------ cpp
    # 1) attach our DSP to the long-delay buffers right after they are allocated
    cpp = sub_once(cpp, r"(delay_right_\s*=\s*std::make_unique<PlusDelayLine<q15least_t>>\(\s*50800\s*\);[^\n]*\n)",
                   r"\1    ReverbShimmerAttach();\n", "delay allocation")

    # 2) audio dispatch
    cpp = sub_once(cpp, r"case Mode::REVERB:(\s*)ModeFlanger\(\);(\s*)break;",
                   lambda m: ("case Mode::REVERB:" + m.group(1) + "ModeReverb();" + m.group(2) + "break;\n"
                              "\n        case Mode::SHIMMER:" + m.group(1) + "ModeShimmer();" + m.group(2) + "break;\n"
                              "\n        case Mode::MOSAIC:" + m.group(1) + "ModeMosaic();" + m.group(2) + "break;"),
                   "AudioLoop dispatch")

    # 3) ModeInit dispatch
    cpp = sub_once(cpp, r"case Mode::REVERB:(\s*)ModeFlangerInit\(\);(\s*)break;",
                   lambda m: ("case Mode::REVERB:\n    case Mode::SHIMMER:\n    case Mode::MOSAIC:" + m.group(1) +
                              "ModeReverbShimmerInit();" + m.group(2) + "break;"),
                   "ModeInit dispatch")

    # 4) ModeInit: give the delay lines back in a clean state when leaving our modes
    leave = """
    {
        // FX Wizard Plus: our modes borrow the long-delay memory
        const bool rs_now = IsPlusMode();
        if (rs_active_ && !rs_now)
        {
            rs_ready_ = false;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            delay_left_->Reset();
            delay_right_->Reset();
        }
        rs_active_ = rs_now;
    }
"""
    cpp = sub_once(cpp, r"(void AppFxWizardPlus::ModeInit\(\)\s*\{\n)", lambda m: m.group(1) + leave,
                   "ModeInit body")

    # 5) long delay must not be written in SHIMMER either
    cpp = sub_once(cpp, r"case Mode::REVERB:(\s*)case Mode::PITCHER:",
                   r"case Mode::REVERB:\1case Mode::SHIMMER:\1case Mode::MOSAIC:\1case Mode::PITCHER:", "WorkLongDelay")

    # 6) TRIG toggles freeze in our modes
    cpp = sub_once(cpp, r"(trigger_blink_counter = 40;\n)",
                   r"\1\n    if (IsPlusMode())\n    {\n"
                   r"        rs_freeze_ = !rs_freeze_;\n        return;\n    }\n", "ModeTrigger")
    cpp = sub_once(cpp, r"case Mode::REVERB:(\s*)lfo_left_\.Reset\(\);",
                   r"case Mode::REVERB:\n    case Mode::SHIMMER:\n    case Mode::MOSAIC:\1lfo_left_.Reset();", "ModeTrigger switch")

    # 7) UI parameters
    ui = ("\n    if (IsPlusMode())\n    {\n"
          "        UiReverbShimmer(dry_wet, feedback, time, stereo, clock_triggered);\n    }\n"
          "    else switch (mode_)\n    {\n    case Mode::SHIMMER:\n    case Mode::MOSAIC:\n        break;\n\n    case Mode::CRUSHER:")
    cpp = sub_once(cpp, r"\n[ \t]*switch \(mode_\)\s*\{\s*case Mode::CRUSHER:(?=\s*SetDryWet\(curve_map\(dry_wet, kMapCrusherGlobalDryWet\)\);)",
                   lambda m: ui, "UiLoop switch")

    # 8) LED: dimmed colour while frozen
    cpp = sub_once(cpp, r"(uint32_t color = kLedColors\[mode_\];\n)",
                   r"\1        if (rs_freeze_ && IsPlusMode())\n"
                   r"        {\n            color = WS2812::ApplyBrightness(color, 50);\n        }\n", "LED colour")

    # 9) includes + new member functions
    cpp = sub_once(cpp, r'(#include "AppFxWizardPlus\.hpp"\n)', r"\1#include <atomic>\n", "include own header")
    cpp += (HERE / "FxWizardPlusModes.inc").read_text(encoding="utf-8")

    # ------------------------------------------------------------------ main.cpp
    main_cpp = main_cpp.replace('#define APP_VERSION "draft"', '#define APP_VERSION "draft" // FX Wizard Plus')

    # ------------------------------------------------------------------ PlusDelayLine.hpp
    d = ddl.read_text(encoding="utf-8")
    d = re.sub(r"\bAdvancedDynamicDelayLine\b", "PlusDelayLine", d)
    idx = d.rfind("private:")
    if idx < 0:
        die("PlusDelayLine: 'private:' nicht gefunden")
    d = (d[:idx] + "public:\n    /** FX Wizard Plus: raw access so other effects can borrow the memory */\n"
         "    T *GetRawBuffer() { return line_.get(); }\n\n" + d[idx:])
    d = d.replace("@class PlusDelayLine", "@class PlusDelayLine (copy of AdvancedDynamicDelayLine for FX Wizard Plus)")

    # ------------------------------------------------------------------ sanity checks
    if re.search(r"EnumArray<\s*Mode\b", cpp) or len(re.findall(r"EnumArray<\s*Mode\b", hpp)) > 1:
        print("[WARNUNG] Weitere EnumArray<Mode,...> gefunden - bitte prüfen, ob sie einen 10. Eintrag brauchen.")

    # ------------------------------------------------------------------ write
    dst.mkdir()
    for name, data in files.items():
        if name in ("AppFxWizard.hpp", "AppFxWizard.cpp", "main.cpp", "CMakeLists.txt", "README.md"):
            continue
        (dst / name).write_bytes(data)
    (dst / "AppFxWizardPlus.hpp").write_text(hpp, encoding="utf-8")
    (dst / "AppFxWizardPlus.cpp").write_text(cpp, encoding="utf-8")
    (dst / "main.cpp").write_text(main_cpp, encoding="utf-8")
    (dst / "PlusDelayLine.hpp").write_text(d, encoding="utf-8")
    shutil.copy(HERE / "ReverbShimmer.hpp", dst / "ReverbShimmer.hpp")
    (dst / "CMakeLists.txt").write_text(
        "#\n# FX Wizard Plus - fork of the Bastl FX Wizard (MIT)\n#\n\n"
        "create_kastle2_app(\n"
        '    APP_NAME "fx-wizard-plus"\n'
        '    APP_USB_NAME "FX Wizard Plus"\n'
        '    APP_USB_PREFIX "K2FXP_"\n'
        "    APP_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/AppFxWizardPlus.cpp\n"
        ")\n", encoding="utf-8")
    (dst / "README.md").write_text(
        "# FX Wizard Plus\n\nFork of the Bastl FX Wizard with REVERB (slot 2, replaces the flanger), "
        "SHIMMER (slot 10) and MOSAIC (slot 11). See the original FX Wizard README for everything else.\n", encoding="utf-8")

    print(f"OK - {dst} angelegt.")
    print("Weiter mit:  ./configure.sh  &&  cd code/build  &&  make fx-wizard-plus")


if __name__ == "__main__":
    main()
