"""Appends the 2026-11-24 ZWO ASI290MM Mini LED-timing results to the
existing docs/261119 Phillips led_timing_latency_distribution.pptx deck
(the OV9281 LED-latency-distribution deck) rather than building a new
file -- this is a direct continuation of that characterization on a
second camera, using the same closed-loop methodology.

Reuses every slide-builder/style helper from
build_led_timing_histogram_slides.py by importing it as a module (its
own slide-building calls are guarded behind __main__, so importing is
safe and doesn't regenerate that file).

Run by hand to append; rerun to regenerate from scratch if the deck
needs rebuilding (loads the CURRENT on-disk deck and appends on top of
whatever slides are already there, so don't run this twice without
first restoring the pre-ASI version if a clean re-append is needed).
"""

from pptx import Presentation

import build_led_timing_histogram_slides as base

RESULTS = base.RESULTS


def main():
    prs = Presentation("docs/261119 Phillips led_timing_latency_distribution.pptx")

    base.add_step_slide(
        prs,
        "A second camera, same closed-loop method",
        [
            ("01", "New hardware",
             "ZWO ASI290MM Mini -- a USB astronomy camera, not one of this project's Pi CSI "
             "cameras."),
            ("02", "Same method",
             "Identical closed-loop toggle-and-confirm test, including the random-delay fix from "
             "slide 4."),
            ("03", "Robust by design",
             "Capture timeouts scale off the real measured frame period, not exposure -- any "
             "hiccup is capped at ~50ms."),
            ("04", "Same lesson",
             "ROI size (USB data volume), not exposure time, turned out to be the real speed "
             "lever."),
        ],
        ("WHAT 'BANDWIDTHOVERLOAD' MEANS",
         "ZWO's SDK throttles how fast the camera may push data over USB (40-100%). Push it too "
         "far past the link's real limit and you get the dropped-frame 'overload' it exists to "
         "prevent. 94 was the sweet spot found by sweeping, not a default guess."),
        "led_timing_histogram_test_asi.py · ZWO ASI290MM Mini via zwoasi / libASICamera2 · 7",
    )

    base.add_full_image_slide(
        prs,
        "The physical setup",
        RESULTS + "asi290_physical_setup.png",
        ("WHAT THIS SHOWS",
         "The ZWO ASI290MM Mini (lens mounted) and the GPIO22 heartbeat LED used to physically "
         "line up the camera's field of view before running these tests."),
        "Bench setup · ASI290MM Mini + GPIO22 heartbeat LED · 8",
    )

    base.add_full_image_slide(
        prs,
        "ROI size is the real speed lever",
        RESULTS + "led_timing_histogram_asi_roi_comparison.png",
        ("THE TWO QUESTIONS THIS ANSWERED",
         "(1) Shrinking the ROI wins big: full-sensor's ~53ms mean collapses to ~4ms by 320x240 "
         "and under 2ms at 96x72. (2) Exposure is NOT the floor: 1000us vs 5us at 96x72 left the "
         "frame period unchanged (1.04ms vs 1.03ms) -- the floor is USB data volume, not exposure."),
        "led_timing_histogram_test_asi.py, 7 ROI sizes, exposure=1ms gain=150 held constant throughout · 9",
    )

    base.add_closing_slide(
        prs,
        "Where the ASI290MM Mini stands",
        [
            ("ROI size, not exposure, is the real lever:", "exposure time has zero measured "
             "effect on frame rate at any size tested; shrinking the ROI is what actually buys "
             "speed."),
            ("The bandwidth setting is a flow valve, not a speed source:",
             "raising it toward the USB link's real ceiling helps, up to a point -- push past "
             "that and you get the dropped-frame overload it exists to prevent."),
            ("320x240 and smaller comfortably clear the 10ms budget:", "mean latency drops from "
             "53ms (full sensor) to under 2ms (96x72); 640x480 and up do not clear it."),
            ("The timeout fix generalizes:", "a single capture hiccup is now bounded to ~50ms "
             "instead of ~500ms+, at any ROI size."),
        ],
        "Open: 64x96 hit one repeatable transient USB timeout per 10s run (bounded safely, not "
        "corrupting) — 96x72 (zero errors, twice) is the safer 'smallest practical' choice for now.",
        10,
    )

    out_path = "docs/261119 Phillips led_timing_latency_distribution.pptx"
    prs.save(out_path)
    print(f"Saved {out_path} ({len(prs.slides.__iter__.__self__._sldIdLst)} slides)")


if __name__ == "__main__":
    main()
