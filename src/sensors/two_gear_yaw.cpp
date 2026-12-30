#include "two_gear_yaw.hpp"
#include "utils/wrapping.hpp"
#include <Arduino.h>
#include <cmath>

void TwoGearYaw::update(float fine_angle, bool fine_valid, float section_angle, bool section_valid) {
    if (!fine_valid) {
        agreements = 0;
        if (++missed_reads > MAX_MISSED_READS) {
            locked = false;
        }
        return;
    }
    missed_reads = 0;

    constexpr float TURN = 2.0f * static_cast<float>(PI);
    float fine_teeth = Utils::wrap(fine_angle, 0.0f, TURN) * (FINE_TEETH / TURN);
    float section_teeth = Utils::wrap(section_angle, 0.0f, TURN) * (SECTION_TEETH / TURN);

    float gap = section_teeth - fine_teeth;
    int whole_gap = static_cast<int>(lroundf(gap));
    int measured_section = (whole_gap % YAW_SECTIONS + YAW_SECTIONS) % YAW_SECTIONS;
    bool section_good = section_valid && fabsf(gap - whole_gap) < GAP_TOLERANCE;

    int section;
    if (locked) {
        // Follow the fine gear: the yaw is in whichever section puts it closest to where it just was
        section = static_cast<int>(lroundf((yaw_teeth - fine_teeth) / FINE_TEETH) + YAW_SECTIONS) % YAW_SECTIONS;
        if (section_good) {
            disagreements = measured_section == section ? 0 : disagreements + 1;
        }
    } else {
        if (!section_good) {
            agreements = 0;
            return;
        }
        agreements = measured_section == candidate_section ? agreements + 1 : 1;
        candidate_section = measured_section;
        if (agreements < READS_TO_LOCK) {
            return;
        }
        section = measured_section;
        locked = true;
        disagreements = 0;
    }
    yaw_teeth = fine_teeth + section * FINE_TEETH;
}

float TwoGearYaw::get_angle() const { return yaw_teeth * (2.0f * static_cast<float>(PI) / YAW_TEETH); }
