#pragma once
#include <cstdint>

/// @brief Absolute yaw from two encoders on small gears meshed with the big yaw gear.
/// @details The fine gear turns exactly YAW_SECTIONS times per yaw turn, so it gives an accurate angle within one
/// section (40 degrees). The section gear is one tooth smaller, so how far it has got ahead of the fine gear tells
/// which section the yaw is in. That is only needed to find the yaw at power-on; after that the fine gear is followed,
/// so one bad section reading can't make the yaw jump.
/// @note A gear that skips teeth, or is refitted in a different tooth, needs its encoder offset measured again.
class TwoGearYaw {
  public:
    /// @brief Teeth on the big yaw gear
    static constexpr int YAW_TEETH = 333;
    /// @brief Teeth on the fine gear, must divide YAW_TEETH
    static constexpr int FINE_TEETH = 37;
    /// @brief Fine gear turns per yaw turn
    static constexpr int YAW_SECTIONS = YAW_TEETH / FINE_TEETH;
    /// @brief Teeth on the section gear, one less than FINE_TEETH and a multiple of YAW_SECTIONS
    static constexpr int SECTION_TEETH = 36;
    static_assert(YAW_TEETH % FINE_TEETH == 0 && SECTION_TEETH == FINE_TEETH - 1 && SECTION_TEETH % YAW_SECTIONS == 0);

    /// @brief How far the gap between the gears may be from a whole tooth for the section to be trusted, in teeth
    static constexpr float GAP_TOLERANCE = 0.35f;
    /// @brief Readings in a row that must give the same section before the yaw is trusted
    static constexpr uint32_t READS_TO_LOCK = 10;
    /// @brief Bad fine readings in a row before the section has to be found again. The yaw must turn less than half a
    /// section (20 degrees) in this time, which at 1 kHz allows 1000 degrees per second.
    static constexpr uint32_t MAX_MISSED_READS = 20;

    /// @brief Update the yaw with this loop's encoder readings
    /// @param fine_angle Fine encoder angle with direction and offset applied (radians, any number of turns)
    /// @param fine_valid Whether the fine encoder's last read was good
    /// @param section_angle Section encoder angle with direction and offset applied (radians, any number of turns)
    /// @param section_valid Whether the section encoder's last read was good
    void update(float fine_angle, bool fine_valid, float section_angle, bool section_valid);

    /// @brief Get the yaw, held at its last good value while readings are bad
    /// @return Yaw angle in [0, 2*PI) (radians), 0 until first locked
    float get_angle() const;

    /// @brief Whether the section is known, so the yaw can be trusted
    /// @return True if locked
    bool is_locked() const { return locked; }

    /// @brief Good section readings in a row that disagree with the yaw being followed
    /// @return Number of readings, a growing count means a gear has slipped or the yaw is wrong
    uint32_t get_disagreements() const { return disagreements; }

  private:
    /// @brief Yaw in teeth of the big gear, in [0, YAW_TEETH)
    float yaw_teeth = 0.0f;
    /// @brief Whether the section is known
    bool locked = false;
    /// @brief Section given by the last good reading while finding the section
    int candidate_section = 0;
    /// @brief Readings in a row that gave candidate_section
    uint32_t agreements = 0;
    /// @brief Bad fine readings in a row
    uint32_t missed_reads = 0;
    /// @brief Good section readings in a row that disagree with the yaw being followed
    uint32_t disagreements = 0;
};
