#pragma once

#include <cmath>
#include <cstdint>

#include "dali.h"

namespace esphome {
namespace dali {

/// Marker for an unset 4-bit/8-bit configuration value (fade time, fade rate, dimming curve).
static constexpr uint8_t DALI_CONFIG_UNSET = 0xFF;

/// What the ESP believes about one control gear on the bus.
///
/// The ESP is the source of truth: every level frame it sends updates this model first,
/// and anything that cannot be predicted (UP/DOWN, scenes) marks the device dirty so
/// it is read back with QUERY ACTUAL LEVEL once the bus settles.
struct DaliDeviceState {
    bool present{false};
    uint8_t level{0};        ///< 0 = off, otherwise min_level..max_level
    uint8_t min_level{1};
    uint8_t max_level{254};
    uint16_t groups{0};      ///< Bit n = member of group n (as programmed in the ballast)
    bool dirty{false};       ///< Level uncertain, read back pending

    /// Level the ballast actually settles to when sent a DAPC of `requested`.
    uint8_t clamp(uint8_t requested) const {
        if (requested == 0)
            return 0;
        if (requested < min_level)
            return min_level;
        if (requested > max_level)
            return max_level;
        return requested;
    }
};

/// Per-device configuration written to the ballast at boot (only when it differs).
struct DaliDeviceConfig {
    uint8_t fade_time{DALI_CONFIG_UNSET};      ///< 0..15
    uint8_t fade_rate{DALI_CONFIG_UNSET};      ///< 1..15
    uint8_t dimming_curve{DALI_CONFIG_UNSET};  ///< DaliLedDimmingCurve (DT6 only)

    /// Field-wise overlay: values set in `over` win.
    DaliDeviceConfig overlaid_by(const DaliDeviceConfig &over) const {
        DaliDeviceConfig r = *this;
        if (over.fade_time != DALI_CONFIG_UNSET) r.fade_time = over.fade_time;
        if (over.fade_rate != DALI_CONFIG_UNSET) r.fade_rate = over.fade_rate;
        if (over.dimming_curve != DALI_CONFIG_UNSET) r.dimming_curve = over.dimming_curve;
        return r;
    }
};

/// Anything mirroring part of the bus model (light entities, group entities).
/// Called after every model change; implementations must be idempotent and only
/// publish when what they display differs from the model.
class DaliStateListener {
public:
    virtual ~DaliStateListener() = default;
    virtual void on_dali_state_changed() = 0;
};

/// True when a frame sent to `target` (short, group or broadcast address) reaches device `addr`.
inline bool dali_addr_targets(short_addr_t target, short_addr_t addr, uint16_t groups) {
    if (target == ADDR_BROADCAST)
        return true;
    if ((target & ADDR_GROUP_MASK) == ADDR_GROUP)
        return (groups >> (target & 0x0F)) & 1;
    return target == addr;
}

// Single brightness <-> arc level mapping used by every entity.
// Linear 1..254: the perceptual curve is the ballast's job (dimming_curve), and the
// ballast clamps to its own min/max. Round-trip level -> brightness -> level is exact.

inline uint8_t dali_brightness_to_level(float brightness) {
    if (brightness <= 0.0f)
        return 1;
    if (brightness >= 1.0f)
        return 254;
    return static_cast<uint8_t>(std::lround(brightness * 253.0f) + 1);
}

inline float dali_level_to_brightness(uint8_t level) {
    // Brightness 0.0 means "off" to ESPHome, so level 1 maps to a tiny positive value
    // that still rounds back to level 1.
    if (level <= 1)
        return 0.001f;
    return static_cast<float>(level - 1) / 253.0f;
}

}  // namespace dali
}  // namespace esphome
