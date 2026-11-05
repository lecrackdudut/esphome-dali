#pragma once

#include <esphome.h>
#include "esphome/components/light/light_output.h"
#include "esphome_dali.h"

namespace esphome {
namespace dali {

enum class DaliColorMode {
    AUTO,
    ON_OFF,
    BRIGHTNESS,
    COLOR_TEMPERATURE,
};

/// A light entity mirroring one DALI address: a single device (0..63),
/// a group (0x40 | group) or broadcast.
///
/// The entity never owns the truth: it asks the bus to apply levels and
/// re-publishes whatever the bus model says (`on_dali_state_changed`).
/// Re-publishing goes through a normal LightCall so triggers/HA stay
/// consistent; the resulting write_state() is recognised by the echo token
/// and does not hit the bus.
///
/// Fades are normally the ballast's job (fade_time). An explicit HA transition
/// still works: ESPHome interpolates and each step is a DAPC (identical levels
/// are skipped by the bus), the model and the other entities follow live.
class DaliLight : public light::LightOutput, public DaliStateListener, public Component {
 public:
    explicit DaliLight(DaliBusComponent *parent) : bus(parent) {}

    light::LightTraits get_traits() override;

    void setup_state(light::LightState *state) override;
    void write_state(light::LightState *state) override;

    void on_dali_state_changed() override;

    void set_address(uint8_t address, bool reserve_for_yaml = true) {
        address_ = address;

        // Reserve the short address so discovery won't create a duplicate.
        // Dynamic (discovery) lights and group entities pass reserve_for_yaml=false.
        if (reserve_for_yaml && this->address_ <= ADDR_SHORT_MAX) {
            bus->register_static_addr(address_);
        }
    }
    uint8_t get_address() const { return address_; }

    void set_cold_white_temperature(float cold_white_temperature) { cold_white_temperature_ = cold_white_temperature; }
    void set_warm_white_temperature(float warm_white_temperature) { warm_white_temperature_ = warm_white_temperature; }

    void set_color_mode(DaliColorMode color_mode) { color_mode_ = color_mode; }

    // NOTE: Must have a lower priority number than the DALI bus component
    float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
    bool is_device_() const { return address_ <= ADDR_SHORT_MAX; }
    /// Level the entity currently shows (0 = off).
    uint8_t displayed_level_() const;
    /// Publish the bus model to the entity. `force` also publishes when equal (boot).
    void sync_from_model_(bool force);

    DaliBusComponent *bus;
    light::LightState *state_{nullptr};

    uint8_t address_{ADDR_BROADCAST};

    float cold_white_temperature_{100.0f};  // 10000K
    float warm_white_temperature_{370.0f};  // 2700K
    float dali_tc_coolest_{COLOR_MIREK_COOLEST};
    float dali_tc_warmest_{400.0f};
    optional<DaliColorMode> color_mode_;
    bool tc_supported_{false};
    uint16_t last_temperature_{0};
    optional<float> initial_color_temp_;  ///< Normalised 0..1, read from the device at boot

    bool booted_{false};
    optional<uint8_t> echo_;  ///< Level of a write_state() we caused ourselves
    uint8_t written_{0};      ///< Level of the last write_state() (what the output was told)
};

}  // namespace dali
}  // namespace esphome
