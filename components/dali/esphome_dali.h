#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/optional.h"
#include "esphome/components/light/light_state.h"
#include <string>
#include <vector>
#include "dali.h"
#include "dali_phy.h"
#include "dali_state.h"

#ifdef USE_DALI_API_ACTIONS
#include "esphome/components/api/custom_api_device.h"
#endif

#ifdef USE_DALI_DEBUG
#include "dali_debug.h"
#endif

#ifdef USE_DALI_COMMISSIONING
#include "dali_commissioning.h"
#endif

namespace esphome {
namespace dali {

enum class DaliInitMode {
    DiscoverOnly,
    InitializeUnassigned,
    InitializeAll
};

enum class DaliStepDirection : uint8_t { UP, DOWN };

class DaliBusComponent : public esphome::Component, public ::DaliPort
#ifdef USE_DALI_API_ACTIONS
    , public esphome::api::CustomAPIDevice
#endif
{
public:
    DaliBusComponent()
        : esphome::Component { }
        , dali { *this }
    { }

    void setup() override;
    void loop() override;
    void dump_config() override;
    void on_shutdown() override;

    void set_tx_pin(esphome::GPIOPin* tx_pin) { m_txPin = tx_pin; }
    void set_rx_pin(esphome::GPIOPin* rx_pin) { m_rxPin = rx_pin; }

    /// @brief Perform automatic device discovery on setup.
    /// Light components will automatically be created and appear in HomeAssistant
    void do_device_discovery() { m_discovery = true; }

    /// @brief Initialize long and short addresses for devices on the bus.
    /// @param mode
    ///         InitializeUnassigned - only devices without a short address get one
    ///         InitializeAll - factory-style reset: re-randomize and reassign every device
    void do_initialize_addresses(DaliInitMode mode = DaliInitMode::InitializeUnassigned) { m_initialize_addresses = mode; }

#ifdef USE_DALI_DEBUG
    /// Enable Home Assistant debug entities (traffic sniffer + command buttons).
    void enable_debug() { m_debug = true; }

    void run_debug_action(DaliDebugAction action);
    void set_debug_target_addr(short_addr_t addr);
    bool debug_rx_is_high() const;
    /// Send a query and return PHY status; optional out_data receives the reply byte.
    uint8_t send_query_debug(short_addr_t addr, DaliCommand command, uint8_t *out_data);
#endif

#ifdef USE_DALI_COMMISSIONING
    /// Enable Home Assistant commissioning entities (groups / fade / scenes).
    void enable_commissioning() { m_commissioning = true; }

    void run_commissioning_action(DaliCommissioningAction action);
    void set_commissioning_target_addr(short_addr_t addr);
    void set_commissioning_group(uint8_t group);
    void set_commissioning_scene(uint8_t scene);
    void set_commissioning_fade_time(uint8_t fade_time);
    void set_commissioning_fade_rate(uint8_t fade_rate);
    /// Send a query and return PHY status; optional out_data receives the reply byte.
    uint8_t send_query_commissioning(short_addr_t addr, DaliCommand command, uint8_t *out_data);
#endif


    // ------------------------------------------------------------------
    // Bus state model: the ESP is the source of truth, HA mirrors it.
    // ------------------------------------------------------------------

    DaliDeviceState &device(short_addr_t addr) { return m_devices[addr & ADDR_SHORT_MAX]; }
    const DaliDeviceState &device(short_addr_t addr) const { return m_devices[addr & ADDR_SHORT_MAX]; }

    /// Entities mirroring the model register here; they are told after every change.
    void add_listener(DaliStateListener *listener) { m_listeners.push_back(listener); }

    /// Make an entity addressable by the HA actions (matched on its object_id hash).
    void register_target(light::LightState *state, short_addr_t addr);

    /// Send one DAPC to a short / group / broadcast address and update the model.
    /// The frame is skipped when every targeted device is already at that level,
    /// unless `force` (e.g. a pending colour temperature needs activating).
    void apply_level(short_addr_t target, uint8_t level, bool force = false);

    /// Send a native UP/DOWN. UP on an off device becomes ON AND STEP UP.
    /// The resulting levels are read back once the bus has settled.
    void step(short_addr_t target, DaliStepDirection direction);

    /// Mark targeted devices as uncertain; they are read back after `delay_ms`.
    void request_readback(short_addr_t target, uint32_t delay_ms = 0);

    /// Aggregate of the targeted devices as an entity should display it:
    /// off when all are off, else the mean level of those on. Empty when unknown.
    optional<uint8_t> aggregate_level(short_addr_t target) const;

    /// Commissioning changed group membership out of band: keep the model in sync.
    void on_groups_changed(short_addr_t addr, uint16_t groups);

    // Configuration (from codegen)
    void set_default_config(uint8_t fade_time, uint8_t fade_rate, uint8_t dimming_curve) {
        m_default_config = {fade_time, fade_rate, dimming_curve};
    }
    /// Values from a `dali: groups:` entry, applied to one member.
    void set_group_member_config(short_addr_t addr, uint8_t fade_time, uint8_t fade_rate, uint8_t dimming_curve);
    /// Values from a `light: platform: dali` entry (highest priority).
    void set_light_config(short_addr_t addr, uint8_t fade_time, uint8_t fade_rate, uint8_t dimming_curve);
    /// Declare membership (see manage_groups).
    void add_group_member(uint8_t group, short_addr_t addr);
    /// YAML is authoritative for group membership: undeclared memberships are removed at boot.
    void manage_groups() { m_manage_groups = true; }

    /// Send a query and return the PHY status; `out` receives the reply byte.
    uint8_t query_raw(short_addr_t addr, uint8_t command, uint8_t *out);
    /// Device-type extended query (ENABLE DEVICE TYPE + query).
    uint8_t query_extended_raw(short_addr_t addr, DaliDeviceType type, uint8_t command, uint8_t *out);

    // NOTE: Must have a higher priority number than the components that depend on this.
    // ie, this must be initialized first.
    float get_setup_priority() const override { return esphome::setup_priority::HARDWARE; }

    void register_static_addr(short_addr_t short_addr) {
        if (short_addr <= ADDR_SHORT_MAX && m_addresses[short_addr] == 0) {
            m_addresses[short_addr] = 0xFFFFFF;
        }
    }

    void register_discovered_addr(short_addr_t short_addr, uint32_t long_addr) {
        if (short_addr <= ADDR_SHORT_MAX) {
            m_addresses[short_addr] = long_addr;
        }
    }

    bool is_addr_reserved_yaml(short_addr_t short_addr) const {
        return short_addr <= ADDR_SHORT_MAX && m_addresses[short_addr] == 0xFFFFFF;
    }

    short_addr_t find_free_short_addr(const bool is_discovered[ADDR_SHORT_MAX + 1]) const {
        for (short_addr_t i = 0; i <= ADDR_SHORT_MAX; i++) {
            if (!is_discovered[i] && !this->is_addr_reserved_yaml(i)) {
                return i;
            }
        }
        return 0xFF;
    }

    DaliMaster dali;

public: // DaliPort
    void resetBus() override;
    void sendForwardFrame(uint8_t address, uint8_t data) override;
    uint8_t receiveBackwardFrame(unsigned long timeout_ms = 100) override;
    DaliReply receiveReply(uint8_t& data, unsigned long timeout_ms = 100) override;

private:
    void discover_devices_();
    void adopt_device_(short_addr_t short_addr, uint32_t long_addr);
    void scan_devices_();
    void provision_devices_();
    void readback_dirty_();
    void notify_listeners_();
    DaliDeviceConfig effective_config_(short_addr_t addr) const;
    bool is_known_addr_(short_addr_t addr) const;

#ifdef USE_DALI_API_ACTIONS
    void on_api_up_(std::string target);
    void on_api_down_(std::string target);
    bool resolve_target_(const std::string &target, short_addr_t &out) const;
#endif

    void init_phy();
    void start_phy_timer();
    void stop_phy_timer();
    void create_light_component(short_addr_t short_addr, uint32_t long_addr);

    dali_phy::DaliPhy m_phy;
    bool m_last_tx_ok{false};
    void* m_timer{nullptr};

    esphome::GPIOPin* m_rxPin{nullptr};
    esphome::GPIOPin* m_txPin{nullptr};

    bool m_discovery = false;
#ifdef USE_DALI_DEBUG
    bool m_debug = false;
    DaliDebugHub m_debug_hub;
#endif
#ifdef USE_DALI_COMMISSIONING
    bool m_commissioning = false;
    DaliCommissioningHub m_commissioning_hub;
#endif
    DaliInitMode m_initialize_addresses = DaliInitMode::DiscoverOnly;
    uint32_t m_addresses[ADDR_SHORT_MAX+1] = {0};

    uint8_t m_discovery_devices_found{0};
    uint8_t m_discovery_lights_created{0};
    uint8_t m_discovery_assigned{0};
    uint32_t m_discovery_ms{0};
    const char* m_discovery_status{"not run"};

    // State model
    DaliDeviceState m_devices[ADDR_SHORT_MAX + 1];
    std::vector<DaliStateListener *> m_listeners;
    struct Target { uint32_t object_id_hash; short_addr_t addr; };
    std::vector<Target> m_targets;
    uint32_t m_readback_at{0};
    bool m_readback_pending{false};
    bool m_readback_changed{false};

    // Configuration
    DaliDeviceConfig m_default_config;
    DaliDeviceConfig m_group_config[ADDR_SHORT_MAX + 1];
    DaliDeviceConfig m_light_config[ADDR_SHORT_MAX + 1];
    uint16_t m_desired_groups[ADDR_SHORT_MAX + 1] = {0};
    bool m_manage_groups{false};

    // Lights created during discovery are not ESPHome components (the component list is
    // fixed at compile time): the bus runs their setup() and loop() itself.
    std::vector<esphome::light::LightState*> m_dynamic_lights;
};

}  // namespace dali
}  // namespace esphome
