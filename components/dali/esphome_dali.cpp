#include <esphome.h>
#include <esp_task_wdt.h>
#include <driver/gpio.h>
#include <cinttypes>
#include "esphome_dali.h"
#include "esphome_dali_light.h"
#include "port.h"
#include "esphome/core/version.h"

#if defined(USE_ESP32) && defined(ARDUINO)
#include <esp32-hal-timer.h>
#endif

static const bool DEBUG_LOG_RXTX = false;

using namespace esphome;
using namespace esphome::dali;

namespace {

class AppRegistrationAccessor : public esphome::Application {
public:
    using Application::register_component_;
};

class DynamicDaliLightState : public esphome::light::LightState {
public:
    using esphome::light::LightState::LightState;

    void configure_dynamic_entity(const char* name, const char* object_id, bool disabled_by_default) {
        uint32_t entity_fields = (static_cast<uint32_t>(disabled_by_default) << esphome::ENTITY_FIELD_DISABLED_BY_DEFAULT_SHIFT);
        this->configure_entity_(name, esphome::fnv1_hash_object_id(object_id, std::strlen(object_id)), entity_fields);
    }
};

gpio_num_t s_rx_gpio = GPIO_NUM_NC;
gpio_num_t s_tx_gpio = GPIO_NUM_NC;
dali_phy::DaliPhy* s_phy = nullptr;

gpio_num_t pin_to_gpio(esphome::GPIOPin* pin) {
    return static_cast<gpio_num_t>(static_cast<esphome::InternalGPIOPin*>(pin)->get_pin());
}

uint8_t IRAM_ATTR phy_bus_is_high() {
    return gpio_get_level(s_rx_gpio);
}

void IRAM_ATTR phy_bus_assert() {
    gpio_set_level(s_tx_gpio, 1);
}

void IRAM_ATTR phy_bus_release() {
    gpio_set_level(s_tx_gpio, 0);
}

#if defined(USE_ESP32) && defined(ARDUINO)
void ARDUINO_ISR_ATTR on_dali_timer() {
    if (s_phy != nullptr) {
        s_phy->timer();
    }
}
#endif

}  // namespace

void DaliBusComponent::init_phy() {
    s_rx_gpio = pin_to_gpio(this->m_rxPin);
    s_tx_gpio = pin_to_gpio(this->m_txPin);
    s_phy = &this->m_phy;

    this->m_txPin->pin_mode(gpio::Flags::FLAG_OUTPUT);
    this->m_rxPin->pin_mode(gpio::Flags::FLAG_INPUT);
    this->m_txPin->digital_write(false);

    // Inverted opto TX: assert = GPIO high, release = GPIO low (same as WS_DALI swapped begin()).
    this->m_phy.begin(phy_bus_is_high, phy_bus_assert, phy_bus_release);
}

void DaliBusComponent::start_phy_timer() {
#if defined(USE_ESP32) && defined(ARDUINO)
    auto* timer = timerBegin(9600000);
    timerAttachInterrupt(timer, &on_dali_timer);
    timerAlarm(timer, 1000, true, 0);
    this->m_timer = timer;
#else
    ESP_LOGE("dali", "Sampled DALI PHY requires ESP32 Arduino framework");
#endif
}

void DaliBusComponent::stop_phy_timer() {
#if defined(USE_ESP32) && defined(ARDUINO)
    if (this->m_timer != nullptr) {
        auto* timer = static_cast<hw_timer_t*>(this->m_timer);
        timerEnd(timer);
        this->m_timer = nullptr;
    }
#endif
    if (s_phy == &this->m_phy) {
        s_phy = nullptr;
    }
}

void DaliBusComponent::setup() {
    this->init_phy();
    this->start_phy_timer();
    DALI_LOGI("DALI bus ready (sampled PHY @ 9600 Hz)");

#ifdef USE_DALI_DEBUG
    if (this->m_debug) {
        this->m_debug_hub.setup(this);
        this->enable_loop();
    }
#endif
#ifdef USE_DALI_COMMISSIONING
    if (this->m_commissioning) {
        this->m_commissioning_hub.setup(this);
    }
#endif

    if (m_discovery) {
        this->discover_devices_();
    }

    // Build the state model from the bus, then make the ballasts match the YAML.
    // Nothing that changes a light level is sent here: HA starts as a mirror of the bus.
    this->scan_devices_();
    this->provision_devices_();

#ifdef USE_DALI_API_ACTIONS
    this->register_service(&DaliBusComponent::on_api_up_, "dali_up", {"target"});
    this->register_service(&DaliBusComponent::on_api_down_, "dali_down", {"target"});
#endif
}

void DaliBusComponent::discover_devices_() {
    if (dali.bus_manager.isControlGearPresent()) {
        DALI_LOGD("Detected control gear on bus");
    } else {
        DALI_LOGE("No DALI control gear detected on bus!");
        return;
    }

    // Short addresses that must not be handed out to another device
    bool in_use[ADDR_SHORT_MAX+1] = {false};

    if (this->m_initialize_addresses == DaliInitMode::InitializeUnassigned) {
        // The search returns devices in random order: without this, a new device could be
        // given the address of an existing one that has not been found yet.
        for (short_addr_t i = 0; i <= ADDR_SHORT_MAX; i++) {
            in_use[i] = dali.bus_manager.isControlGearPresent(i);
            esp_task_wdt_reset();
        }
    }

    if (this->m_initialize_addresses != DaliInitMode::DiscoverOnly) {
        if (this->m_initialize_addresses == DaliInitMode::InitializeAll) {
            DALI_LOGW("Reinitializing ALL DALI short addresses (factory-style reset)");
            dali.bus_manager.initialize(ASSIGN_ALL);
        }
        else if (this->m_initialize_addresses == DaliInitMode::InitializeUnassigned) {
            DALI_LOGI("Randomizing addresses for unassigned DALI devices");
            dali.bus_manager.initialize(ASSIGN_UNINITIALIZED);
        }

        dali.bus_manager.randomize();
        dali.bus_manager.terminate();
    }

    DALI_LOGI("Begin device discovery...");
    dali.bus_manager.startAddressScan();

    // COMPARE probe (devices must be in INITIALISE mode from startAddressScan)
    this->m_discovery_compare_ok = dali.bus_manager.compareSearchAddress(0xFFFFFF);

    bool duplicate_detected = false;
    bool is_discovered[ADDR_SHORT_MAX+1];
    for (int i = 0; i <= ADDR_SHORT_MAX; i++) {
        is_discovered[i] = false;
    }

    uint8_t count = 0;
    uint8_t clash_retries = 0;
    uint8_t withdraw_retries = 0;
    uint32_t last_long_addr = UINT32_MAX;
    short_addr_t short_addr = 0xFF;
    uint32_t long_addr = 0;
    while (dali.bus_manager.findNextAddress(short_addr, long_addr)) {
        delay(1);
        esp_task_wdt_reset();

        // The device just handled is still answering: WITHDRAW was lost or is not honoured.
        // Do not handle it again, it would be given a new short address each time, forever.
        if (long_addr == last_long_addr) {
            if (++withdraw_retries > 3) {
                DALI_LOGE("  Device %.6" PRIx32 " ignores WITHDRAW, stopping discovery", long_addr);
                break;
            }
            DALI_LOGW("  Device %.6" PRIx32 " still answering, sending WITHDRAW again", long_addr);
            dali.bus_manager.withdrawCurrentDevice();
            continue;
        }
        last_long_addr = long_addr;
        withdraw_retries = 0;

        if (count > ADDR_SHORT_MAX) {
            DALI_LOGE("  More than %d devices found, stopping discovery (noisy bus?)", ADDR_SHORT_MAX + 1);
            break;
        }

        if (dali.bus_manager.isAddressClash()) {
            // Programming now would give the same short address to all of them.
            if (m_initialize_addresses != DaliInitMode::DiscoverOnly && clash_retries < 5) {
                // Withdrawn devices stay withdrawn and short addresses are not affected.
                clash_retries++;
                DALI_LOGW("  Random address clash, randomizing again");
                dali.bus_manager.randomize();
                last_long_addr = UINT32_MAX;
            } else {
                DALI_LOGE("  Cannot tell apart the devices at %.6" PRIx32 ", skipping them", long_addr);
                dali.bus_manager.withdrawCurrentDevice();
            }
            continue;
        }

        count++;
        this->m_discovery_devices_found = count;

        // Factory-style reset: ignore previous short addresses and reassign
        // every device to the next free slot (0,1,2…, skipping YAML-reserved).
        if (m_initialize_addresses == DaliInitMode::InitializeAll) {
            short_addr_t new_addr = this->find_free_short_addr(in_use);
            if (new_addr > ADDR_SHORT_MAX) {
                DALI_LOGE("  No free short address available for %.6" PRIx32, long_addr);
                dali.bus_manager.withdrawCurrentDevice();
                continue;
            }
            if (short_addr <= ADDR_SHORT_MAX) {
                DALI_LOGI("  Reassigning %.6" PRIx32 ": %.2x -> %.2x", long_addr, short_addr, new_addr);
            } else {
                DALI_LOGI("  Assigning short address %.2x to %.6" PRIx32, new_addr, long_addr);
            }
            // Reserved even if verification fails: the device may have stored it anyway
            in_use[new_addr] = true;
            if (!dali.bus_manager.programShortAddress(new_addr)) {
                DALI_LOGE("  Could not program short address");
                dali.bus_manager.withdrawCurrentDevice();
                continue;
            }
            short_addr = new_addr;
            is_discovered[short_addr] = true;
            dali.bus_manager.withdrawCurrentDevice();
            DALI_LOGI("  Device %.6" PRIx32 " @ %.2x", long_addr, short_addr);
            if (!this->is_addr_reserved_yaml(short_addr) && m_addresses[short_addr] == 0) {
                this->register_discovered_addr(short_addr, long_addr);
                create_light_component(short_addr, long_addr);
                this->m_discovery_lights_created++;
            }
            continue;
        }

        if (short_addr <= ADDR_SHORT_MAX) {
            DALI_LOGI("  Device %.6" PRIx32 " @ %.2x", long_addr, short_addr);

            if (is_discovered[short_addr]) {
                if (m_initialize_addresses == DaliInitMode::DiscoverOnly) {
                    DALI_LOGW("  WARNING: Duplicate short address detected!");
                    duplicate_detected = true;
                }
                else {
                    short_addr = this->find_free_short_addr(in_use);
                    if (short_addr > ADDR_SHORT_MAX) {
                        DALI_LOGE("  No free short address available");
                        dali.bus_manager.withdrawCurrentDevice();
                        continue;
                    }
                    DALI_LOGD("  Duplicate short address detected, assigning a new address: %.2x", short_addr);

                    in_use[short_addr] = true;
                    if (!dali.bus_manager.programShortAddress(short_addr)) {
                        DALI_LOGE("  Could not program short address");
                        dali.bus_manager.withdrawCurrentDevice();
                        short_addr = 0xFF;
                        continue;
                    }
                    is_discovered[short_addr] = true;
                }
            }
            else {
                is_discovered[short_addr] = true;
                in_use[short_addr] = true;
            }

            dali.bus_manager.withdrawCurrentDevice();

            if (this->is_addr_reserved_yaml(short_addr)) {
                DALI_LOGD("  Ignoring, already defined in YAML");
            }
            else if (m_addresses[short_addr] != 0) {
                DALI_LOGD("  Ignoring, already discovered");
            }
            else {
                this->register_discovered_addr(short_addr, long_addr);
                create_light_component(short_addr, long_addr);
                this->m_discovery_lights_created++;
            }
        }
        else if (short_addr == 0xFF) {
            if (m_initialize_addresses == DaliInitMode::DiscoverOnly) {
                DALI_LOGI("  Device %.6" PRIx32 " @ --", long_addr);
                DALI_LOGW("  No short address assigned!");
                dali.bus_manager.withdrawCurrentDevice();
                continue;
            }
            else {
                short_addr = this->find_free_short_addr(in_use);
                if (short_addr > ADDR_SHORT_MAX) {
                    DALI_LOGE("  No free short address available for %.6" PRIx32, long_addr);
                    dali.bus_manager.withdrawCurrentDevice();
                    continue;
                }
                DALI_LOGI("  Assigning short address: %.2x", short_addr);

                in_use[short_addr] = true;
                if (!dali.bus_manager.programShortAddress(short_addr)) {
                    DALI_LOGE("  Could not program short address");
                    dali.bus_manager.withdrawCurrentDevice();
                    short_addr = 0xFF;
                    continue;
                }

                dali.bus_manager.withdrawCurrentDevice();

                is_discovered[short_addr] = true;
                DALI_LOGI("  Device %.6" PRIx32 " @ %.2x", long_addr, short_addr);
                if (!this->is_addr_reserved_yaml(short_addr) && m_addresses[short_addr] == 0) {
                    this->register_discovered_addr(short_addr, long_addr);
                    create_light_component(short_addr, long_addr);
                    this->m_discovery_lights_created++;
                }
            }
        }
        else {
            DALI_LOGW("  Device %.6" PRIx32 ": unexpected short address 0x%.2x", long_addr, short_addr);
            dali.bus_manager.withdrawCurrentDevice();
        }
    }

    DALI_LOGD("No more devices found!");
    dali.bus_manager.endAddressScan();

    if (duplicate_detected) {
        DALI_LOGW("Duplicate short addresses detected on the bus!");
        DALI_LOGW("  Devices may report inconsistent capabilities.");
        DALI_LOGW("  You should fix your address assignments.");
    }
}

void DaliBusComponent::on_shutdown() {
    this->stop_phy_timer();
}

void DaliBusComponent::create_light_component(short_addr_t short_addr, uint32_t long_addr) {
#ifdef USE_LIGHT
    DaliLight* dali_light = new DaliLight { this };
    dali_light->set_address(short_addr, false);

    const int MAX_STR_LEN = 32;
    char* name = new char[MAX_STR_LEN];
    char* id = new char[MAX_STR_LEN];
    snprintf(name, MAX_STR_LEN, "DALI %u", static_cast<unsigned>(short_addr));
    snprintf(id, MAX_STR_LEN, "dali_%u", static_cast<unsigned>(short_addr));

    auto* light_state = new DynamicDaliLightState { dali_light };
    light_state->configure_dynamic_entity(name, id, false);

    const size_t lights_before = App.get_lights().size();
    App.register_light(light_state);
    if (App.get_lights().size() == lights_before) {
        DALI_LOGE("Failed to register light '%s': entity slot limit reached (recompile with higher max_discovered_lights)", name);
        delete light_state;
        delete[] name;
        delete[] id;
        delete dali_light;
        return;
    }

    static_cast<AppRegistrationAccessor&>(App).register_component_(light_state);

    // The bus is the source of truth: nothing to restore from flash.
    // Since ESPHome 2026.10 (restore_state), that is the default of LightState.
#if ESPHOME_VERSION_CODE < VERSION_CODE(2026, 10, 0)
    light_state->set_restore_mode(light::LIGHT_ALWAYS_OFF);
#endif

    // setup_state() runs when the LightState component starts (API/MQTT ready).
    // Do not call it here — 18 immediate bus queries during bus setup can block
    // entity registration and trip the watchdog.

    if (m_dynamic_lights.empty()) {
        this->enable_loop();
    }
    m_dynamic_lights.push_back(light_state);

    DALI_LOGI("Created light '%s' (%s) @ short %.2x", name, id, short_addr);
#else
    DALI_LOGE("Not compiled with light component. Add `light:` to YAML.");
#endif
}

void DaliBusComponent::loop() {
#ifdef USE_DALI_DEBUG
    if (this->m_debug) {
        this->m_debug_hub.loop();
    }
#endif
    for (auto* light : m_dynamic_lights) {
        light->loop();
    }
    if (m_readback_pending && static_cast<int32_t>(millis() - m_readback_at) >= 0) {
        this->readback_dirty_();
    }
}

void DaliBusComponent::dump_config() {
    static const char *const TAG = "dali";
    ESP_LOGCONFIG(TAG, "DALI Bus:");
    LOG_PIN("  TX Pin: ", m_txPin);
    LOG_PIN("  RX Pin: ", m_rxPin);
    ESP_LOGCONFIG(TAG, "  PHY: sampled (9600 Hz), driver v2");
    ESP_LOGCONFIG(TAG, "  Discovery: %s", m_discovery ? "enabled" : "disabled");
    if (m_discovery) {
        const char *init_mode = "discover only";
        if (m_initialize_addresses == DaliInitMode::InitializeAll) {
            init_mode = "initialize all";
        } else if (m_initialize_addresses == DaliInitMode::InitializeUnassigned) {
            init_mode = "initialize unassigned";
        }
        ESP_LOGCONFIG(TAG, "  Initialize addresses: %s", init_mode);
        ESP_LOGCONFIG(TAG, "  COMPARE probe: %s", m_discovery_compare_ok ? "ok" : "failed");
        ESP_LOGCONFIG(TAG, "  Devices found: %u", m_discovery_devices_found);
        ESP_LOGCONFIG(TAG, "  Lights created: %u", m_discovery_lights_created);
    }
    ESP_LOGCONFIG(TAG, "  Control Gear: %s", dali.bus_manager.isControlGearPresent() ? "present" : "not present");
    if (m_manage_groups) {
        ESP_LOGCONFIG(TAG, "  Groups (YAML authoritative):");
        for (uint8_t g = 0; g < 16; g++) {
            char members[64 * 3 + 1];
            size_t len = 0;
            members[0] = '\0';
            for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
                if ((m_desired_groups[a] >> g) & 1) {
                    len += snprintf(members + len, sizeof(members) - len, "%s%u", len ? "," : "", a);
                }
            }
            if (len > 0) {
                ESP_LOGCONFIG(TAG, "    %u: %s", g, members);
            }
        }
    }
#ifdef USE_DALI_API_ACTIONS
    ESP_LOGCONFIG(TAG, "  HA actions: dali_up, dali_down (%u targets)", static_cast<unsigned>(m_targets.size()));
#endif
#ifdef USE_DALI_DEBUG
    ESP_LOGCONFIG(TAG, "  Debug: %s", m_debug ? "enabled" : "disabled");
#else
    ESP_LOGCONFIG(TAG, "  Debug: disabled (not compiled)");
#endif
#ifdef USE_DALI_COMMISSIONING
    ESP_LOGCONFIG(TAG, "  Commissioning: %s", m_commissioning ? "enabled" : "disabled");
#else
    ESP_LOGCONFIG(TAG, "  Commissioning: disabled (not compiled)");
#endif
    bool any = false;
    for (int i = 0; i <= ADDR_SHORT_MAX; i++) {
        if (m_addresses[i] == 0xFFFFFF) {
            if (!any) {
                ESP_LOGCONFIG(TAG, "  Addresses (YAML):");
                any = true;
            }
            ESP_LOGCONFIG(TAG, "    %.2u = yaml", i);
        } else if (m_addresses[i] > 0) {
            if (!any) {
                ESP_LOGCONFIG(TAG, "  Addresses:");
                any = true;
            }
            ESP_LOGCONFIG(TAG, "    %.2u = %.6" PRIx32, i, m_addresses[i]);
        }
    }
}

void DaliBusComponent::resetBus() {
    DALI_LOGD("Resetting bus");
    this->m_txPin->digital_write(true);
    delay(1000);
    this->m_txPin->digital_write(false);
    this->m_phy.begin(phy_bus_is_high, phy_bus_assert, phy_bus_release);
}

void DaliBusComponent::sendForwardFrame(uint8_t address, uint8_t data) {
    if (DEBUG_LOG_RXTX) {
        DALI_LOGD("TX: %02x %02x", address, data);
    }

    // Bus sequences (address search, provisioning) block for much longer than the 5 s task
    // watchdog. One frame is bounded to 500 ms, so feeding here covers them all; the
    // sequences themselves must be bounded, as the watchdog will not break them.
    esp_task_wdt_reset();

    uint8_t frame[2] = { address, data };
    uint8_t result = this->m_phy.tx_wait(frame, 16, 500);
    this->m_last_tx_ok = (result == DALI_PHY_OK);
#ifdef USE_DALI_DEBUG
    if (this->m_debug) {
        this->m_debug_hub.on_tx(address, data, result);
    }
#endif
}

uint8_t DaliBusComponent::receiveBackwardFrame(unsigned long timeout_ms) {
    uint8_t data = 0;
    return (this->receiveReply(data, timeout_ms) == DaliReply::VALID) ? data : 0;
}

DaliReply DaliBusComponent::receiveReply(uint8_t& data, unsigned long timeout_ms) {
    data = 0;
    // Nothing was sent (bus held low or unpowered): whatever is on the bus is not a reply.
    if (!this->m_last_tx_ok)
        return DaliReply::NONE;
    uint8_t result = this->m_phy.receive_backward_ex(&data, timeout_ms);

    if (DEBUG_LOG_RXTX) {
        DALI_LOGD("RX: %02x (result=%u)", data, result);
    }
#ifdef USE_DALI_DEBUG
    if (this->m_debug) {
        this->m_debug_hub.on_rx(data, result);
    }
#endif

    if (result == DALI_PHY_OK)
        return DaliReply::VALID;
    return (result == DALI_PHY_RESULT_NO_REPLY) ? DaliReply::NONE : DaliReply::GARBLED;
}

#ifdef USE_DALI_DEBUG
void DaliBusComponent::run_debug_action(DaliDebugAction action) {
    if (this->m_debug) {
        this->m_debug_hub.run_action(action);
    }
}

void DaliBusComponent::set_debug_target_addr(short_addr_t addr) {
    this->m_debug_hub.set_target_addr(addr);
}

bool DaliBusComponent::debug_rx_is_high() const {
    if (this->m_rxPin == nullptr)
        return false;
    return this->m_rxPin->digital_read();
}

uint8_t DaliBusComponent::send_query_debug(short_addr_t addr, DaliCommand command, uint8_t *out_data) {
    return this->query_raw(addr, static_cast<uint8_t>(command), out_data);
}
#endif

#ifdef USE_DALI_COMMISSIONING
void DaliBusComponent::run_commissioning_action(DaliCommissioningAction action) {
    if (this->m_commissioning) {
        this->m_commissioning_hub.run_action(action);
    }
}

void DaliBusComponent::set_commissioning_target_addr(short_addr_t addr) {
    this->m_commissioning_hub.set_target_addr(addr);
}

void DaliBusComponent::set_commissioning_group(uint8_t group) {
    this->m_commissioning_hub.set_group(group);
}

void DaliBusComponent::set_commissioning_scene(uint8_t scene) {
    this->m_commissioning_hub.set_scene(scene);
}

void DaliBusComponent::set_commissioning_fade_time(uint8_t fade_time) {
    this->m_commissioning_hub.set_fade_time(fade_time);
}

void DaliBusComponent::set_commissioning_fade_rate(uint8_t fade_rate) {
    this->m_commissioning_hub.set_fade_rate(fade_rate);
}

uint8_t DaliBusComponent::send_query_commissioning(short_addr_t addr, DaliCommand command, uint8_t *out_data) {
    return this->query_raw(addr, static_cast<uint8_t>(command), out_data);
}
#endif

// ============================================================================
// Raw queries
// ============================================================================

uint8_t DaliBusComponent::query_raw(short_addr_t addr, uint8_t command, uint8_t *out) {
    this->sendForwardFrame((addr << 1) | DALI_COMMAND, command);
    uint8_t data = 0;
    uint8_t result = this->m_phy.receive_backward_ex(&data, 100);
#ifdef USE_DALI_DEBUG
    if (this->m_debug) {
        this->m_debug_hub.on_rx(data, result);
    }
#endif
    if (out != nullptr)
        *out = data;
    return result;
}

uint8_t DaliBusComponent::query_extended_raw(short_addr_t addr, DaliDeviceType type, uint8_t command, uint8_t *out) {
    this->sendSpecialCommand(DaliSpecialCommand::ENABLE_DEVICE_TYPE, static_cast<uint8_t>(type));
    return this->query_raw(addr, command, out);
}

// ============================================================================
// Boot: build the model, then make the ballasts match the YAML
// ============================================================================

bool DaliBusComponent::is_known_addr_(short_addr_t addr) const {
    return m_addresses[addr] != 0 || m_desired_groups[addr] != 0;
}

void DaliBusComponent::scan_devices_() {
    uint8_t found = 0;
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        if (!this->is_known_addr_(a))
            continue;
        esp_task_wdt_reset();

        auto &dev = m_devices[a];
        uint8_t v = 0;
        dev.present = this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_CONTROL_GEAR_PRESENT), &v) == DALI_PHY_OK;
        if (!dev.present) {
            DALI_LOGW("Device @%u does not answer, not tracked", a);
            continue;
        }
        found++;

        if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_MIN_LEVEL), &v) == DALI_PHY_OK && v >= 1 && v <= 254)
            dev.min_level = v;
        if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_MAX_LEVEL), &v) == DALI_PHY_OK && v >= 1 && v <= 254)
            dev.max_level = v;
        if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_ACTUAL_LEVEL), &v) == DALI_PHY_OK && v != 0xFF) {
            dev.level = v;
        } else {
            dev.dirty = true;
            m_readback_pending = true;
            m_readback_at = millis() + 1000;
        }
        uint8_t lo = 0, hi = 0;
        if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_GROUPS_0_7), &lo) == DALI_PHY_OK &&
            this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_GROUPS_8_15), &hi) == DALI_PHY_OK) {
            dev.groups = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
        }

        DALI_LOGD("  @%02u level=%u min=%u max=%u groups=0x%04x", a, dev.level, dev.min_level, dev.max_level, dev.groups);
    }
    DALI_LOGI("State model: %u device(s) tracked", found);
}

DaliDeviceConfig DaliBusComponent::effective_config_(short_addr_t addr) const {
    return m_default_config.overlaid_by(m_group_config[addr]).overlaid_by(m_light_config[addr]);
}

void DaliBusComponent::provision_devices_() {
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        auto &dev = m_devices[a];
        if (!dev.present) {
            if (m_desired_groups[a] != 0)
                DALI_LOGW("Group member @%u not found on the bus", a);
            continue;
        }
        esp_task_wdt_reset();

        // Group membership: YAML is authoritative once any group is declared.
        if (m_manage_groups && dev.groups != m_desired_groups[a]) {
            const uint16_t want = m_desired_groups[a];
            DALI_LOGI("@%u groups 0x%04x -> 0x%04x", a, dev.groups, want);
            for (uint8_t g = 0; g < 16; g++) {
                const uint16_t bit = 1u << g;
                if ((want & bit) && !(dev.groups & bit)) {
                    dali.scene.addToGroup(a, g);
                } else if (!(want & bit) && (dev.groups & bit)) {
                    dali.scene.removeFromGroup(a, g);
                }
            }
            uint8_t lo = 0, hi = 0;
            if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_GROUPS_0_7), &lo) == DALI_PHY_OK &&
                this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_GROUPS_8_15), &hi) == DALI_PHY_OK) {
                dev.groups = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
                if (dev.groups != want)
                    DALI_LOGW("@%u group programming failed (now 0x%04x)", a, dev.groups);
            } else {
                dev.groups = want;
            }
        }

        // Fade time / rate / dimming curve: written only when they differ (EEPROM wear).
        const DaliDeviceConfig cfg = this->effective_config_(a);
        if (cfg.fade_time != DALI_CONFIG_UNSET || cfg.fade_rate != DALI_CONFIG_UNSET) {
            uint8_t packed = 0;
            if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_FADE_TIME_FADE_RATE), &packed) == DALI_PHY_OK) {
                const uint8_t cur_time = packed >> 4;
                const uint8_t cur_rate = packed & 0x0F;
                if (cfg.fade_time != DALI_CONFIG_UNSET && cfg.fade_time != cur_time) {
                    DALI_LOGI("@%u fade time %u -> %u", a, cur_time, cfg.fade_time);
                    dali.lamp.setFadeTime(a, cfg.fade_time);
                }
                if (cfg.fade_rate != DALI_CONFIG_UNSET && cfg.fade_rate != cur_rate) {
                    DALI_LOGI("@%u fade rate %u -> %u", a, cur_rate, cfg.fade_rate);
                    dali.lamp.setFadeRate(a, cfg.fade_rate);
                }
            } else {
                DALI_LOGW("@%u no reply to QUERY FADE TIME/RATE", a);
            }
        }
        if (cfg.dimming_curve != DALI_CONFIG_UNSET) {
            uint8_t cur = 0;
            if (this->query_extended_raw(a, DaliDeviceType::LED, static_cast<uint8_t>(DaliLedCommand::QUERY_DIMMING_CURVE), &cur) == DALI_PHY_OK) {
                if (cur != cfg.dimming_curve) {
                    DALI_LOGI("@%u dimming curve %u -> %u", a, cur, cfg.dimming_curve);
                    dali.led.setDimmingCurve(a, static_cast<DaliLedDimmingCurve>(cfg.dimming_curve));
                }
            } else {
                DALI_LOGD("@%u is not DT6 LED gear, dimming curve ignored", a);
            }
        }
    }
}

void DaliBusComponent::set_group_member_config(short_addr_t addr, uint8_t fade_time, uint8_t fade_rate, uint8_t dimming_curve) {
    if (addr <= ADDR_SHORT_MAX)
        m_group_config[addr] = m_group_config[addr].overlaid_by({fade_time, fade_rate, dimming_curve});
}

void DaliBusComponent::set_light_config(short_addr_t addr, uint8_t fade_time, uint8_t fade_rate, uint8_t dimming_curve) {
    if (addr <= ADDR_SHORT_MAX)
        m_light_config[addr] = m_light_config[addr].overlaid_by({fade_time, fade_rate, dimming_curve});
}

void DaliBusComponent::add_group_member(uint8_t group, short_addr_t addr) {
    if (addr <= ADDR_SHORT_MAX && group < 16)
        m_desired_groups[addr] |= static_cast<uint16_t>(1u << group);
}

// ============================================================================
// Runtime: every level change goes through the model
// ============================================================================

void DaliBusComponent::register_target(light::LightState *state, short_addr_t addr) {
    m_targets.push_back({state->get_object_id_hash(), addr});
}

void DaliBusComponent::notify_listeners_() {
    for (auto *listener : m_listeners) {
        listener->on_dali_state_changed();
    }
}

optional<uint8_t> DaliBusComponent::aggregate_level(short_addr_t target) const {
    uint8_t tracked = 0, on = 0;
    uint32_t sum = 0;
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        const auto &dev = m_devices[a];
        if (!dev.present || !dali_addr_targets(target, a, dev.groups))
            continue;
        tracked++;
        if (dev.level > 0) {
            on++;
            sum += dev.level;
        }
    }
    if (tracked == 0)
        return {};
    if (on == 0)
        return 0;
    return static_cast<uint8_t>((sum + on / 2) / on);
}

void DaliBusComponent::apply_level(short_addr_t target, uint8_t level, bool force) {
    bool any_tracked = false;
    bool changes = force;
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        const auto &dev = m_devices[a];
        if (!dev.present || !dali_addr_targets(target, a, dev.groups))
            continue;
        any_tracked = true;
        if (dev.dirty || dev.level != dev.clamp(level))
            changes = true;
    }
    if (any_tracked && !changes) {
        ESP_LOGV("dali", "DAPC %02x=%u skipped (already applied)", target, level);
        return;
    }

    dali.lamp.setBrightness(target, level);

    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        auto &dev = m_devices[a];
        if (!dev.present || !dali_addr_targets(target, a, dev.groups))
            continue;
        dev.level = dev.clamp(level);
        dev.dirty = false;
    }
    this->notify_listeners_();
}

static constexpr uint32_t STEP_SETTLE_MS = 400;  // UP/DOWN fade for 200 ms

void DaliBusComponent::step(short_addr_t target, DaliStepDirection direction) {
    bool any_off = false;
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        const auto &dev = m_devices[a];
        if (dev.present && dali_addr_targets(target, a, dev.groups) && dev.level == 0)
            any_off = true;
    }

    // UP does not switch a lamp on: start from off with ON AND STEP UP (-> min level).
    DaliCommand cmd = DaliCommand::DOWN;
    if (direction == DaliStepDirection::UP)
        cmd = any_off ? DaliCommand::ON_AND_STEP_UP : DaliCommand::UP;

    // Single frame: UP/DOWN/STEP are not send-twice commands.
    this->sendForwardFrame((target << 1) | DALI_COMMAND, static_cast<uint8_t>(cmd));

    if (cmd == DaliCommand::ON_AND_STEP_UP) {
        // Deterministic: model it so the next call is a real UP and HA shows "on" at once.
        for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
            auto &dev = m_devices[a];
            if (!dev.present || !dali_addr_targets(target, a, dev.groups))
                continue;
            dev.level = (dev.level == 0) ? dev.min_level : dev.clamp(dev.level < 254 ? dev.level + 1 : 254);
        }
        this->notify_listeners_();
        return;
    }
    this->request_readback(target, STEP_SETTLE_MS);
}

void DaliBusComponent::request_readback(short_addr_t target, uint32_t delay_ms) {
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        auto &dev = m_devices[a];
        // DOWN never switches off and UP never switches on: off devices stay off.
        if (dev.present && dali_addr_targets(target, a, dev.groups) && dev.level != 0)
            dev.dirty = true;
    }
    // Debounce: a burst of steps postpones the read back until the last one settled.
    m_readback_at = millis() + delay_ms;
    m_readback_pending = true;
}

void DaliBusComponent::readback_dirty_() {
    // One query per loop() so a large group never blocks the main loop.
    for (short_addr_t a = 0; a <= ADDR_SHORT_MAX; a++) {
        auto &dev = m_devices[a];
        if (!dev.present || !dev.dirty)
            continue;
        uint8_t v = 0;
        if (this->query_raw(a, static_cast<uint8_t>(DaliCommand::QUERY_ACTUAL_LEVEL), &v) == DALI_PHY_OK && v != 0xFF) {
            if (dev.level != v)
                m_readback_changed = true;
            dev.level = v;
        }
        dev.dirty = false;
        return;
    }
    m_readback_pending = false;
    if (m_readback_changed) {
        m_readback_changed = false;
        this->notify_listeners_();
    }
}

void DaliBusComponent::on_groups_changed(short_addr_t addr, uint16_t groups) {
    if (addr > ADDR_SHORT_MAX)
        return;
    m_devices[addr].groups = groups;
    this->notify_listeners_();
}

// ============================================================================
// Home Assistant actions
// ============================================================================

#ifdef USE_DALI_API_ACTIONS
bool DaliBusComponent::resolve_target_(const std::string &target, short_addr_t &out) const {
    // Same hash as the entity object_id: accepts "salon", "Salon" or "dali_4".
    const uint32_t hash = esphome::fnv1_hash_object_id(target.c_str(), target.size());
    for (const auto &t : m_targets) {
        if (t.object_id_hash == hash) {
            out = t.addr;
            return true;
        }
    }
    DALI_LOGW("Unknown DALI target '%s'", target.c_str());
    return false;
}

void DaliBusComponent::on_api_up_(std::string target) {
    short_addr_t addr;
    if (this->resolve_target_(target, addr))
        this->step(addr, DaliStepDirection::UP);
}

void DaliBusComponent::on_api_down_(std::string target) {
    short_addr_t addr;
    if (this->resolve_target_(target, addr))
        this->step(addr, DaliStepDirection::DOWN);
}
#endif
