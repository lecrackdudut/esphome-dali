#include <esphome.h>
#include <esp_task_wdt.h>
#include "esphome_dali_light.h"
#include "esphome/core/log.h"

using namespace esphome;
using namespace dali;

using namespace esphome::light;

static const char *const TAG = "dali.light";

void dali::DaliLight::setup_state(light::LightState *state) {
    this->state_ = state;
    bus->add_listener(this);
    bus->register_target(state, this->address_);

    if (!this->is_device_()) {
        // Group / broadcast: the state is the aggregate of the tracked members.
        return;
    }
    if (!bus->device(this->address_).present) {
        ESP_LOGW(TAG, "DALI device at addr %.2x not found!", this->address_);
        return;
    }

    esp_task_wdt_reset();

    // Level, min/max and groups were read by the bus into its model.
    // Colour temperature is not part of the model: query it here.
    //
    // NOTE: Some DALI controllers report their device type is LED(6) even though they do also support color temperature,
    // so let's explicitly check if they respond to this:
    this->tc_supported_ = bus->dali.color.isTcCapable(this->address_);
    if (!this->tc_supported_) {
        ESP_LOGD(TAG, "DALI[%.2x] Does not support color temperature", this->address_);
        return;
    }
    ESP_LOGD(TAG, "DALI[%.2x] Supports color temperature", this->address_);

    uint16_t coolest = bus->dali.color.queryParameter(this->address_, DaliColorParam::ColourTemperatureTcCoolest);
    uint16_t warmest = bus->dali.color.queryParameter(this->address_, DaliColorParam::ColourTemperatureTcWarmest);
    ESP_LOGD(TAG, "Tc(cool)=%d, Tc(warm)=%d", coolest, warmest);
    if (coolest > COLOR_MIREK_WARMEST || warmest > COLOR_MIREK_WARMEST) {
        ESP_LOGW(TAG, "Tc min/max is out of range!");
    } else {
        // Map the UI range (cold/warm_white_color_temperature) onto the range reported by the
        // dimmer; the reported warmest is not trusted as it depends on the attached LED strip.
        this->dali_tc_coolest_ = static_cast<float>(coolest);
    }

    uint16_t current_temperature = bus->dali.color.getColorTemperature(this->address_);
    if (current_temperature != 0) {
        this->initial_color_temp_ =
            (current_temperature - this->dali_tc_coolest_) / (this->dali_tc_warmest_ - this->dali_tc_coolest_);
        this->last_temperature_ = current_temperature;
    }
}

light::LightTraits dali::DaliLight::get_traits() {
    light::LightTraits traits;

    // NOTE: This is called repeatedly, do not perform any bus queries here...

    // Force a color mode irrespective of what the device itself says it supports
    // eg. you can convert a CT capable device to a plain brighness device,
    // or force colour temperature support and hope the device recognizes the command...
    if (this->color_mode_.has_value()) {
        switch (this->color_mode_.value()) {
            case DaliColorMode::COLOR_TEMPERATURE:
                this->tc_supported_ = true;
                traits.set_supported_color_modes({light::ColorMode::COLOR_TEMPERATURE});
                traits.set_min_mireds(this->cold_white_temperature_);
                traits.set_max_mireds(this->warm_white_temperature_);
                break;
            case DaliColorMode::ON_OFF:
                this->tc_supported_ = false;
                traits.set_supported_color_modes({light::ColorMode::ON_OFF});
                break;
            case DaliColorMode::BRIGHTNESS:
            default:
                this->tc_supported_ = false;
                traits.set_supported_color_modes({light::ColorMode::BRIGHTNESS});
                break;
        }
    } else if (this->tc_supported_) {
        // Device reports color temperature support
        traits.set_supported_color_modes({light::ColorMode::COLOR_TEMPERATURE});
        traits.set_min_mireds(this->cold_white_temperature_);
        traits.set_max_mireds(this->warm_white_temperature_);
    } else {
        traits.set_supported_color_modes({light::ColorMode::BRIGHTNESS});
    }

    return traits;
}

/// ON_OFF entities only know on/off: compare and send them as off / max.
static uint8_t normalise_level(light::LightState *state, uint8_t level) {
    if (state->get_traits().supports_color_capability(light::ColorCapability::BRIGHTNESS))
        return level;
    return level > 0 ? 254 : 0;
}

uint8_t dali::DaliLight::displayed_level_() const {
    const auto &v = this->state_->remote_values;
    if (!v.is_on())
        return 0;
    return normalise_level(this->state_, dali_brightness_to_level(v.get_brightness()));
}

void dali::DaliLight::sync_from_model_(bool force) {
    if (this->state_ == nullptr)
        return;  // setup_state() has not run yet
    optional<uint8_t> model = bus->aggregate_level(this->address_);
    if (!model.has_value())
        return;
    const uint8_t level = normalise_level(this->state_, *model);
    if (!force && this->displayed_level_() == level)
        return;

    ESP_LOGV(TAG, "DALI[%.2x] mirror bus level %u", this->address_, level);
    this->echo_ = level;
    auto call = this->state_->make_call();
    call.set_state(level > 0);
    if (level > 0)
        call.set_brightness_if_supported(dali_level_to_brightness(level));
    if (force && this->initial_color_temp_.has_value()) {
        const float mired = this->cold_white_temperature_ +
                            *this->initial_color_temp_ * (this->warm_white_temperature_ - this->cold_white_temperature_);
        call.set_color_temperature_if_supported(mired);
    }
    call.set_transition_length_if_supported(0);
    call.perform();
}

void dali::DaliLight::on_dali_state_changed() {
    // Before the first write, the boot sync takes care of it.
    if (!this->booted_)
        return;
    // A command of our own is in flight: the entity shows a target that has not
    // (fully) reached the output yet, either a LightCall waiting for the next
    // LightState::loop() (e.g. an HA group switching on its lights one by one)
    // or a running transition. Re-publishing the model now would overwrite that
    // command. Its write_state() will update the model; nothing to do here.
    if (this->displayed_level_() != this->written_)
        return;
    this->sync_from_model_(false);
}

void dali::DaliLight::write_state(light::LightState *state) {
    float brightness = 0.0f;
    state->current_values_as_brightness(&brightness);
    const uint8_t level = normalise_level(state, brightness > 0.0f ? dali_brightness_to_level(brightness) : 0);

    if (!this->booted_) {
        // First write comes from the restored state: never send it, mirror the bus instead.
        this->booted_ = true;
        this->echo_.reset();
        this->sync_from_model_(true);
        return;
    }

    this->written_ = level;

    if (this->echo_.has_value()) {
        const bool ours = (*this->echo_ == level);
        this->echo_.reset();
        if (ours) {
            // The model may have moved again while this echo was pending
            // (notifications are ignored meanwhile): catch up.
            this->sync_from_model_(false);
            return;
        }
    }

    bool force = false;
    if (level > 0 && this->tc_supported_) {
        float color_temperature, white_brightness;
        state->current_values_as_ct(&color_temperature, &white_brightness);

        // Map temperature 0..1 to reported TC coolest/warmest mireds
        // NOTE: Not using the configuration warm/cool colours - these may not match the reported range of the DALI device.
        const float mired = (color_temperature * (this->dali_tc_warmest_ - this->dali_tc_coolest_)) + this->dali_tc_coolest_;
        const uint16_t dali_color_temperature = static_cast<uint16_t>(mired);

        // Only update if temperature has changed, to allow faster brightness changes
        if (dali_color_temperature != this->last_temperature_) {
            this->last_temperature_ = dali_color_temperature;
            ESP_LOGD(TAG, "DALI[%.2x] Tc=%d", this->address_, dali_color_temperature);

            // IMPORTANT: Do not set start_fade (activate): the DAPC below activates it.
            // A colour-only change must therefore force the DAPC even if the level is unchanged.
            bus->dali.color.setColorTemperature(this->address_, dali_color_temperature, false);
            force = true;
        }
    }

    ESP_LOGD(TAG, "DALI[%.2x] level %u", this->address_, level);
    bus->apply_level(this->address_, level, force);
}
