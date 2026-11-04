
#include <esphome.h>
#include "esphome_dali_output.h"

using namespace esphome;
using namespace dali;

static const char *const TAG = "dali.output";

void DaliOutput::setup() {

}

void DaliOutput::loop() {

}

void DaliOutput::write_state(float state) {
    if (bus == nullptr) {
        return;
    }

    // Convert the state to uint8 brightness
    uint8_t level = static_cast<uint8_t>(state * 255.0f);
    if (level > 254) {
        level = 254;
    }
    if (level < 0) {
        level = 0;
    }

    // Broadcast through the state model so every mirrored entity follows
    bus->apply_level(ADDR_BROADCAST, level);
}
