#include "dali.h"
#include "port.h"


uint8_t DaliBusManager::autoAssignShortAddresses(uint8_t assign, bool reset) {
    if (reset) {
        DALI_LOGI("BEGIN AUTO ADDRESS ASSIGNMENT");
    } else {
        DALI_LOGI("BEGIN AUTO ADDRESS QUERY");
    }

    // Put matching devices into initialization mode
    initialize(assign);

    // If requested, randomize addresses before scanning
    if (reset) {
        DALI_LOGI("Randomizing addresses");
        randomize();
        delayMilliseconds(1000);
    }

    // Prepare for scanning without forcing a different initialize(assign) call
    this->_is_scanning = true;

    uint8_t count = 0;
    short_addr_t found_short;
    uint32_t found_long;

    while (count <= ADDR_SHORT_MAX && findNextAddress(found_short, found_long)) {
        DALI_LOGD("Found long address: 0x%.6" PRIx32, found_long);

        uint8_t program_short = (count << 1); // short address with command bit cleared
        uint8_t verify_short = 0xFF;

        if (reset) {
            // Program sequential short address (LSB is command bit, so keep it clear here)
            port.sendSpecialCommand(DaliSpecialCommand::PROGRAM_SHORT_ADDRESS, program_short | DALI_COMMAND);
            verify_short = program_short;
        } else {
            // Use any reported short address from device if available
            if (found_short != 0xFF) {
                verify_short = static_cast<uint8_t>(found_short << 1);
            } else {
                DALI_LOGW("Device 0x%.6" PRIx32 " has no short address", found_long);
                verify_short = 0xFF;
            }
        }

        // Verify short address if we have one to verify
        if (verify_short != 0xFF) {
            port.sendSpecialCommand(DaliSpecialCommand::VERIFY_SHORT_ADDRESS, verify_short | DALI_COMMAND);
            if (port.receiveBackwardFrame() == 0xFF) {
                DALI_LOGD("Short address verified: %.2x", verify_short);
            } else {
                DALI_LOGE("Short address verification failed for 0x%.6" PRIx32, found_long);
                delayMilliseconds(1000);
            }
        } else {
            DALI_LOGW("Skipping verification for 0x%.6" PRIx32 " (no short address)", found_long);
        }

        withdrawCurrentDevice();
        count++;
    }

    // End scanning and exit initialization mode
    this->_is_scanning = false;
    terminate();

    if (count == 0) {
        DALI_LOGE("No devices found");
    }

    return count;
}

void DaliBusManager::startAddressScan(bool initialise_all) {
    if (!this->_is_scanning) {
        this->_is_scanning = true;
        if (initialise_all) {
            // Put all devices on the bus into initialization mode, where they will accept special commands
            initialize(0);
            delayMilliseconds(100);
        }
    }
}

void DaliBusManager::randomize() {
    port.sendSpecialCommand(DaliSpecialCommand::RANDOMIZE, 0);
    port.sendSpecialCommand(DaliSpecialCommand::RANDOMIZE, 0);
    // Devices may take up to 100 ms to generate the address (IEC 62386-102).
    delayMilliseconds(150);
}

bool DaliBusManager::programShortAddress(uint8_t addr) {
    addr = ((addr & 0x3F) << 1) | DALI_COMMAND;
    // Storing the address in non-volatile memory can keep a device deaf for a while: a VERIFY
    // sent right away is lost, and programming again only restarts the write. Wait, and ask
    // several times before concluding that the address was not taken.
    static const uint16_t VERIFY_AFTER_MS[] = {30, 100, 300};
    for (uint8_t attempt = 0; attempt < 2; attempt++) {
        port.sendSpecialCommand(DaliSpecialCommand::PROGRAM_SHORT_ADDRESS, addr);
        for (uint16_t wait_ms : VERIFY_AFTER_MS) {
            delayMilliseconds(wait_ms);
            port.sendSpecialCommand(DaliSpecialCommand::VERIFY_SHORT_ADDRESS, addr);
            uint8_t data;
            if (port.receiveReply(data) != DaliReply::NONE) {
                return true;
            }
        }
    }
    return false;
}

bool DaliBusManager::searchLowestAddress(uint32_t& out_addr) {
    uint32_t addr = 0x000000; // Start with the lowest address

    for (uint32_t i = 0; i < 24; i++) {
        uint32_t bit = 1ul << (uint32_t)(23ul - i);

        // True if at least one actual address <= search address
        if (!compareSearchAddress(addr | bit)) {
            addr |= bit;
        }
    }

    if (addr == 0xFFFFFF || addr == 0x000000) {
        return false; // Inconsistent replies
    }

    // Final step in the search, set last bit if no longer matching
    if (!compareSearchAddress(addr)) {
        addr++;
        // Sanity check: Address should return true for comparison
        if (!compareSearchAddress(addr)) {
            return false;
        }
    }

    out_addr = addr;
    return true;
}

bool DaliBusManager::findNextAddress(short_addr_t& out_short_addr, uint32_t& out_long_addr) {
    this->_address_clash = false;
    this->_scan_failed = false;

    if (!this->_is_scanning) {
        DALI_LOGE("Scan not started!");
        return false;
    }

    // One lost or spurious reply sends the binary search to the wrong place. It is started
    // again a few times; past that the bus is not reliable enough to give out addresses.
    for (uint8_t attempt = 0; attempt < 4; attempt++) {
        // All 3 bytes: a device may have missed one of the previous search address.
        setSearchAddress(0xFFFFFF, true);
        if (!compare()) {
            return false; // No device left
        }

        uint32_t addr = 0;
        if (!searchLowestAddress(addr)) {
            DALI_LOGW("Inconsistent COMPARE replies, restarting search");
            delayMilliseconds(1); // Let other tasks run
            continue;
        }

        // The device at this address must now answer: its short address, or 0xFF (MASK) if it
        // has none (reply format 0AAAAAA1, IEC 62386-102). If nobody does, no device has this
        // address and the search was misled. If the reply stays garbled, several devices have it.
        // The value decides whether the device gets a new short address: it is read twice.
        setSearchAddress(addr, true);
        uint8_t raw = 0;
        bool answered = false;
        bool have_value = false;
        bool confirmed = false;
        for (uint8_t query = 0; query < 4 && !confirmed; query++) {
            port.sendSpecialCommand(DaliSpecialCommand::QUERY_SHORT_ADDRESS, 0);
            uint8_t data = 0;
            const DaliReply reply = port.receiveReply(data);
            if (reply == DaliReply::NONE) {
                continue;
            }
            answered = true;
            if (reply == DaliReply::VALID) {
                confirmed = have_value && data == raw;
                raw = data;
                have_value = true;
            }
        }
        if (!answered) {
            DALI_LOGW("No device answers at %.6" PRIx32 ", restarting search", addr);
            continue;
        }

        // NOTE: The caller is responsible for calling withdrawCurrentDevice() after any address programming,
        // per the DALI spec order: binary search → PROGRAM_SHORT_ADDRESS → WITHDRAW.
        _current_addr = addr;
        out_long_addr = addr;
        out_short_addr = 0xFF;

        if (!confirmed) {
            DALI_LOGW("Several devices share the random address %.6" PRIx32, addr);
            this->_address_clash = true;
        } else if (raw != 0xFF) {
            out_short_addr = static_cast<short_addr_t>(raw >> 1);
            if (out_short_addr > ADDR_SHORT_MAX) {
                DALI_LOGW("Invalid short address response 0x%.2x for %.6" PRIx32, raw, addr);
                out_short_addr = 0xFF;
            }
        }
        return true;
    }

    DALI_LOGE("Devices answer COMPARE but none could be isolated: replies from the bus are unreliable");
    this->_scan_failed = true;
    return false;
}


void DaliBusManager::endAddressScan() {
    if (this->_is_scanning) {
        this->_is_scanning = false;
        // Exit initialization mode
        // Devices will respond to regular commands again
        terminate();
    }
}

void DaliBusManager::withdrawCurrentDevice() {
    withdraw(_current_addr);
}

void DaliMaster::dumpStatusForDevice(uint8_t addr) {
    DALI_LOGI("");
    DALI_LOGI("Device[%u]", addr); // Serial.print("] : 0x"); Serial.println(m_addresses[addr], HEX);
    bool present = port.sendQueryCommand(addr, DaliCommand::QUERY_CONTROL_GEAR_PRESENT);
    DALI_LOGI("  Present:      %s", present ? "YES" : "NO");

    if (!present) {
        return;
    }

    DALI_LOGI("  Version:      %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_VERSION_NUMBER));
    //Serial.print("  Device Type:  "); Serial.println(port.sendQueryCommand(addr, CMD_QUERY_DEVICE_TYPE), HEX); FF -> ALL?

    uint8_t status = port.sendQueryCommand(addr, DaliCommand::QUERY_STATUS);
    DALI_LOGI("  Status:       %02X", status); //Serial.println(port.sendQueryCommand(addr, CMD_QUERY_STATUS), HEX);
        //if (status & STATUS_BALLAST_OK)             { Serial.println("    Ballast Not OK"); }
        if (status & STATUS_LAMP_FAILURE)           { DALI_LOGI("    Lamp Failure"); }
        if (status & STATUS_LAMP_ON)                { DALI_LOGI("    Lamp On"); } else { DALI_LOGI("    Lamp Off"); }
        if (status & STATUS_LIMIT_ERROR)            { DALI_LOGI("    Limit Error"); }
        if (status & STATUS_FADE_STATE)             { DALI_LOGI("    Fading"); }
        //if (status & STATUS_RESET_STATE)            { Serial.println("    Reset State"); }
        if (status & STATUS_MISSING_SHORT_ADDRESS)  { DALI_LOGI("    Missing Short Address"); }
        //if (status & STATUS_POWER_FAILURE)          { Serial.println("    Power Failure"); }

    DALI_LOGI("  Op Mode:      %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_OPERATING_MODE));

    DALI_LOGI("  Lamp Failure: %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_LAMP_FAILURE));
    DALI_LOGI("  Lamp Power:   %s", port.sendQueryCommand(addr, DaliCommand::QUERY_LAMP_POWER_ON) ? "ON" : "OFF");

    auto device_type = static_cast<DaliDeviceType>(port.sendQueryCommand(addr, DaliCommand::QUERY_LIGHT_SOURCE_TYPE));
    DALI_LOGI("  Light Type:   "); //Serial.println(port.sendQueryCommand(addr, CMD_QUERY_LIGHT_SOURCE_TYPE), HEX);
        switch (device_type) {
            case DaliDeviceType::FLUORESCENT: DALI_LOGI("Fluorescent"); break;
            case DaliDeviceType::EMERGENCY:    DALI_LOGI("Emergency"); break;
            case DaliDeviceType::HID:          DALI_LOGI("HID"); break;
            case DaliDeviceType::LV_HALOGEN:   DALI_LOGI("Halogen"); break;
            case DaliDeviceType::INCANDESCENT: DALI_LOGI("Incandescent"); break;
            case DaliDeviceType::DIGITAL:      DALI_LOGI("Digital"); break;
            case DaliDeviceType::LED:          DALI_LOGI("LED"); break;
            case DaliDeviceType::COLOR:        DALI_LOGI("Colour"); break;
            default: DALI_LOGI("%02X", static_cast<uint8_t>(device_type)); break;
        }

        if (device_type == DaliDeviceType::LED) {
            DALI_LOGI("    Extended Ver:   %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_EXTENDED_VERSION_NUMBER));
            DALI_LOGI("    Features:       %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_FEATURES));
            DALI_LOGI("    Dimming Curve:  %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_DIMMING_CURVE));
            DALI_LOGI("    Type:           %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_GEAR_TYPE));
            DALI_LOGI("    Failure:        %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_FAILURE_STATUS));
            DALI_LOGI("    Operating Mode: %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_OPERATING_MODE));
            DALI_LOGI("    Fast Fade Time: %02X", port.sendExtendedQuery(addr, DaliLedCommand::QUERY_FAST_FADE_TIME));

            uint8_t color_ver = port.sendExtendedQuery(addr, DaliColorCommand::QUERY_EXTENDED_VERSION_NUMBER);
            if (color_ver > 0) {
                DALI_LOGI("    -- Colour --");
                DALI_LOGI("    Extended Ver:   %02X", color_ver);
                uint8_t features = port.sendExtendedQuery(addr,DaliColorCommand::QUERY_COLOR_FEATURES);
                DALI_LOGI("    Features:       %02X", features);
                    if (features & COLOR_FEATURE_XY_CAPABLE) { DALI_LOGI("      XY Capable"); }
                    if (features & COLOR_FEATURE_TC_CAPABLE) { DALI_LOGI("      TC Capable"); }
                DALI_LOGI("    Status:         %02X", port.sendExtendedQuery(addr, DaliColorCommand::QUERY_COLOR_STATUS));

            }
        }

    DALI_LOGI("  Actual Level: %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_ACTUAL_LEVEL));
    DALI_LOGI("  Max Level:    %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_MAX_LEVEL));
    DALI_LOGI("  Min Level:    %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_MIN_LEVEL));
    DALI_LOGI("  Power On Lvl: %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_POWER_ON_LEVEL));

    DALI_LOGI("  Fade Time/Rate: %02X", port.sendQueryCommand(addr, DaliCommand::QUERY_FADE_TIME_FADE_RATE));
}
