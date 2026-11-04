import math
from typing import OrderedDict

from esphome import pins
from esphome.components import light as light_  # alias: the dali.light submodule shadows "light"
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    CONF_OUTPUT_ID,
    CONF_RX_PIN,
    CONF_TX_PIN,
    CONF_DISCOVERY,
    CONF_GROUP,
    CONF_COLOR_MODE,
)
from esphome.core import CORE
import esphome.final_validate as fv

import esphome.codegen as cg
import esphome.config_validation as cv

AUTO_LOAD = [
    "light",
    "output",
    "button",
    "sensor",
    "text_sensor",
    "binary_sensor",
    "number",
]

CONF_DALI_BUS = 'dali_bus'
CONF_INITIALIZE_ADDRESSES = 'initialize_addresses'
CONF_MAX_DISCOVERED_LIGHTS = 'max_discovered_lights'
CONF_DEBUG = 'debug'
CONF_COMMISSIONING = 'commissioning'
CONF_GROUPS = 'groups'
CONF_MEMBERS = 'members'
CONF_FADE_TIME = 'fade_time'
CONF_FADE_RATE = 'fade_rate'
CONF_DIMMING_CURVE = 'dimming_curve'
CONF_API_ACTIONS = 'api_actions'

# Must match DALI_CONFIG_UNSET in dali_state.h
DALI_CONFIG_UNSET = 0xFF

# DALI short addresses are 0..63; discovery may create one LightState per device.
DEFAULT_MAX_DISCOVERED_LIGHTS = 64

# Must match entities created in DaliDebugHub::setup()
DEBUG_TEXT_SENSOR_COUNT = 6
DEBUG_SENSOR_COUNT = 8
DEBUG_BINARY_SENSOR_COUNT = 3
DEBUG_NUMBER_COUNT = 1
DEBUG_BUTTON_COUNT = 16

# Must match entities created in DaliCommissioningHub::setup()
COMMISSIONING_TEXT_SENSOR_COUNT = 2
COMMISSIONING_SENSOR_COUNT = 2
COMMISSIONING_NUMBER_COUNT = 5
COMMISSIONING_BUTTON_COUNT = 10

dali_ns = cg.esphome_ns.namespace('dali')
dali_lib_ns = cg.global_ns
DaliBusComponent = dali_ns.class_('DaliBusComponent', cg.Component)
DaliInitMode = dali_ns.enum('DaliInitMode', is_class=True)
DaliLight = dali_ns.class_('DaliLight', light_.LightOutput)

DaliColorMode = dali_ns.enum("DaliColorMode", is_class=True)
DALI_COLOR_MODES = {
    "AUTO": DaliColorMode.AUTO,
    "ON_OFF": DaliColorMode.ON_OFF,
    "BRIGHTNESS": DaliColorMode.BRIGHTNESS,
    "COLOR_TEMPERATURE": DaliColorMode.COLOR_TEMPERATURE,
}

# ---------------------------------------------------------------------------
# Ballast configuration shared by the bus, groups and individual lights
# ---------------------------------------------------------------------------

# Values of DaliLedDimmingCurve (dali.h), sent with SELECT DIMMING CURVE (DT6)
DALI_DIMMING_CURVES = {
    "LOGARITHMIC": 0,
    "LINEAR": 1,
}


def fmt_time(ms):
    if ms == 0:
        return "0ms"
    if ms < 1000:
        return f"{ms}ms"
    ms = ms / 1000
    if ms < 60:
        return f"{ms:.1f}s"
    ms = ms / 60
    return f"{ms:.1f}m"


# Fade time X: 0 = no fade, otherwise T = 1/2 * sqrt(2^X) seconds
FADE_TIMES_MS = [0] + [int(math.sqrt(2**i) / 2.0 * 1000) for i in range(1, 16)]
ALLOWABLE_FADE_TIMES = [fmt_time(ms) for ms in FADE_TIMES_MS]

# Fade rate X (1..15): F = 506 / sqrt(2^X) steps/second (x1000)
ALLOWABLE_FADE_RATES = [
    (int((506 / math.sqrt(2**i)) * 1000)) for i in range(1, 16)
]


def validate_fade_time(value):
    """Raw DALI value 0..15, or one of the times the standard defines (e.g. 1.0s)."""
    if isinstance(value, int):
        if not 0 <= value <= 15:
            raise cv.Invalid("Fade time must be between 0 and 15")
        return value

    ms = cv.positive_time_period_milliseconds(value).total_milliseconds
    if ms == 0:
        return 0
    # Accept rounded values (0.7s for 707ms, 1.5m for 90.5s): within 5% of a standard time
    for i in range(1, 16):
        if abs(ms - FADE_TIMES_MS[i]) <= FADE_TIMES_MS[i] * 0.05:
            return i
    raise cv.Invalid(f"Fade time must be one of {ALLOWABLE_FADE_TIMES}")


def validate_fade_rate(value):
    """Raw DALI value 1..15, or one of the rates (steps/s x1000) the standard defines."""
    if not isinstance(value, int):
        raise cv.Invalid("Fade rate must be an integer")
    if 1 <= value <= 15:
        return value
    if value in ALLOWABLE_FADE_RATES:
        return ALLOWABLE_FADE_RATES.index(value) + 1
    raise cv.Invalid(f"Fade rate must be 1..15 or one of {ALLOWABLE_FADE_RATES}")


BALLAST_CONFIG_KEYS = (CONF_FADE_TIME, CONF_FADE_RATE, CONF_DIMMING_CURVE)

BALLAST_CONFIG_SCHEMA = {
    cv.Optional(CONF_FADE_TIME): validate_fade_time,
    cv.Optional(CONF_FADE_RATE): validate_fade_rate,
    cv.Optional(CONF_DIMMING_CURVE): cv.enum(DALI_DIMMING_CURVES, upper=True),
}


def ballast_config_args(config):
    """(fade_time, fade_rate, dimming_curve) for the C++ setters, unset = 0xFF."""
    return tuple(config.get(key, DALI_CONFIG_UNSET) for key in BALLAST_CONFIG_KEYS)


def has_ballast_config(config):
    return any(key in config for key in BALLAST_CONFIG_KEYS)


# ---------------------------------------------------------------------------
# DALI groups: one light entity per group, membership programmed at boot
# ---------------------------------------------------------------------------

def _default_group_name(value):
    if isinstance(value, dict) and CONF_NAME not in value and CONF_GROUP in value:
        value = dict(value)
        value[CONF_NAME] = f"DALI Group {value[CONF_GROUP]}"
    return value


def _unique_members(value):
    if len(set(value)) != len(value):
        raise cv.Invalid("Duplicate short address in members")
    return value


GROUP_SCHEMA = cv.All(
    _default_group_name,
    light_.LIGHT_SCHEMA.extend({
        cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(DaliLight),
        cv.Required(CONF_GROUP): cv.int_range(min=0, max=15),
        cv.Optional(CONF_MEMBERS, default=[]): cv.All(
            cv.ensure_list(cv.int_range(min=0, max=63)), _unique_members
        ),
        cv.Optional(CONF_COLOR_MODE, default="BRIGHTNESS"): cv.enum(
            {k: DALI_COLOR_MODES[k] for k in ("ON_OFF", "BRIGHTNESS")}, upper=True
        ),
        **BALLAST_CONFIG_SCHEMA,
    }).extend(cv.COMPONENT_SCHEMA),
)


def validate_groups(groups):
    numbers = [g[CONF_GROUP] for g in groups]
    for n in set(numbers):
        if numbers.count(n) > 1:
            raise cv.Invalid(f"DALI group {n} is declared more than once")

    # A device can only have one fade time/rate/curve: groups sharing a member must agree.
    for key in BALLAST_CONFIG_KEYS:
        seen = {}
        for g in groups:
            if key not in g:
                continue
            for member in g[CONF_MEMBERS]:
                prev = seen.get(member)
                if prev is not None and prev[1] != g[key]:
                    raise cv.Invalid(
                        f"Device {member} is in groups {prev[0]} and {g[CONF_GROUP]} "
                        f"which set different '{key}'. Set it on only one group, or on "
                        f"the device itself (light: platform: dali, address: {member})."
                    )
                seen[member] = (g[CONF_GROUP], g[key])
    return groups


def validate_initialize_addresses(value):
    """bool (legacy) or 'unassigned' / 'all'."""
    if isinstance(value, bool):
        return value
    return cv.one_of('unassigned', 'all', lower=True)(value)


CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(DaliBusComponent),
    cv.Required(CONF_RX_PIN): pins.gpio_input_pin_schema,
    cv.Required(CONF_TX_PIN): pins.gpio_output_pin_schema,
    cv.Optional(CONF_DISCOVERY): cv.All(cv.requires_component("light"), cv.boolean),
    cv.Optional(CONF_INITIALIZE_ADDRESSES): validate_initialize_addresses,
    cv.Optional(CONF_MAX_DISCOVERED_LIGHTS, default=DEFAULT_MAX_DISCOVERED_LIGHTS): cv.int_range(
        min=1, max=DEFAULT_MAX_DISCOVERED_LIGHTS
    ),
    cv.Optional(CONF_DEBUG, default=False): cv.boolean,
    cv.Optional(CONF_COMMISSIONING, default=False): cv.boolean,
    cv.Optional(CONF_GROUPS): cv.All(cv.ensure_list(GROUP_SCHEMA), validate_groups),
    cv.Optional(CONF_API_ACTIONS, default=True): cv.boolean,
    **BALLAST_CONFIG_SCHEMA,
}).extend(cv.COMPONENT_SCHEMA)


def _final_validate(config):
    full_config = fv.full_config.get()
    api_config = full_config.get("api")
    if config[CONF_API_ACTIONS] and api_config is not None and not api_config.get("custom_services", False):
        raise cv.Invalid(
            "The DALI Home Assistant actions (dali_up / dali_down) need "
            "'custom_services: true' under 'api:'. Add it, or set 'api_actions: false' under 'dali:'."
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate

async def to_code(config: OrderedDict):
    var = cg.new_Pvariable(config[CONF_ID])
    bus = await cg.register_component(var, config)

    rx_pin = await cg.gpio_pin_expression(config[CONF_RX_PIN])
    cg.add(var.set_rx_pin(rx_pin))
    
    tx_pin = await cg.gpio_pin_expression(config[CONF_TX_PIN])
    cg.add(var.set_tx_pin(tx_pin))

    if config.get(CONF_DISCOVERY, False):
        cg.add(var.do_device_discovery())

        # When discovery is enabled but no light components are defined
        # in the YAML, we need to make it look like we have a light
        # defined so it will compile in support. Without this, USE_LIGHT
        # will not be defined.
        #
        # This can be done by registering this bus component as a light,
        # making the core think there is at least one light defined.
        CORE.register_platform_component("light", bus)

        # Runtime discovery calls App.register_light() / register_component_()
        # for each device. ESPHome sizes lights_ and components_ StaticVectors at
        # compile time from platform_counts / component_ids — extra push_back()
        # calls are silently dropped when the vector is full.
        max_discovered = config[CONF_MAX_DISCOVERED_LIGHTS]
        CORE.platform_counts["light"] += max_discovered - 1

        base_component_count = len(CORE.component_ids)
        for i in range(max_discovered):
            CORE.component_ids.add(f"__dali_dynamic_reserve_{i}")

        # Override ESPHOME_COMPONENT_COUNT emitted earlier by esphome core.
        cg.add_define("ESPHOME_COMPONENT_COUNT", base_component_count + max_discovered)

    init_addrs = config.get(CONF_INITIALIZE_ADDRESSES, False)
    if init_addrs is True or init_addrs == 'unassigned':
        cg.add(var.do_initialize_addresses(DaliInitMode.InitializeUnassigned))
    elif init_addrs == 'all':
        cg.add(var.do_initialize_addresses(DaliInitMode.InitializeAll))

    if has_ballast_config(config):
        cg.add(var.set_default_config(*ballast_config_args(config)))

    if CONF_GROUPS in config:
        # YAML is authoritative for group membership (even for an empty member list).
        cg.add(var.manage_groups())
    for group_config in config.get(CONF_GROUPS, []):
        group = group_config[CONF_GROUP]
        group_light = await light_.new_light(group_config, var)
        cg.add(group_light.set_address(0x40 | group, False))
        cg.add(group_light.set_color_mode(group_config[CONF_COLOR_MODE]))
        for member in group_config[CONF_MEMBERS]:
            cg.add(var.add_group_member(group, member))
            if has_ballast_config(group_config):
                cg.add(var.set_group_member_config(member, *ballast_config_args(group_config)))

    if config[CONF_API_ACTIONS] and "api" in CORE.config:
        cg.add_define("USE_DALI_API_ACTIONS")

    if config.get(CONF_DEBUG, False):
        cg.add_define("USE_DALI_DEBUG")
        cg.add(var.enable_debug())
        # Reserve StaticVector slots for dynamically registered debug entities.
        CORE.platform_counts["text_sensor"] += DEBUG_TEXT_SENSOR_COUNT
        CORE.platform_counts["sensor"] += DEBUG_SENSOR_COUNT
        CORE.platform_counts["binary_sensor"] += DEBUG_BINARY_SENSOR_COUNT
        CORE.platform_counts["number"] += DEBUG_NUMBER_COUNT
        CORE.platform_counts["button"] += DEBUG_BUTTON_COUNT

    if config.get(CONF_COMMISSIONING, False):
        cg.add_define("USE_DALI_COMMISSIONING")
        cg.add(var.enable_commissioning())
        CORE.platform_counts["text_sensor"] += COMMISSIONING_TEXT_SENSOR_COUNT
        CORE.platform_counts["sensor"] += COMMISSIONING_SENSOR_COUNT
        CORE.platform_counts["number"] += COMMISSIONING_NUMBER_COUNT
        CORE.platform_counts["button"] += COMMISSIONING_BUTTON_COUNT
