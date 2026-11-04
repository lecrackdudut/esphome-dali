import logging

from esphome.components import light
from esphome.const import (
    CONF_OUTPUT_ID,
    CONF_ADDRESS,
    CONF_COLD_WHITE_COLOR_TEMPERATURE,
    CONF_WARM_WHITE_COLOR_TEMPERATURE,
    CONF_COLOR_MODE,
)

import esphome.codegen as cg
import esphome.config_validation as cv

from . import (
    CONF_DALI_BUS,
    CONF_DIMMING_CURVE,
    BALLAST_CONFIG_SCHEMA,
    DALI_COLOR_MODES,
    DaliBusComponent,
    DaliLight,
    ballast_config_args,
    has_ballast_config,
)

_LOGGER = logging.getLogger(__name__)

DEPENDENCIES = ['dali']

# Deprecated alias of dimming_curve
CONF_BRIGHTNESS_CURVE = 'brightness_curve'

ADDR_GROUP_FIRST = 0x40
ADDR_GROUP_LAST = 0x4F
ADDR_BROADCAST = 0x7F


def _migrate_brightness_curve(config):
    if CONF_BRIGHTNESS_CURVE in config:
        if CONF_DIMMING_CURVE in config:
            raise cv.Invalid(f"Use only '{CONF_DIMMING_CURVE}' ('{CONF_BRIGHTNESS_CURVE}' is its old name)")
        config = dict(config)
        config[CONF_DIMMING_CURVE] = config.pop(CONF_BRIGHTNESS_CURVE)
    return config


def _validate_address(config):
    address = config.get(CONF_ADDRESS, ADDR_BROADCAST)
    if address <= 63:
        return config
    if has_ballast_config(config):
        raise cv.Invalid(
            "fade_time / fade_rate / dimming_curve on a light apply to a single device (address 0..63). "
            "Set them under 'dali:' (all devices) or on a 'dali: groups:' entry instead."
        )
    if ADDR_GROUP_FIRST <= address <= ADDR_GROUP_LAST:
        _LOGGER.warning(
            "DALI light with group address %d: prefer declaring 'dali: groups: - group: %d' "
            "so membership is managed and members stay in sync.",
            address, address - ADDR_GROUP_FIRST,
        )
    return config


CONFIG_SCHEMA = cv.All(
    _migrate_brightness_curve,
    light.LIGHT_SCHEMA.extend({
        cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(DaliLight),

        cv.Optional(CONF_COLD_WHITE_COLOR_TEMPERATURE, default='10000K'): cv.color_temperature,
        cv.Optional(CONF_WARM_WHITE_COLOR_TEMPERATURE, default='2700K'): cv.color_temperature,

        cv.GenerateID(CONF_DALI_BUS): cv.use_id(DaliBusComponent),
        cv.Optional(CONF_ADDRESS): cv.Any(
            cv.int_range(min=0, max=63),
            cv.int_range(min=ADDR_GROUP_FIRST, max=ADDR_GROUP_LAST),
            cv.one_of(ADDR_BROADCAST, int=True),
        ),

        cv.Optional(CONF_COLOR_MODE): cv.enum(DALI_COLOR_MODES),

        # Written to the ballast at boot when different (overrides group and bus values)
        **BALLAST_CONFIG_SCHEMA,
    }).extend(cv.COMPONENT_SCHEMA),
    _validate_address,
)


async def to_code(config):
    # DaliLight must be linked to DaliBusComponent
    parent = await cg.get_variable(config[CONF_DALI_BUS])

    # LightState must be linked to DaliLight (LightOutput)
    var = await light.new_light(config, parent)

    if CONF_ADDRESS in config:
        cg.add(var.set_address(config[CONF_ADDRESS]))

    if CONF_COLD_WHITE_COLOR_TEMPERATURE in config:
        cg.add(var.set_cold_white_temperature(config[CONF_COLD_WHITE_COLOR_TEMPERATURE]))
    if CONF_WARM_WHITE_COLOR_TEMPERATURE in config:
        cg.add(var.set_warm_white_temperature(config[CONF_WARM_WHITE_COLOR_TEMPERATURE]))

    if CONF_COLOR_MODE in config:
        cg.add(var.set_color_mode(config[CONF_COLOR_MODE]))

    if has_ballast_config(config):
        cg.add(parent.set_light_config(config[CONF_ADDRESS], *ballast_config_args(config)))
