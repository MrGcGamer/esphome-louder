import esphome.codegen as cg
from esphome.components import audio, sendspin, speaker, switch
import esphome.config_validation as cv
from esphome.const import (
    CONF_BITS_PER_SAMPLE,
    CONF_DELAY,
    CONF_ID,
    CONF_NUM_CHANNELS,
    CONF_OUTPUT_SPEAKER,
    CONF_SAMPLE_RATE,
    PLATFORM_ESP32,
)
from esphome.core.entity_helpers import inherit_property_from
from esphome.types import ConfigType

from . import led_visualizer_ns

AUTO_LOAD = ["audio"]

CONF_DAC_SWITCH = "dac_switch"

LedVisualizer = led_visualizer_ns.class_(
    "LedVisualizer", cg.Component, speaker.Speaker
)


def _set_stream_limits(config: ConfigType) -> ConfigType:
    # the analysis only reads 16-bit samples
    audio.set_stream_limits(min_bits_per_sample=16, max_bits_per_sample=16)(config)
    return config


def _request_cover_colors(config: ConfigType) -> ConfigType:
    if sendspin.CONF_SENDSPIN_ID in config:
        sendspin.request_color_support()
    return config


def _validate_audio_compatibility(config: ConfigType) -> None:
    # audio passes through untouched, so this speaker accepts exactly what its output speaker does
    for prop in (CONF_BITS_PER_SAMPLE, CONF_NUM_CHANNELS, CONF_SAMPLE_RATE):
        inherit_property_from(prop, CONF_OUTPUT_SPEAKER)(config)
    audio.final_validate_audio_schema(
        "led_visualizer",
        audio_device=CONF_OUTPUT_SPEAKER,
        bits_per_sample=config.get(CONF_BITS_PER_SAMPLE),
        channels=config.get(CONF_NUM_CHANNELS),
        sample_rate=config.get(CONF_SAMPLE_RATE),
    )(config)


CONFIG_SCHEMA = cv.All(
    speaker.SPEAKER_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(LedVisualizer),
            cv.Required(CONF_OUTPUT_SPEAKER): cv.use_id(speaker.Speaker),
            # the effects hear silence while it is off, even if audio is still being played out
            cv.Optional(CONF_DAC_SWITCH): cv.use_id(switch.Switch),
            # where cover_colors() gets the cover art's colours from
            cv.Optional(sendspin.CONF_SENDSPIN_ID): cv.use_id(sendspin.SendspinHub),
            # holds the lights back further, for latency after the output speaker reports audio as played
            cv.Optional(CONF_DELAY, default="0ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(max=cv.TimePeriod(milliseconds=200)),
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on([PLATFORM_ESP32]),
    _set_stream_limits,
    _request_cover_colors,
)

FINAL_VALIDATE_SCHEMA = _validate_audio_compatibility


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await speaker.register_speaker(var, config)
    out = await cg.get_variable(config[CONF_OUTPUT_SPEAKER])
    cg.add(var.set_output_speaker(out))
    cg.add(var.set_delay(config[CONF_DELAY].total_milliseconds))
    if dac_switch := config.get(CONF_DAC_SWITCH):
        cg.add(var.set_dac_switch(await cg.get_variable(dac_switch)))
    if hub := config.get(sendspin.CONF_SENDSPIN_ID):
        cg.add(var.set_sendspin_hub(await cg.get_variable(hub)))
