from esphome import pins
import esphome.codegen as cg
from esphome.components import esp32, light
from esphome.components.const import CONF_CHANNEL_COLORS
import esphome.config_validation as cv
from esphome.const import CONF_NUM_LEDS, CONF_NUMBER, CONF_OUTPUT_ID, CONF_PIN
from esphome.types import ConfigType

DEPENDENCIES = ["esp32"]

SPIClocklessLEDStrip = cg.esphome_ns.namespace("spi_clockless_led_strip").class_(
    "SPIClocklessLEDStrip", light.AddressableLight
)

CONFIG_SCHEMA = cv.All(
    light.ADDRESSABLE_LIGHT_SCHEMA.extend(
        {
            cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(SPIClocklessLEDStrip),
            cv.Required(CONF_PIN): pins.internal_gpio_output_pin_number,
            cv.Required(CONF_NUM_LEDS): cv.int_range(min=1, max=65535),
            cv.Required(CONF_CHANNEL_COLORS): light.validate_channel_colors,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    # the only one tested, and the only one with neither RMT DMA nor ESPHome's I2S driver to use instead
    esp32.only_on_variant(supported=[esp32.VARIANT_ESP32]),
)


async def to_code(config: ConfigType) -> None:
    esp32.include_builtin_idf_component("esp_driver_spi")
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    cg.add(var.set_pin(config[CONF_PIN]))
    cg.add(var.set_num_leds(config[CONF_NUM_LEDS]))
    cg.add(var.set_channel_colors(light.channel_colors_struct(config[CONF_CHANNEL_COLORS])))
    await light.register_light(var, config)
    await cg.register_component(var, config)
