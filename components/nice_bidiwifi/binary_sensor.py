import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from . import NiceBidiWiFi, CONF_NICE_BIDIWIFI_ID

DEPENDENCIES = ["nice_bidiwifi"]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_NICE_BIDIWIFI_ID): cv.use_id(NiceBidiWiFi),
        cv.Optional("photocell"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_open"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_close"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_open_m1"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_close_m1"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_open_m2"): binary_sensor.binary_sensor_schema(),
        cv.Optional("limit_switch_close_m2"): binary_sensor.binary_sensor_schema(),
        cv.Optional("leaf_1_open"): binary_sensor.binary_sensor_schema(
            device_class="door",
        ),
        cv.Optional("leaf_2_open"): binary_sensor.binary_sensor_schema(
            device_class="door",
        ),
        cv.Optional("obstacle"): binary_sensor.binary_sensor_schema(),
        cv.Optional("locked"): binary_sensor.binary_sensor_schema(),
        cv.Optional("input_1"): binary_sensor.binary_sensor_schema(),
        cv.Optional("input_2"): binary_sensor.binary_sensor_schema(),
        cv.Optional("input_3"): binary_sensor.binary_sensor_schema(),
        cv.Optional("input_4"): binary_sensor.binary_sensor_schema(),
    }
).extend(cv.COMPONENT_SCHEMA)

BINARY_SENSOR_KEYS = {
    "photocell": "set_photocell_sensor",
    "limit_switch_open": "set_limit_open_sensor",
    "limit_switch_close": "set_limit_close_sensor",
    "limit_switch_open_m1": "set_limit_open_m1_sensor",
    "limit_switch_close_m1": "set_limit_close_m1_sensor",
    "limit_switch_open_m2": "set_limit_open_m2_sensor",
    "limit_switch_close_m2": "set_limit_close_m2_sensor",
    "leaf_1_open": "set_leaf_1_open_sensor",
    "leaf_2_open": "set_leaf_2_open_sensor",
    "obstacle": "set_obstacle_sensor",
    "locked": "set_locked_sensor",
    "input_1": "set_input_1_sensor",
    "input_2": "set_input_2_sensor",
    "input_3": "set_input_3_sensor",
    "input_4": "set_input_4_sensor",
}


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NICE_BIDIWIFI_ID])

    for key, setter in BINARY_SENSOR_KEYS.items():
        if key in config:
            sens = await binary_sensor.new_binary_sensor(config[key])
            cg.add(getattr(hub, setter)(sens))
