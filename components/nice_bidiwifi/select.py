import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import select
from esphome.const import CONF_ID
from . import nice_bidiwifi_ns, NiceBidiWiFi, CONF_NICE_BIDIWIFI_ID

DEPENDENCIES = ["nice_bidiwifi"]

NiceSelect = nice_bidiwifi_ns.class_("NiceSelect", select.Select, cg.Component)
NiceSelectType = nice_bidiwifi_ns.enum("NiceSelectType")

SELECT_KEYS = {
    "leaf_close_mode": {
        "type": NiceSelectType.SELECT_LEAF_CLOSE_MODE,
        "options": ["Controller Default", "Delayed", "Sequential"],
    },
    "first_closing_leaf": {
        "type": NiceSelectType.SELECT_FIRST_CLOSING_LEAF,
        "options": ["Master", "Slave"],
    },
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_NICE_BIDIWIFI_ID): cv.use_id(NiceBidiWiFi),
        **{
            cv.Optional(key): select.select_schema(NiceSelect)
            for key in SELECT_KEYS
        },
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NICE_BIDIWIFI_ID])

    for key, info in SELECT_KEYS.items():
        if key in config:
            conf = config[key]
            var = cg.new_Pvariable(conf[CONF_ID])
            await cg.register_component(var, conf)
            await select.register_select(var, conf, options=info["options"])
            cg.add(var.set_hub(hub))
            cg.add(var.set_select_type(info["type"]))
