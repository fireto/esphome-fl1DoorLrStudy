import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import CONF_ID
from . import Roode, roode_ns, CONF_ROODE_ID

DEPENDENCIES = ["roode"]
AUTO_LOAD = ["button"]

CONF_RECALIBRATION = "recalibration"

RecalibrationButton = roode_ns.class_("RecalibrationButton", button.Button, cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ROODE_ID): cv.use_id(Roode),
        cv.Optional(CONF_RECALIBRATION): button.button_schema(
            RecalibrationButton,
            icon="mdi:refresh",
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_ROODE_ID])
    if CONF_RECALIBRATION in config:
        conf = config[CONF_RECALIBRATION]
        btn = cg.new_Pvariable(conf[CONF_ID])
        await cg.register_component(btn, conf)
        await button.register_button(btn, conf)
        cg.add(btn.set_roode(hub))
