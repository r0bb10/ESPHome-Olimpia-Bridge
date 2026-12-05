from collections import Counter

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart, climate, sensor, text_sensor
from esphome import pins
from esphome.const import CONF_ID, CONF_UART_ID, CONF_NAME, CONF_ADDRESS, CONF_DEVICE_ID

# --- Metadata ---
CODEOWNERS = ["@r0bb10"]
AUTO_LOAD = ["climate", "sensor", "text_sensor", "uart"]
DEPENDENCIES = ["uart"]

# --- Custom configuration keys ---
CONF_HANDLER_ID = "handler"
CONF_CLIMATES = "climates"
CONF_WATER_TEMPERATURE_SENSOR = "water_temperature_sensor"
CONF_TARGET_FAN_SPEED_SENSOR = "target_fan_speed_sensor"
CONF_ACTUAL_FAN_SPEED_SENSOR = "actual_fan_speed_sensor"
CONF_FAN_SPEED_UPDATE_INTERVAL = "fan_speed_update_interval"
CONF_CONTROL_MODE_UPDATE_INTERVAL = "control_mode_update_interval"
CONF_CONTROL_MODE_SENSOR = "control_mode_sensor"
CONF_EMA_ALPHA = "ema_alpha"
CONF_MIN_TEMPERATURE = "min_temperature"
CONF_MAX_TEMPERATURE = "max_temperature"
CONF_TARGET_TEMPERATURE_STEP = "target_temperature_step"
CONF_ENABLE_VIRTUAL_PRESETS = "enable_virtual_presets"
CONF_DISABLE_MODE_AUTO = "disable_mode_auto"
CONF_DISABLE_FAN_QUIET = "disable_fan_quiet"
CONF_USE_EMA = "use_ema"
CONF_DEVICE_ERROR_RATIO_SENSOR = "device_error_ratio_sensor"
CONF_ENABLE_SWING = "enable_swing"

# --- Define C++ class bindings ---
olimpia_bridge_ns = cg.esphome_ns.namespace("olimpia_bridge")
OlimpiaBridge = olimpia_bridge_ns.class_("OlimpiaBridge", cg.Component)
OlimpiaBridgeClimate = olimpia_bridge_ns.class_("OlimpiaBridgeClimate", climate.Climate, cg.Component)
ModbusAsciiHandler = olimpia_bridge_ns.class_("ModbusAsciiHandler", cg.Component)

CONTROL_MODE_SENSOR_SCHEMA = text_sensor.text_sensor_schema(
    text_sensor.TextSensor,
    icon="mdi:remote",
    entity_category="diagnostic",
)


def add_control_mode_sensors(climates):
    """Create a diagnostic sensor on the same ESPHome device as each climate."""
    device_counts = Counter(str(config[CONF_DEVICE_ID]) for config in climates if CONF_DEVICE_ID in config)
    for climate_conf in climates:
        device_id = climate_conf.get(CONF_DEVICE_ID)
        name = f"{climate_conf[CONF_NAME]} Control mode"
        mode_sensor = {CONF_NAME: name}
        if device_id is not None:
            mode_sensor[CONF_DEVICE_ID] = str(device_id)
            if device_counts[str(device_id)] == 1:
                mode_sensor[CONF_NAME] = "Control mode"
        climate_conf[CONF_CONTROL_MODE_SENSOR] = CONTROL_MODE_SENSOR_SCHEMA(mode_sensor)
    return climates


# --- Per-climate configuration schema ---
olimpia_bridge_climate_schema = climate.climate_schema(OlimpiaBridgeClimate).extend({
    cv.Required(CONF_NAME): cv.string,
    cv.Required(CONF_ADDRESS): cv.int_range(min=1, max=247),
    cv.Optional(CONF_EMA_ALPHA, default=0.2): cv.float_,
    cv.Optional(CONF_WATER_TEMPERATURE_SENSOR): sensor.sensor_schema(
        unit_of_measurement="°C",
        accuracy_decimals=0,
        device_class="temperature",
        state_class="measurement",
    ),
    cv.Optional(CONF_TARGET_FAN_SPEED_SENSOR): sensor.sensor_schema(
        unit_of_measurement="rpm",
        accuracy_decimals=0,
        icon="mdi:fan",
        state_class="measurement",
    ),
    cv.Optional(CONF_ACTUAL_FAN_SPEED_SENSOR): sensor.sensor_schema(
        unit_of_measurement="rpm",
        accuracy_decimals=0,
        icon="mdi:fan",
        state_class="measurement",
    ),
    cv.Optional(CONF_MIN_TEMPERATURE, default=15.0): cv.float_,
    cv.Optional(CONF_MAX_TEMPERATURE, default=30.0): cv.float_,
    cv.Optional(CONF_TARGET_TEMPERATURE_STEP, default=0.5): cv.float_,
    cv.Optional(CONF_ENABLE_VIRTUAL_PRESETS, default=False): cv.boolean,
    cv.Optional(CONF_DISABLE_MODE_AUTO, default=False): cv.boolean,
    cv.Optional(CONF_DISABLE_FAN_QUIET, default=False): cv.boolean,
    cv.Optional(CONF_ENABLE_SWING, default=False): cv.boolean,
    cv.Optional(CONF_DEVICE_ERROR_RATIO_SENSOR): sensor.sensor_schema(
        unit_of_measurement="%",
        icon="mdi:alert-circle-outline",
        entity_category="diagnostic",
    ),
})

# --- Custom direction pin validator ---
def validate_direction_pins(config):
    en = "en_pin" in config
    re = "re_pin" in config
    de = "de_pin" in config
    if en:
        if re or de:
            raise cv.Invalid("Cannot specify en_pin together with re_pin or de_pin.")
    else:
        if re != de:
            raise cv.Invalid("You must specify both re_pin and de_pin together, or only en_pin.")
        if not (re and de):
            raise cv.Invalid("You must specify either en_pin or both re_pin and de_pin.")
    return config

CONFIG_SCHEMA = cv.All(
    cv.Schema({
        cv.GenerateID(): cv.declare_id(OlimpiaBridge),
        cv.GenerateID(CONF_HANDLER_ID): cv.declare_id(ModbusAsciiHandler),
        cv.Required(CONF_UART_ID): cv.use_id(uart.UARTComponent),
        cv.Optional("en_pin"): pins.gpio_output_pin_schema,
        cv.Optional("re_pin"): pins.gpio_output_pin_schema,
        cv.Optional("de_pin"): pins.gpio_output_pin_schema,
        cv.Optional("activity_pin"): pins.gpio_output_pin_schema,
        cv.Required("error_ratio_sensor"): sensor.sensor_schema(
            unit_of_measurement="%",
            icon="mdi:alert-circle-outline",
            entity_category="diagnostic",
        ),
        cv.Required(CONF_CLIMATES): cv.All(cv.ensure_list(olimpia_bridge_climate_schema), add_control_mode_sensors),
        cv.Optional(CONF_USE_EMA, default=True): cv.boolean,
        cv.Optional(CONF_FAN_SPEED_UPDATE_INTERVAL, default="15s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(days=1)),
        ),
        cv.Optional(CONF_CONTROL_MODE_UPDATE_INTERVAL, default="30s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(days=1)),
        ),
    }).extend(cv.COMPONENT_SCHEMA),
    validate_direction_pins
)

# --- Code generation logic ---
async def to_code(config):
    # First create and configure the Modbus handler
    handler = cg.new_Pvariable(config[CONF_HANDLER_ID])
    await cg.register_component(handler, config)

    # Configure hardware on handler
    uart_var = await cg.get_variable(config[CONF_UART_ID])
    cg.add(handler.set_uart(uart_var))

    en_pin = config.get("en_pin")
    re_pin = config.get("re_pin")
    de_pin = config.get("de_pin")
    activity_pin = config.get("activity_pin")

    if en_pin is not None:
        if re_pin is not None or de_pin is not None:
            raise cv.Invalid("Cannot specify en_pin together with re_pin or de_pin.")
        en_pin_expr = await cg.gpio_pin_expression(en_pin)
        cg.add(handler.set_en_pin(en_pin_expr))
    elif re_pin is not None and de_pin is not None:
        re_pin_expr = await cg.gpio_pin_expression(re_pin)
        de_pin_expr = await cg.gpio_pin_expression(de_pin)
        cg.add(handler.set_re_pin(re_pin_expr))
        cg.add(handler.set_de_pin(de_pin_expr))
    else:
        raise cv.Invalid("You must specify either en_pin or both re_pin and de_pin.")

    if activity_pin is not None:
        activity_pin_expr = await cg.gpio_pin_expression(activity_pin)
        cg.add(handler.set_activity_pin(activity_pin_expr))

    # Create bridge with pre-configured handler
    bridge = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(bridge, config)
    cg.add(bridge.set_handler(handler))

    # Process each climate entity in configuration
    for climate_conf in config[CONF_CLIMATES]:
        climate_var = cg.new_Pvariable(climate_conf[CONF_ID])
        await climate.register_climate(climate_var, climate_conf)
        await cg.register_component(climate_var, climate_conf)

        cg.add(climate_var.set_address(climate_conf[CONF_ADDRESS]))
        cg.add(climate_var.set_handler(handler))
        cg.add(bridge.add_climate(climate_var))
        cg.add(climate_var.set_ambient_ema_alpha(climate_conf[CONF_EMA_ALPHA]))
        cg.add(climate_var.set_use_ema(config[CONF_USE_EMA]))
        cg.add(climate_var.set_disable_mode_auto(climate_conf[CONF_DISABLE_MODE_AUTO]))
        cg.add(climate_var.set_disable_fan_quiet(climate_conf[CONF_DISABLE_FAN_QUIET]))
        cg.add(climate_var.set_presets_enabled(climate_conf[CONF_ENABLE_VIRTUAL_PRESETS]))
        cg.add(climate_var.set_swing_enabled(climate_conf[CONF_ENABLE_SWING]))

        mode_sensor = await text_sensor.new_text_sensor(climate_conf[CONF_CONTROL_MODE_SENSOR])
        cg.add(climate_var.set_control_mode_sensor(mode_sensor))
        cg.add(climate_var.set_control_mode_update_interval(
            config[CONF_CONTROL_MODE_UPDATE_INTERVAL].total_milliseconds
        ))

        # Set temperature traits
        cg.add(climate_var.set_min_temperature(climate_conf[CONF_MIN_TEMPERATURE]))
        cg.add(climate_var.set_max_temperature(climate_conf[CONF_MAX_TEMPERATURE]))
        cg.add(climate_var.set_target_temperature_step(climate_conf[CONF_TARGET_TEMPERATURE_STEP]))

        # Optional water temperature sensor
        if CONF_WATER_TEMPERATURE_SENSOR in climate_conf:
            sens = await sensor.new_sensor(climate_conf[CONF_WATER_TEMPERATURE_SENSOR])
            cg.add(climate_var.set_water_temp_sensor(sens))

        if CONF_TARGET_FAN_SPEED_SENSOR in climate_conf:
            target_speed = await sensor.new_sensor(climate_conf[CONF_TARGET_FAN_SPEED_SENSOR])
            cg.add(climate_var.set_target_fan_speed_sensor(target_speed))

        if CONF_ACTUAL_FAN_SPEED_SENSOR in climate_conf:
            actual_speed = await sensor.new_sensor(climate_conf[CONF_ACTUAL_FAN_SPEED_SENSOR])
            cg.add(climate_var.set_actual_fan_speed_sensor(actual_speed))

        if CONF_TARGET_FAN_SPEED_SENSOR in climate_conf or CONF_ACTUAL_FAN_SPEED_SENSOR in climate_conf:
            interval = config[CONF_FAN_SPEED_UPDATE_INTERVAL].total_milliseconds
            cg.add(climate_var.set_fan_speed_update_interval(interval))

        # Optional per-climate error ratio sensor (now named device_error_ratio_sensor)
        if CONF_DEVICE_ERROR_RATIO_SENSOR in climate_conf:
            device_error_sensor = await sensor.new_sensor(climate_conf[CONF_DEVICE_ERROR_RATIO_SENSOR])
            cg.add(climate_var.set_error_ratio_sensor(device_error_sensor))

    # Configure error ratio sensor if present
    if "error_ratio_sensor" in config:
        error_sensor = await sensor.new_sensor(config["error_ratio_sensor"])
        cg.add(bridge.set_error_ratio_sensor(error_sensor))
