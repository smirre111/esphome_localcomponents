import esphome.codegen as cg
from esphome.components import cover
from esphome.components import time as time_
from esphome.components import homeassistant
import esphome.components.homeassistant as ha

from esphome.components import lora_client
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.const import CONF_ID
from esphome.components import lora_group
# from esphome.const import (CONF_PIN, CONF_MAC_ADDRESS)

CODEOWNERS = ["@buxtronix"]
DEPENDENCIES = ["lora_tracker", "lora_client"]
AUTO_LOAD = ["loracover", "blindsproto"]

CONF_TYPE = "type"
CONF_TYPE_BLIND = "blind"
CONF_TYPE_GROUP = "group"
CONF_LORA_GROUP_ID = "lora_group_id"
CONF_INVERT_POSITION = "invert_position"
CONF_OPEN_DURATION = "open_duration"
CONF_CLOSE_DURATION = "close_duration"
CONF_OPEN_SLACK = "open_slack"
CONF_CLOSE_SLACK = "close_slack"
CONF_SLEEP_DURATION = "sleep_duration"
CONF_BLIND_HEIGHT_MM = "blind_height_mm"
CONF_AXLE_DIAMETER_MM = "axle_diameter_mm"
CONF_BLIND_THICKNESS_MM = "blind_thickness_mm"
# CONF_TIME_ID = "time_id"  # New config key for time component


loracov_ns = cg.esphome_ns.namespace("loracov")
LoraCoverComponent = loracov_ns.class_(
    "LoraCoverComponent", cover.Cover, lora_client.LORAClientNode, cg.Component
)

# HomeassistantTime = ha.homeassistant_ns.class_("HomeassistantTime", time_.RealTimeClock)


LORA_COVER_SCHEMA = (
    cover.cover_schema(LoraCoverComponent)
    .extend(
        {
            cv.Optional(CONF_INVERT_POSITION, default=False): cv.boolean,
            cv.Optional(CONF_OPEN_DURATION, default=False): cv.int_range(0, 120),
            cv.Optional(CONF_CLOSE_DURATION, default=False): cv.int_range(0, 120),
            cv.Optional(CONF_OPEN_SLACK, default=0): cv.int_range(0, 60),
            cv.Optional(CONF_CLOSE_SLACK, default=0): cv.int_range(0, 60),
            cv.Optional(CONF_BLIND_HEIGHT_MM, default=2000.0): cv.float_range(min=1),
            cv.Optional(CONF_AXLE_DIAMETER_MM, default=60.0): cv.float_range(min=1),
            cv.Optional(CONF_BLIND_THICKNESS_MM, default=8.0): cv.float_range(min=0.1),
        }
    )
    .extend(lora_client.LORA_CLIENT_SCHEMA)
    # .extend(TIME_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

BLIND_SCHEMA = (
    cover.cover_schema(LoraCoverComponent)
    .extend(
        {
            cv.Optional(CONF_INVERT_POSITION, default=False): cv.boolean,
            cv.Optional(CONF_OPEN_DURATION, default=False): cv.int_range(0, 120),
            cv.Optional(CONF_CLOSE_DURATION, default=False): cv.int_range(0, 120),
            cv.Optional(CONF_OPEN_SLACK, default=0): cv.int_range(0, 60),
            cv.Optional(CONF_CLOSE_SLACK, default=0): cv.int_range(0, 60),
            cv.Optional(CONF_BLIND_HEIGHT_MM, default=2000.0): cv.float_range(min=1),
            cv.Optional(CONF_AXLE_DIAMETER_MM, default=60.0): cv.float_range(min=1),
            cv.Optional(CONF_BLIND_THICKNESS_MM, default=8.0): cv.float_range(min=0.1),
        }
    )
    .extend(lora_client.LORA_CLIENT_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

# A ROOM: one entity that moves every member of a lora_group together (concept section 9).
GROUP_SCHEMA = (
    cover.cover_schema(lora_group.LoraGroupCoverComponent)
    .extend(
        {
            # Must equal the members' own invert_position: the room command is sent in
            # the nodes' coordinates.
            cv.Optional(CONF_INVERT_POSITION, default=False): cv.boolean,
        }
    )
    .extend(lora_group.LORA_GROUP_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

# No `type:` is a blind, as before.
CONFIG_SCHEMA = cv.typed_schema(
    {
        CONF_TYPE_BLIND: BLIND_SCHEMA,
        CONF_TYPE_GROUP: GROUP_SCHEMA,
    },
    default_type=CONF_TYPE_BLIND,
    lower=True,
)


def check_group_covers(covers, groups):
    """A room cover's invert_position must equal its members' covers' (pure; cv.Invalid).

    `covers` are the loracover cover configs, `groups` the lora_group configs.
    """
    members_of = {g[CONF_ID].id: [m.id for m in g["members"]] for g in groups}
    inv_of_client = {}
    for c in covers:
        if c.get(CONF_TYPE, CONF_TYPE_BLIND) == CONF_TYPE_BLIND and "lora_client_id" in c:
            inv_of_client[c["lora_client_id"].id] = c.get(CONF_INVERT_POSITION, False)
    for c in covers:
        if c.get(CONF_TYPE) != CONF_TYPE_GROUP:
            continue
        gid = c[CONF_LORA_GROUP_ID].id
        for member in members_of.get(gid, []):
            if member in inv_of_client and inv_of_client[member] != c[CONF_INVERT_POSITION]:
                raise cv.Invalid(
                    f"room cover for '{gid}': invert_position must equal its member '{member}' cover's "
                    f"({inv_of_client[member]})"
                )


def _final_validate(config):
    full = fv.full_config.get()
    covers = [c for c in full.get("cover", []) if c.get("platform") == "loracover"]
    check_group_covers(covers, full.get("lora_group", []))
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    if config[CONF_TYPE] == CONF_TYPE_GROUP:
        await _group_to_code(config)
        return
    var = await cover.new_cover(config)
    cg.add(var.set_invert_position(config[CONF_INVERT_POSITION]))
    cg.add(var.set_open_duration(config[CONF_OPEN_DURATION]))
    cg.add(var.set_close_duration(config[CONF_CLOSE_DURATION]))
    cg.add(var.set_open_slack(config[CONF_OPEN_SLACK]))
    cg.add(var.set_close_slack(config[CONF_CLOSE_SLACK]))
    cg.add(var.set_blind_height_mm(config[CONF_BLIND_HEIGHT_MM]))
    cg.add(var.set_axle_diameter_mm(config[CONF_AXLE_DIAMETER_MM]))
    cg.add(var.set_blind_thickness_mm(config[CONF_BLIND_THICKNESS_MM]))

    await cg.register_component(var, config)
    await lora_client.register_node(var, config)


async def _group_to_code(config):
    var = await cover.new_cover(config)
    await cg.register_component(var, config)
    group = await cg.get_variable(config[CONF_LORA_GROUP_ID])
    cg.add(var.set_group(group))
    cg.add(var.set_invert_position(config[CONF_INVERT_POSITION]))
    # An application child of every member: it sees each member's POSITION uplink.
    for conf in CORE_GROUP_MEMBERS(config):
        member = await cg.get_variable(conf)
        cg.add(member.register_lora_node(var))


def CORE_GROUP_MEMBERS(config):
    from esphome.core import CORE
    for g in CORE.config.get("lora_group", []):
        if g[CONF_ID].id == config[CONF_LORA_GROUP_ID].id:
            return list(g["members"])
    return []
