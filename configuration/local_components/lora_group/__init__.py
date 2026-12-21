"""Room groups (docs/subnet-groupcast-concept.md section 9, decision D14).

    lora_group:
      - id: room_wohnzimmer
        subnet_address: 2          # the room's address on the air (SUBNET)
        members: [rol_1, rol_2]    # lora_client ids; the order is the ack rank

    cover:
      - platform: loracover
        type: group
        lora_group_id: room_wohnzimmer
        name: "Rollladen Wohnzimmer"

A blind is in at most one room. `lora_client.subnet_address` may then be left out
(it is the room's); if it is given it must equal the room's.
"""
from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.const import CONF_ID

from esphome.components import cover, lora_client

CODEOWNERS = []
DEPENDENCIES = ["lora_client"]
AUTO_LOAD = ["lora_client", "cover"]
MULTI_CONF = True

CONF_SUBNET_ADDRESS = "subnet_address"
CONF_MEMBERS = "members"
CONF_LORA_GROUP_ID = "lora_group_id"
CONF_IMMEDIATE_STOP = "immediate_stop"

# Mirrors groupplan::kMaxMembers / GroupKeyBook (2..6 members).
MIN_MEMBERS = 2
MAX_MEMBERS = 6

lora_group_ns = cg.esphome_ns.namespace("lora_group")
LoraGroup = lora_group_ns.class_("LoraGroup", cg.Component)
# The room's cover entity (the platform schema lives in loracover.cover, `type: group`);
# the class is compiled with this component, so it exists only when a room is declared.
LoraGroupCoverComponent = lora_group_ns.class_(
    "LoraGroupCoverComponent", cover.Cover, lora_client.LORAClientNode, cg.Component
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(LoraGroup),
        # 0x00 / 0xFE / 0xFF are the broadcast addresses.
        cv.Required(CONF_SUBNET_ADDRESS): cv.int_range(min=1, max=0xFD),
        cv.Required(CONF_MEMBERS): cv.All(
            cv.ensure_list(cv.use_id(lora_client.LORAClient)),
            cv.Length(min=MIN_MEMBERS, max=MAX_MEMBERS),
        ),
        # Optional: also send a room STOP at once (not only on each member's next mark).
        # Only for nodes built with CONFIG_BLINDS_RX_WHILE_MOVING; on any other node the
        # extra copy is missed and the STOP starts a little later. Hub-wide.
        cv.Optional(CONF_IMMEDIATE_STOP, default=False): cv.boolean,
    }
).extend(cv.COMPONENT_SCHEMA)

LORA_GROUP_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LORA_GROUP_ID): cv.use_id(LoraGroup),
    }
)


def check_groups(groups, clients):
    """The rules of section 9. `groups` and `clients` are the config lists.

    Pure so it is testable without ESPHome's full-config machinery; raises cv.Invalid.
    """
    seen_addr: dict[int, str] = {}
    member_of: dict[str, str] = {}
    client_subnet = {c[CONF_ID].id: c.get(CONF_SUBNET_ADDRESS) for c in clients}
    for g in groups:
        gid = g[CONF_ID].id
        addr = g[CONF_SUBNET_ADDRESS]
        if addr in seen_addr:
            raise cv.Invalid(
                f"lora_group '{gid}': subnet_address {addr} is already used by '{seen_addr[addr]}'"
            )
        seen_addr[addr] = gid
        in_this = set()
        for m in g[CONF_MEMBERS]:
            mid = m.id
            if mid in in_this:
                raise cv.Invalid(f"lora_group '{gid}': member '{mid}' is listed twice")
            in_this.add(mid)
            if mid in member_of:
                raise cv.Invalid(
                    f"lora_client '{mid}' is in two groups ('{member_of[mid]}' and '{gid}'); "
                    "a blind belongs to exactly one room"
                )
            member_of[mid] = gid
            sub = client_subnet.get(mid)
            if sub is not None and sub != addr:
                raise cv.Invalid(
                    f"lora_client '{mid}' has subnet_address {sub} but its group '{gid}' is "
                    f"{addr}; leave it out or make them equal"
                )
    return member_of


def group_subnet_of(client_id: str, groups):
    """The room address of the group a client is in, or None."""
    for g in groups:
        for m in g[CONF_MEMBERS]:
            if m.id == client_id:
                return g[CONF_SUBNET_ADDRESS]
    return None


def _final_validate(config):
    full = fv.full_config.get()
    check_groups(full.get("lora_group", []), full.get("lora_client", []))
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_group_id(config[CONF_SUBNET_ADDRESS]))
    cg.add(var.set_immediate_stop(config[CONF_IMMEDIATE_STOP]))
    for m in config[CONF_MEMBERS]:
        member = await cg.get_variable(m)
        cg.add(var.add_member(member))
