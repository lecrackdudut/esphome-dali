This component is dual purpose:
- PlatformIO-compatible Arduino library
- ESPHome custom component

The PlatformIO library only builds the core dali functionality and ignores the esphome component cpp files, while ESPHome uses all cpp code in this folder.

## Discovery and addressing

With `discovery: true`, each DALI control gear found on the bus gets a Home Assistant light entity named by **short address** (decimal 0–63), e.g. `DALI 5` / `dali_5`.

## Debug mode

Set `debug: true` on the bus to create diagnostic entities in Home Assistant:

- **Traffic sniffer**: TX/RX hex + decoded command names, rolling bus log
- **Counters**: TX frames, RX replies, no-reply, TX errors
- **Bus health**: gear present, RX idle (bus high), last got reply
- **Target address** number: `0–63` short address, `127` = broadcast
- **Buttons**: Query present/status/level, Recall max/min, Off, DAPC 0/50/100%, Identify, Scan short addrs, Dump status, Blink, COMPARE probe, Reset bus, Terminate

Useful when `Control Gear: not present` — press Query Present / Scan / COMPARE and watch whether replies appear on RX.

## Commissioning mode

Set `commissioning: true` on the bus to create **config** entities for ballast programming (separate from debug):

- **Numbers**: Comm Target Address (`0–63` / `127`), Group (`0–15`), Scene (`0–15`), Fade Time Set (`0–15`), Fade Rate Set (`1–15`)
- **Buttons**: Add/Remove group, Query groups, Query/Set fade time & rate, Store/Remove/Query/Goto scene
- **Results**: Comm Groups (e.g. `0,2,5`), Comm Scene Level (`0–254` or `MASK`), Comm Fade Time / Fade Rate sensors

Typical flow: set target address → set group/scene/fade numbers → press the action button → read result sensors.

Group control at runtime does not need commissioning entities: declare groups under `dali: groups:` (see below).

**Scenes** are activated with the **Goto Scene** button (not as `light` entities). Store Scene saves the ballast's current level into the selected scene slot.

## State model: the ESP is the source of truth

The bus component keeps, in RAM, the level, min/max level and group membership of every device it tracks. Every level command goes through this model:

- A light or group entity asks the bus to apply a level. The bus sends **one** DAPC (to a short address, a group or broadcast), updates the model for every device that frame reaches, and tells every entity to mirror the model.
- Entities re-publish what the model says. The resulting `write_state()` is recognised (echo token) and never reaches the bus, so there are no redundant frames.
- A frame that would not change anything (all targets already at that level) is not sent.
- At boot, levels/min/max/groups are **read** from the bus and HA starts as a mirror: nothing that changes a light level is sent.
- Brightness ↔ arc level is a single linear mapping (`1..254`). The perceptual curve is the ballast's job (`dimming_curve`), and levels below a ballast's `MIN LEVEL` show as its min.
- Fades are normally the ballast's job (`fade_time`, one frame). An explicit `transition` from HA still works as a software fade: ESPHome streams one DAPC per level step (identical levels are skipped) and the model, group and member entities follow live. Handy for an occasional fade on ballasts with `fade_time: 0`; on a ballast with its own fade time both would stack, so keep them exclusive.

## Groups

```yaml
dali:
  id: dali_bus
  tx_pin: 1
  rx_pin: 2
  discovery: true
  groups:
    - group: 3            # DALI group 0..15
      name: "Salon"       # any light option: id, icon, restore_mode, on_turn_on…
      members: [0, 4, 7]  # short addresses
    - group: 5
      name: "Cuisine"
      members: [4, 9]
      color_mode: ON_OFF  # ON_OFF | BRIGHTNESS (default)
```

Each group becomes a light entity:

- Turning the group on or dimming it sends a single group frame, then the member entities **and** any other group sharing those members update in HA.
- Changing a member updates the group entity: on if any member is on, brightness = mean of the members that are on (same as HA light groups).

**YAML is authoritative** once `groups:` is present: at boot each device's groups are read (`QUERY GROUPS`) and only the differences are programmed (`ADD TO GROUP` / `REMOVE FROM GROUP`). A device not listed in any group is removed from all groups. Without `groups:`, existing memberships are left untouched.

Keep group numbers consistent across buses (group 3 = living room on both ESPs) to keep automations simple.

## Fade time, fade rate, dimming curve

These can be set on the bus (all devices), on a group (its members) and on a light (one device). The most specific one wins: **light > group > bus**. They are written to the ballast at boot **only when they differ** from what it reports, which spares its EEPROM.

```yaml
dali:
  fade_time: 1s               # 0 (no fade), 707ms, 1s, 1.4s, 2s, 2.8s, 4s, 5.7s, 8s, 11.3s, 16s, 22.6s, 32s, 45.3s, 1.1m, 1.5m (or raw 0..15)
  fade_rate: 7                # 1..15 (raw), used by UP/DOWN
  dimming_curve: LOGARITHMIC  # LOGARITHMIC | LINEAR (DT6 LED gear only)
  groups:
    - group: 3
      members: [0, 4, 7]
      fade_time: 2s

light:
  - platform: dali
    address: 4
    name: "Spot cuisine"
    fade_time: 0.7s
```

Rounded times are accepted (`0.7s` for 707 ms, within 5%). If a device belongs to two groups that set different values for the same option, the configuration is rejected: set it on one group or on the device.

## Home Assistant actions: native UP / DOWN

```yaml
api:
  custom_services: true   # required (or set `api_actions: false` under `dali:`)
```

The bus registers two actions, `esphome.<node>_dali_up` and `esphome.<node>_dali_down`, each with one `target` field: the entity's name or object_id (`salon`, `Salon`, `dali_4`).

- Each call sends **one** native `UP` / `DOWN` frame (a 200 ms fade at the ballast's `fade_rate`). On an off device, `UP` becomes `ON AND STEP UP`, which switches it on at its min level. `DOWN` stops at the min level and never switches off.
- About 400 ms after the **last** call, the ESP reads back `QUERY ACTUAL LEVEL` on the devices concerned and publishes the real levels to every affected entity (lights and groups).
- There is no "stop" message to lose: HA repeats the call while the button is held, and dimming stops when the calls stop.

Example: dim while a button is held.

```yaml
# Home Assistant
automation:
  - alias: "Salon – hold to dim up"
    triggers:
      - trigger: state
        entity_id: binary_sensor.salon_button_up
        to: "on"
    actions:
      - repeat:
          while: "{{ is_state('binary_sensor.salon_button_up', 'on') }}"
          sequence:
            - action: esphome.dali_master_dali_up
              data:
                target: salon
            - delay:
                milliseconds: 250
```

## Address assignment

Set with `initialize_addresses` (discovery must be enabled):

| Value | Behaviour |
|---|---|
| `false` (default) | Discover existing short addresses only |
| `true` / `unassigned` | Also assign short addresses to devices that have none |
| `all` | **Factory-style reset**: re-randomize and reassign every device to free slots (0,1,2…, skipping YAML-reserved addresses) |

What happens at boot:

1. **Scan** (`false` and `unassigned`): each short address 0-63 is queried. Devices that already have an address are found this way, in about 5 s whatever their number. Nothing is written to them.
2. **Search** (`unassigned` and `all`), IEC 62386-102:
   1. INITIALISE: only devices without a short address (`unassigned`), or every device (`all`)
   2. RANDOMISE, then wait for the new random addresses
   3. Binary search (SEARCHADDR + COMPARE). Several devices answer COMPARE at once, so a garbled reply counts as YES
   4. QUERY SHORT ADDRESS: the device found must answer, otherwise the search is done again
   5. PROGRAM SHORT ADDRESS + VERIFY (RANDOMISE again if several devices share a random address)
   6. WITHDRAW, and back to 3 until no device answers

The search takes about 3.5 s per device to address and blocks the boot meanwhile: the node only joins the network once it is over. With `unassigned`, that only happens when a new device is on the bus; later boots only run the scan. Two devices found at the same short address during the scan are also separated by the search.

The search gives up, and the boot goes on, when the bus does not behave: replies that contradict each other, a device that ignores WITHDRAW or does not confirm its address. Addresses already assigned are kept, so the next boot carries on with the remaining devices.

Discovery runs before the API is connected, so its log lines only show on the serial port. Its outcome is repeated in the configuration dump, which Home Assistant shows when it connects to the logs:

```
[C][dali]:   Discovery result: ok (13.4 s)
[C][dali]:   Devices found: 13
[C][dali]:   Short addresses assigned: 3
```

**Warning:** `initialize_addresses: all` rewrites every short address on the bus each boot. Use once to clean up a messy bus, then set `false` or `unassigned`.

## Home Assistant migration

Firmware that used long-address entity IDs (`dali_a1b2c3`) will register **new** entities after upgrading. Delete the old orphaned entities in Home Assistant once the new `dali_0` … `dali_N` entities are verified.
