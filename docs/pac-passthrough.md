# PAC passthrough (dual UART)

The ESP can sit **between the heat pump and an existing CN105 controller** (for example a wired thermostat). Normally Home Assistant (through the ESP) controls the heat pump. If Home Assistant becomes unavailable, the ESP hands the bus to the original controller so the unit keeps working. When Home Assistant returns, the ESP takes control back and resynchronises.

> [!NOTE]
> In the code and in the YAML option names, **PAC** is the second UART and the **upstream controller** connected to it. The *heat pump* is on the normal `uart_id`.

- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Configuration](#configuration)
- [Complete example](#complete-example)
- [Behavior in detail](#behavior-in-detail)
- [Entities](#entities)
- [Logging and troubleshooting](#logging-and-troubleshooting)
- [Limitations](#limitations)
- [Implementation notes](#implementation-notes)

## How it works

```
                 ┌──────────────────────────┐
 Upstream        │          ESP32           │        Heat pump
 controller ◄───►│ PAC_UART        HP_UART  │◄───►    (indoor unit)
 (CN105 master)  │                          │         CN105
                 └──────────────────────────┘
```

The ESP always owns the heat pump session. It runs in one of two modes:

| | Normal mode | Passthrough mode |
| --- | --- | --- |
| Who controls the heat pump | Home Assistant, through the ESP | The upstream controller |
| ESP polls the heat pump | Yes | No |
| Upstream controller sees | A virtual heat pump answered from the ESP's cache | The real heat pump, relayed frame by frame |
| Upstream SET commands | Acknowledged but **ignored** | Forwarded to the heat pump (function SETs can be blocked, see `pac_block_functions_set`) |
| Commands from Home Assistant | Applied | Ignored |
| Remote temperature from Home Assistant | Sent to the heat pump | Still sent, and takes priority over the controller's own (see [Remote temperature](#remote-temperature)) |
| Home Assistant entities | Updated | Updated from the heat pump’s replies to the controller’s requests |

> [!NOTE]
> `pac_block_functions_set` only affects passthrough. In normal mode every SET, including function SETs, is acknowledged and ignored, and function GETs (`0x20`, `0x22`) are answered from the cache once the function settings have been read (see the cache table).

```mermaid
stateDiagram-v2
    [*] --> Normal
    Normal --> Passthrough: switch forced on OR HA unavailable for pac_passthrough_timeout
    Passthrough --> Normal: switch off AND HA available for 5 s
```

## Hardware

The PAC UART is a second, independent CN105 serial port. Wire it the same way as the heat pump side:

- CN105 is 5 V logic and ESP32 pins are 3.3 V, so the PAC side needs its own level shifter channels.
- TX and RX must be crossed: ESP TX goes to the controller's RX, and ESP RX goes to the controller's TX.
- The two UARTs must use **different pins**. Configuration validation rejects shared pins.
- Both UARTs must be configured with `baud_rate: 2400`. The component sets 8 data bits, even parity and 1 stop bit on both ports automatically.

> [!IMPORTANT]
> This feature only changes the *data* path. Check the power arrangement for your controller and heat pump yourself; nothing in the firmware affects it.

The feature is **ESP32 only**. ESP8266 configurations fail validation if `uart_pac` is set.

> [!TIP]
> For a ready-made build with an M5Stack Atom Lite and a small interposer PCB, including Gerbers, a parts list and assembly steps, see [PAC passthrough hardware: Atom Lite interposer board](pac-passthrough-hardware-atom-lite.md).
> The same board can also be built without the controller side (U2, R2 and J3) for a lower-cost, single-port interface when you do not need passthrough.

## Configuration

All options live under the `cn105` climate platform. Everything except `uart_pac` is optional, and every other option **requires `uart_pac`**.

| Option | Type | Default | Description |
| --- | --- | --- | --- |
| `uart_pac` | UART id | none (feature off) | The UART connected to the upstream controller. Must differ from `uart_id` and must not share pins with it. |
| `pac_passthrough_timeout` | time | `60s` | How long Home Assistant must be unavailable before passthrough starts automatically. `never` disables automatic passthrough (the switch still works). |
| `ha_heartbeat_source` | text_sensor id | none | A `homeassistant` text sensor whose updates count as "Home Assistant is alive". See [Home Assistant availability](#home-assistant-availability). |
| `ha_heartbeat_timeout` | time | `2min` when a source is set | Maximum time between heartbeat updates. Requires `ha_heartbeat_source`. |
| `pac_passthrough_switch` | switch | none | Forces passthrough on. Optimistic. Starts off at boot unless its `restore_mode` says otherwise (for example `RESTORE_DEFAULT_OFF` to keep the last state across reboots). |
| `pac_disconnect_switch` | switch | none | When on, the ESP ignores every frame from the upstream controller in both modes, so the controller sees a dead bus. Optimistic. Starts off at boot unless its `restore_mode` says otherwise (for example `RESTORE_DEFAULT_OFF`). |
| `pac_passthrough_sensor` | binary_sensor | none | Reports whether passthrough is currently active. |
| `pac_block_functions_set` | bool | `false` | In passthrough, acknowledge and drop function setting SETs (`0x1F`, `0x21`) from the controller instead of forwarding them. Function GETs (`0x20`, `0x22`) are always forwarded. Has no effect in normal mode, where all SETs are already ignored. |


### Validation rules

| Error | Cause |
| --- | --- |
| `'<option>' requires 'uart_pac'` | One of the PAC options is set without `uart_pac`. |
| `'ha_heartbeat_timeout' requires 'ha_heartbeat_source'` | A timeout with nothing to time. |
| `'uart_pac' must reference a different UART than 'uart_id'` | Both options point at the same UART. |
| `'uart_pac' shares pin(s) [...] with 'uart_id'` | The two UARTs overlap on a TX or RX pin. |
| `'uart_pac' requires either the 'api' or 'mqtt' component to be enabled.` | `uart_pac` is set without either `api` or `mqtt` |

## Complete example

### ESPHome

```yaml
uart:
  - id: HP_UART              # to the heat pump
    baud_rate: 2400
    tx_pin: GPIO21
    rx_pin: GPIO25
  - id: PAC_UART             # to the upstream controller
    baud_rate: 2400
    tx_pin: GPIO19
    rx_pin: GPIO22

# Receives a value from Home Assistant that changes on a fixed schedule.
text_sensor:
  - platform: homeassistant
    id: ha_heartbeat_source
    entity_id: sensor.esphome_heartbeat
    internal: true

climate:
  - platform: cn105
    id: hp
    name: Climate Control
    uart_id: HP_UART
    uart_pac: PAC_UART
    pac_passthrough_timeout: 60s
    ha_heartbeat_source: ha_heartbeat_source
    ha_heartbeat_timeout: 2min
    pac_block_functions_set: true   # optional, default false
    pac_passthrough_switch:
      name: PAC Passthrough
      # restore_mode: RESTORE_DEFAULT_OFF   # optional, default ALWAYS_OFF
    pac_disconnect_switch:
      name: PAC Disconnect
      # restore_mode: RESTORE_DEFAULT_OFF   # optional, default ALWAYS_OFF
    pac_passthrough_sensor:
      name: PAC Passthrough Active
```

### Home Assistant heartbeat source

Home Assistant only pushes an entity's state to the ESP when it **changes**, so the heartbeat entity has to change on its own schedule. A trigger-based template sensor does that:

```yaml
# Home Assistant configuration.yaml
template:
  - trigger:
      - trigger: time_pattern
        seconds: "/30"
    sensor:
      - name: ESPHome heartbeat
        unique_id: esphome_heartbeat
        state: "{{ now().timestamp() | int }}"
```

If you would rather not write a template, any entity that ticks regularly works. The built-in Time & Date integration's `sensor.time` changes once a minute; in that case use `ha_heartbeat_timeout` of 3 minutes or more.

> [!WARNING]
> Do **not** use an ESP-side `template` text sensor as the source, and do not add filters or lambdas that re-publish or replace the value on a timer. Those make the ESP generate the very events the heartbeat is supposed to observe, so a dead Home Assistant would still look alive.

Choose `ha_heartbeat_timeout` as at least three times the entity's tick period, so one missed update does not flip the state.

## Behavior in detail

### Normal mode

The ESP polls the heat pump as usual. The upstream controller talks to a virtual heat pump:

| Controller sends | ESP does |
| --- | --- |
| `CONNECT` (`0x5A` or `0x5B`) | Replies locally `0x7A` or `0x7B`, respectively. The `0x7B` response is cached from the heat pump and sent to the PAC. Never forwarded. |
| Info request (`0x42`) | Replies with the last cached heat pump response for that request code, **if it is at most 30 s old** (function settings have no age limit). Otherwise stays silent, so the controller never receives stale data. |
| SET (`0x41`) | Replies with an acknowledgement and **ignores the change**. The decoded fields are written to the log at DEBUG level. |
| Anything else | Ignored. |

Frames with a bad checksum, or with the wrong header bytes, are dropped.

The cache holds one slot of up to 32 bytes each for each of the eight polled codes; other codes are never cached. It is filled by the ESP's own polling, so only codes the ESP actually polls can be answered:

| Code | Content | Answerable when |
| --- | --- | --- |
| `0x02` | Settings | Always |
| `0x03` | Room temperature | Always |
| `0x04` | Error info | Always |
| `0x06` | Status | Always |
| `0x09` | Standby / sub-modes | Always |
| `0x42` | HVAC options | Only if an air purifier, night mode or circulator entity is configured |
| `0x20`, `0x22` | Function settings | Once read: by `hardware_settings` polling (default every 24 h), the functions get button, or a controller read relayed during passthrough. No age limit, since function settings rarely change and the ESP re-reads them after its own changes. A part is dropped from the cache when a function SET for it is written, by the ESP or forwarded from the controller, until it is read again |

> [!NOTE]
> Changes made on the upstream controller in normal mode are **discarded**. The controller will read the previous values back from the cache and its display will revert. This is intentional: Home Assistant is the only controller until passthrough starts.

### Entering and leaving passthrough

The decision runs on every loop pass:

```
if switch_forced:                    passthrough
elif passthrough active:             stay until HA has been available for >= 5 s
else:                                enter when auto enabled AND HA unavailable for >= pac_passthrough_timeout
```

- **Automatic start:** `pac_passthrough_timeout` is measured from the moment Home Assistant became unavailable. If Home Assistant has never been available since boot, it is measured from boot.
- **Quiet moment:** the ESP only switches *into* passthrough when no poll cycle is running, no HA-originated change (including a hardware setting) is waiting to be sent, and no request is waiting for a heat pump reply. If any of those is false, it waits and re-checks.
- **Return hold-off:** after Home Assistant comes back, passthrough continues for 5 more seconds. This stops a flapping connection from bouncing the bus between masters. Passthrough continues while HA is down.
- **Pending reply:** the ESP only switches *out of* passthrough when no forwarded controller request is waiting for the heat pump's reply, so that reply still reaches the controller and is not mistaken for one of the ESP's own. A forwarded controller request with no reply stops counting after 500 ms; one of the ESP's own requests (for example its remote temperature packet) after 2 s.
- **Switch:** turning the switch **off** releases the forced state, and the automatic rules decide what happens next. If Home Assistant has been available for at least 5 s, passthrough ends immediately. If Home Assistant is unavailable, or only just returned, passthrough continues under the rules above.

Total time before a Home Assistant failure hands over the bus:

| Failure | Time to passthrough |
| --- | --- |
| API connection lost | Time for the API to notice the loss + `pac_passthrough_timeout` |
| Heartbeat stops (connection still up) | `ha_heartbeat_timeout` + `pac_passthrough_timeout` |

**On entry** the ESP discards queued Home Assistant changes and publishes the passthrough sensor. The remote temperature keep-alive keeps running (see [Remote temperature](#remote-temperature)).

**On exit** the ESP:

1. Discards anything queued during passthrough.
2. Clears its memory of the last user vane and temperature, so stale values are not re-sent in the next command.
3. Resets its view of the current settings, which forces a full resync on the next poll so Home Assistant sees whatever the controller changed.
4. Re-reads the function settings (`0x20`, `0x22`) if a controller function SET was forwarded during passthrough.
5. Publishes the passthrough sensor.

### Passthrough mode

- **Relay:** every `SET` and info request from the controller is written unchanged to the heat pump, except:
  - temperature packets while a remote temperature is active (see [Remote temperature](#remote-temperature));
  - function setting SETs (`0x1F`, `0x21`) when `pac_block_functions_set` is `true`. These are acknowledged to the controller, logged at DEBUG, and not forwarded.

  The heat pump's `0x61` (acknowledgement) and `0x62` (data) replies are written back to the controller.
- **One request at a time:** the ESP tracks one outstanding request. A reply is only relayed if it arrives within 500 ms of the forwarded request, so controllers must not pipeline requests. The timeout is shorter than the controller's own retry interval (about 650 ms), so a retry after a lost reply finds the bus free.
- **No polling:** the ESP stops its own poll cycle and does not apply Home Assistant commands. The one thing it still writes to the heat pump is the remote temperature (see [Remote temperature](#remote-temperature)).
- **`CONNECT` is still answered locally** and never forwarded. The PAC connection responses to any installer mode connection request with a cached copy of heat pump installer connection response. If the heat pump doesn't respond to an installer connection, no response is sent to the PAC connection.
- **Commands from Home Assistant** to the climate entity are ignored with a warning, and the entity state is republished so the UI snaps back.
- **Entities update passively** as the controller polls the heat pump. Replies for codes `0x02`, `0x03`, `0x04`, `0x06`, `0x09` and `0x42` are decoded after being relayed. Function setting replies (`0x20`, `0x22`) are relayed but not decoded, so a controller reading them cannot disable the ESP's own `hardware_settings`. Sensors for codes the controller never requests stay stale.

### Disconnect switch

`pac_disconnect_switch` isolates the upstream controller without touching its wiring.

- While on, every frame from the controller is dropped before it is handled. There is no connect reply, no cached info reply, no SET acknowledgement and no forwarding. The controller typically shows a communication error.
- It applies in both modes. It does **not** change when passthrough starts or ends.
- In passthrough, turning it on leaves nobody commanding the heat pump. The ESP does not poll in passthrough, so Home Assistant entities stop updating and the unit keeps its last settings. The remote temperature from Home Assistant is still sent.
- Turning it off needs no resync. The controller reconnects on its next `CONNECT`.
- A heat pump reply to a request forwarded just before the switch was turned on is still relayed once.
- Do not leave it on while Home Assistant is down: nothing will be controlling the unit.

### Health check

While in passthrough the ESP watches the heat pump session:

- A forwarded request with no reply within 500 ms counts as a failure.
- After 3 consecutive failures, or if the session is lost, the ESP reconnects to the heat pump (`Heat pump session lost during PAC passthrough, reconnecting...`).
- Reconnects are at least 15 s apart.
- Passthrough **stays active** during the reconnect. Controller frames are dropped until the heat pump answers the new `CONNECT`.

### Home Assistant availability

Home Assistant counts as **available** only when both of these are true:

1. **Transport:** `api::global_api_server->is_connected()` is true, meaning at least one API client is connected. If the API is not compiled in, `mqtt::global_mqtt_client->is_connected()` is used instead. If both are compiled in, only the API is checked.
2. **Heartbeat:** the last heartbeat is younger than `ha_heartbeat_timeout`. If no timeout is configured, this check always passes.

At boot the heartbeat is treated as fresh, so for roughly the first `ha_heartbeat_timeout` after boot only the transport check applies. After that, a heartbeat must have arrived.

### Remote temperature

Remote temperature works the same way in both modes. Values from Home Assistant are stored, the keep-alive repeats the last value, and `remote_temperature_timeout` clears it if Home Assistant stops updating it, which sends the heat pump back to its internal sensor. Passthrough does not pause any of this.

What passthrough changes is who else may talk to the heat pump, so the ESP keeps sending the remote temperature and gives it priority over the controller's:

| Situation | Temperature the heat pump uses |
| --- | --- |
| Normal mode, no remote temperature | The heat pump's internal sensor. The controller's temperature packets are acknowledged and ignored. |
| Normal mode, remote temperature active | The remote temperature. |
| Passthrough, remote temperature active | The remote temperature. The ESP keeps sending it and **acknowledges the controller's temperature packets without forwarding them**, so they cannot override it. |
| Passthrough, remote temperature timed out or never set | The controller's temperature if it sends one (its packets are forwarded as usual), otherwise the heat pump's internal sensor. |

- The remote temperature is **active** while the last value from Home Assistant is non-zero and has not timed out.
- New values are sent immediately. Otherwise the keep-alive resends the last value every `remote_temperature_keepalive_interval` (default 20 s). With the keep-alive set to `0s`, only new values from Home Assistant are sent, as in normal mode.
- The ESP keeps the controller's last temperature during passthrough, even while its packets are not forwarded.
- When `remote_temperature_timeout` expires during passthrough, the ESP cancels the timeout and the keep-alive and sends a single remote temperature packet to the heat pump:
  - with the controller's last temperature, if it arrived within the last 25 s (the default keep-alive interval plus 5 s; this does not follow `remote_temperature_keepalive_interval`);
  - otherwise "revert to internal sensor".

  Nothing is re-armed until Home Assistant sends a new non-zero value. From that point the controller's temperature packets are forwarded again.
- With `uart_pac` set, when `remote_temperature_timeout` is set to `never`, if HA dies, the last value stays non-zero forever, and the keep-alive keeps re-sending it, so the PAC’s own temperature can never reach the heat pump nor can the heat pump fall back to its internal sensor.
- A controller that never sends temperature packets is unaffected: the remote temperature simply keeps flowing.
- Nothing special happens when passthrough ends. The stored value, or zero if it timed out, is already current.
- Remote temperature packets are only sent when no controller request is waiting for a reply, so replies cannot be mixed up. A packet that has to wait is sent a moment later.

## Entities

| Entity | Option | Notes |
| --- | --- | --- |
| Switch | `pac_passthrough_switch` | On forces passthrough regardless of Home Assistant. Starts off at boot unless `restore_mode` restores it. |
| Switch | `pac_disconnect_switch` | On drops all traffic from the upstream controller, in both normal and passthrough mode. Starts off at boot unless `restore_mode` restores it. |
| Binary sensor | `pac_passthrough_sensor` | On while passthrough is active. Starts off. |

## Logging and troubleshooting

Set `logger: level: DEBUG` to see the decoded controller commands and packet dumps. Relevant tags:

| Tag | Content |
| --- | --- |
| `PAC` | State changes, decoded upstream SET commands, dropped frames |
| `PAC_READ` / `PAC_WRITE` | Raw frames to and from the controller (DEBUG builds only) |
| `PAC_FWD` | Frames forwarded from the controller to the heat pump (passthrough, DEBUG builds only) |
| `PAC_RLY` | Heat pump replies relayed to the controller (passthrough, DEBUG builds only) |

Example of a decoded command in normal mode:

```
[D][PAC]: SET 0x01 from upstream ignored (HA in control): mode=HEAT temp=21.5C fan=AUTO
```

| Message or symptom | Meaning and fix |
| --- | --- |
| `Home Assistant is now unavailable` / `available` | Availability changed. The passthrough timer starts or resets here. |
| `Entering PAC passthrough` / `Leaving PAC passthrough` | Mode changes. |
| Controller never connects | Check TX/RX crossing, level shifting, baud rate (2400) and that the PAC pins are not shared with the heat pump UART. |
| `dropping invalid frame` | Bad checksum or wrong header, usually wiring noise or a wrong baud rate. |
| `no cached reply for 0x.., not answering` | The ESP has not polled that code (see the cache table). |
| `cache for 0x.. is stale, not answering` | The data is older than 30 s, for example during a long poll interval. |
| `dropping upstream frame: heat pump session is down` | The controller spoke during passthrough while the ESP had no heat pump session. |
| `No heat pump reply to forwarded request (n/3)` | A request relayed from the controller got no heat pump reply within 500 ms. The count is of consecutive failures: any relayed reply resets it to 0, so an occasional lost frame never causes a reconnect. After 3 in a row the ESP logs `Heat pump session lost during PAC passthrough, reconnecting...` and reopens the heat pump session. Passthrough stays active during the reconnect, and upstream frames are dropped until the handshake completes. |
| `Heat pump session lost during PAC passthrough, reconnecting...` | Three forwarded requests in a row went unanswered, so the ESP reconnects. Reconnects are at least 15 s apart. If it repeats: check the heat pump UART wiring, then look at the logged request codes with `PAC_FWD` at DEBUG. A controller that keeps polling one code the unit does not support can trigger this. Other codes being answered in between reset the count and prevent it. |
| `Ignoring command: PAC passthrough is active` | Expected: Home Assistant cannot control the unit in passthrough. |
| `Upstream remote temperature ignored: ESP remote temperature .. is active` | Expected: a controller temperature packet was acknowledged but not forwarded because a remote temperature from Home Assistant is active. |
| `swallowing heat pump reply to ESP remote temperature packet` | Expected: the heat pump's acknowledgement of the ESP's own temperature packet was not relayed to the controller. |
| `No remote temperature from Home Assistant: sending the controller's ..` | Expected: Home Assistant's remote temperature timed out or was cleared during passthrough, so the controller's last temperature was sent instead (see [Remote temperature](#remote-temperature)). |
| `No recent controller remote temperature either, reverting to internal sensor` | Expected: Home Assistant's remote temperature timed out or was cleared during passthrough and the controller has not sent one within the last 25 s, so the heat pump goes back to its internal sensor. |
| `Controller changed function settings: re-reading them` | Expected: passthrough ended after a controller function SET was forwarded, so the ESP reads the function settings again. |
| Never enters passthrough | Check that a pending change is not blocking the quiet-moment check, and that `pac_passthrough_timeout` is not `never`. |
| Enters passthrough about a minute after boot | Home Assistant was not available. Check the API connection and the heartbeat entity. |
| Enters passthrough repeatedly | The heartbeat entity is not updating, or `ha_heartbeat_timeout` is shorter than three tick periods. |
| `Upstream functions SET 0x%02X ignored: in passthrough` | Expected when `pac_block_functions_set` is `true`. The SET was acknowledged to the controller and not forwarded. |
| `force disconnect is active, dropping upstream frame` | Expected while `pac_disconnect_switch` is on. Turn it off to let the controller talk again. |

> [!TIP]
> To trace a frame through passthrough, enable `PAC_READ`, `PAC_FWD`, `READ` and `PAC_RLY` at DEBUG. A `PAC_READ` with no `PAC_FWD` was dropped (a nearby `PAC` line gives the reason). A `PAC_FWD` with no `READ` got no heat pump reply. A `READ` with no `PAC_RLY` was not relayed, for example because it was swallowed as the ESP's own remote temperature ack.

## Limitations

- **Controller changes are ignored in normal mode.** The acknowledgement tells the controller its change succeeded, but it did not.
- **Not all info requests are answered** in normal mode (see the cache table).
- **Latency follows the controller’s poll rate.** A controller SET is acked with no state, so HA learns the new value when the controller next reads 0x02. Most wall controllers poll every few seconds.
- **The transport check cannot tell Home Assistant from other API clients.** `is_connected()` is true for any connected API client, so a viewer that is only reading logs makes the API look connected. Configure a heartbeat source if you need to detect "connected but Home Assistant is not really there".
- **Controller temperatures are overridden, not merged.** While a remote temperature is active, the controller's own temperature packets are acknowledged and dropped. If the heat pump does not answer a remote temperature packet sent by the ESP, a controller acknowledgement arriving in the next 2 s can be swallowed instead of relayed. This is rare and heals itself on the next request.
- **The forced passthrough and disconnect switches are not persisted.** Both are off after every reboot unless `restore_mode` is set.
- **A heartbeat source is only a freshness signal.** It proves Home Assistant is pushing state, not that your automations are working.
- **Baud rate and parity of `PAC_UART`** are not validated beyond what the component forces (8E1). Set `baud_rate: 2400` yourself.
- **Forwarded function SETs change the unit's settings.** With `pac_block_functions_set: false` (the default), a controller's function SETs reach the heat pump. The session privilege is the ESP's own (see `installer_mode`), so a standard session may be ignored by the unit. The ESP's own copy of the function settings is not updated by forwarded SETs, so it re-reads them when passthrough ends. Until then, the hardware setting entities in Home Assistant may show the old values.

## Implementation notes

| File | Role |
| --- | --- |
| `climate.py` | Options, validation, and PAC UART configuration |
| `pac_readings.cpp` | PAC frame handling, cache, passthrough state machine, health check (reconnects after repeated unanswered forwards), passthrough response snooping, function SET blocking |
| `cn105_protocol.h` | Pure, unit-tested protocol logic: `build_frame()`, the heartbeat freshness check, the passthrough entry and exit decision, the PAC cache slot mapping, the remote temperature to send during passthrough, and the reconnect decision |
| `frame_parser.h` | Frame assembly, shared by the heat pump and PAC parsers |
| `bus_gate.h` | Tracks the one request waiting for a heat pump reply, so replies are matched to the right sender and lost forwards time out |
| `pac_passthrough_switch.h` | The optimistic forced-passthrough switch |
| `hp_readings.cpp` | Routes heat pump `0x61` and `0x62` frames to the relay or the normal decoders, decodes snooped 0x62 replies |
| `hp_writings.cpp` | Builds the remote temperature packet; in passthrough it is written without the heat pump activity check |
| `climateControls.cpp` | Rejects climate commands while in passthrough |
| `componentEntries.cpp` | Drains the PAC UART and runs the state machine in `loop()`. Expired requests are collected before PAC frames are processed, so lost forwards are counted |
