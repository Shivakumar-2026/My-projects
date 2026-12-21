# STM32 → ESP32 Dynamic Topic & Packet Guide

**Projects:** `Aqua_feeder_v2.3` (STM32) and `AquaFeederV1` (ESP32)
**Purpose:** Explain how the STM32 owns the topic names and packet definitions, how it
sends them to the ESP32 in the protocol descriptor, how it sends the actual data
packets, and how the ESP32 publishes them to AWS without knowing them in advance.
**Rule:** adding a new **publishable** topic or packet is an **STM32-only** change.
**Companion:** `ESP32_STM32_Protocol_Descriptor.md` (ESP32 boot/loop flow); this
document focuses on the extension mechanism and the end-to-end code path.

---

## 1. The big picture

```
        ┌──────────────────────────────┐        UART6 @ 115200       ┌──────────────────────────────┐
        │            STM32             │  09 <len> <total> <idx> ... │            ESP32             │
        │                              │ ──────────────────────────► │                              │
        │  ProtocolConfig_BuildBlob()  │      protocol descriptor    │  Descriptor.cpp              │
        │   - fixed frame table        │                             │   - assembles chunks         │
        │   - fixed topic table        │                             │   - verifies CRC             │
        │   - extension frame  (0x60)  │                             │   - parses TLVs              │
        │   - extension topic  (0x61)  │                             │   - stores in g_protocol     │
        │                              │                             │                              │
        │  TelemetryTask               │   <cmd> <len> <payload> CRLF│  publishData()               │
        │   - HAL_UART_Transmit()      │ ──────────────────────────► │   - one frame assembler      │
        │                              │        actual data frame    │   - lookup cmd+len           │
        │                              │                             │   - processExtraFrame()      │
        │                              │                             │   - client.publish(topic)    │
        └──────────────────────────────┘                             └──────────────┬───────────────┘
                                                                                    │ MQTT / TLS
                                                                                    ▼
                                                                                  AWS IoT
```

* The **STM32 is the single source of truth** for:
  * frame sizes, command bytes and field offsets,
  * MQTT topic templates,
  * NTP servers/timezone,
  * timings.
* The **ESP32 has no hardcoded topic strings and no hardcoded extension packet sizes.**
  It learns them from the descriptor at boot and re-learns them whenever the
  descriptor changes (e.g. after an ESP32 reboot).
* A fixed set of **semantic** frames/topics still exists inside the ESP32 because
  they drive behaviour (ACKs, config handling, handshake, RTC). Everything else
  is handled generically.

---

## 2. UART frame format

Every STM32 → ESP32 frame, including descriptor chunks, uses:

```
[cmd] [len] [len payload bytes] 0x0D 0x0A
```

* `cmd` = command byte.
* `len` = number of payload bytes (not counting `cmd`, `len` or CR/LF).
* `0x0D 0x0A` = terminator, always present.

ESP32 assembler status (after the refactor):
`AquaFeederV1.ino` → `publishData()` (line 3623) consumes the frame from the command
byte through the trailing CR/LF **before** handing it to a handler. This is what
prevents a `0x04`-family byte from leaking between parsers.

---

## 3. The protocol descriptor

### 3.1 Descriptor chunk

The descriptor is too big for one UART frame, so it is sent as chunks:

```
0x09  <2+chunkLen>  <totalChunks>  <chunkIndex>  <chunk bytes...>  0x0D 0x0A
```

STM32 builder — `App/Src/ProtocolConfig.c:276`:

```c
void ProtocolConfig_Send(void)
{
    uint8_t blob[PROTOCOL_DESCRIPTOR_MAX];
    uint16_t blobLen;
    uint8_t totalChunks;
    uint8_t chunk;

    blobLen = ProtocolConfig_BuildBlob(blob, (uint16_t)sizeof(blob));
    if (blobLen == 0U) return;

    totalChunks = (uint8_t)((blobLen + PROTOCOL_CHUNK_SIZE - 1U) /
                            PROTOCOL_CHUNK_SIZE);

    for (chunk = 0U; chunk < totalChunks; chunk++)
    {
        uint8_t frame[PROTOCOL_CHUNK_SIZE + 6U];
        uint16_t offset = (uint16_t)chunk * PROTOCOL_CHUNK_SIZE;
        uint16_t dataLen = (uint16_t)(blobLen - offset);

        if (dataLen > PROTOCOL_CHUNK_SIZE) dataLen = PROTOCOL_CHUNK_SIZE;

        frame[0] = PROTOCOL_DESCRIPTOR_CMD;        /* 0x09 */
        frame[1] = (uint8_t)(2U + dataLen);
        frame[2] = totalChunks;
        frame[3] = chunk;
        memcpy(&frame[4], &blob[offset], dataLen);
        frame[4U + dataLen] = 0x0DU;
        frame[5U + dataLen] = 0x0AU;

        (void)HAL_UART_Transmit(&huart6, frame,
                                (uint16_t)(dataLen + 6U), 100U);
    }
}
```

ESP32 chunk receiver — `Descriptor.cpp` (`descriptor_rx_process`) and
`descriptor_handle_chunk()` reassemble the chunks, check the `0D 0A` terminator,
then verify `totalLen` and the CRC16/CCITT-FALSE before accepting the blob.

### 3.2 Blob layout

```
'P' 'C' <schema> <totalLenHi> <totalLenLo>
  TLV  TLV  TLV ...
  <CRC16 hi> <CRC16 lo>
```

Each TLV is:

```
[type:1] [valueLen:1] [value:valueLen]
```

`ProtocolConfig_BuildBlob()` — `App/Src/ProtocolConfig.c` — emits, in order:

| TLV | Meaning |
|-----|---------|
| `0x01` | protocol/descriptor version |
| `0x02` | UID size |
| `0x10..0x16` | the 7 fixed frame records |
| `0x20..0x24` | the 5 fixed topic templates |
| `0x60` | **extension frame** (0..8 records) |
| `0x61` | **extension topic** (0..8 records) |
| `0x30/0x31` | NTP server 1 / 2 |
| `0x32` | timezone |
| `0x40` | timings (ACK timeout, AWS retry, descriptor retry, RTC hours) |
| `0x50` | device info (hardware, firmware) |
| `0x70` | **Wi-Fi SSID** (from STM32) |
| `0x71` | **Wi-Fi password** (from STM32; empty = open network) |
| — | CRC16 (last two bytes) |

### 3.3 Fixed frame record (`0x10..0x16`)

Built by `make_frame_record()` — `App/Src/ProtocolConfig.c:106`:

```c
static void make_frame_record(uint8_t *rec, uint8_t cmd, uint8_t dataLen,
                              uint8_t uidOffset, uint8_t utcOffset,
                              uint8_t verOffset, uint8_t restartOffset)
{
    rec[0] = cmd;
    rec[1] = dataLen;
    rec[2] = 2U;      /* CR/LF */
    rec[3] = uidOffset;
    rec[4] = utcOffset;
    rec[5] = verOffset;
    rec[6] = restartOffset;
    rec[7] = 0U;      /* reserved */
}
```

ESP32 counterpart — `Descriptor.h` `struct FrameSpec`:

```c
struct FrameSpec
{
    uint8_t cmd;
    uint8_t dataLen;
    uint8_t tailLen;
    uint8_t uidOffset;      /* 0xFF = field not present */
    uint8_t utcOffset;
    uint8_t verOffset;
    uint8_t restartOffset;
    uint8_t reserved;
};
```

Example (telemetry) — `ProtocolConfig.c:150`:

```c
make_frame_record(tmp, (uint8_t)UART_CMD_TELEMETRY,
                  (uint8_t)TELEMETRY_DATA_SIZE,
                  0U, 15U, 40U, 0xFFU);
pos = blob_put(out, pos, maxLen, PROTO_FRAME_TELEMETRY, tmp, 8U);
```

---

### 3.4 Wi-Fi credentials (`0x70` SSID / `0x71` password)

The ESP32 no longer owns its network settings. The STM32 defines them in
`App/Inc/ProtocolConfig.h`:

```c
#define PROTOCOL_WIFI_SSID          "GUEST_VEIP20011"
#define PROTOCOL_WIFI_PASSWORD      "42196631"
```

and emits them as two extra TLVs at the end of `ProtocolConfig_BuildBlob()`:

```c
pos = blob_put(out, pos, maxLen, PROTO_WIFI_SSID,
               PROTOCOL_WIFI_SSID, (uint16_t)strlen(PROTOCOL_WIFI_SSID));
pos = blob_put(out, pos, maxLen, PROTO_WIFI_PASSWORD,
               PROTOCOL_WIFI_PASSWORD, (uint16_t)strlen(PROTOCOL_WIFI_PASSWORD));
```

* SSID: 1..32 bytes; password: 0..63 bytes. Literals that exceed these are a
  compile error (`proto_wifi_ssid_size_check` / `proto_wifi_pass_size_check`).
* Over-long records make the ESP32 reject the whole descriptor.

**Boot order on the ESP32** (`setup()`):

1. UART + mutex init, `WiFi.mode(WIFI_STA)`.
2. `waitForStm32WifiCredentials(10000)` sends the handshake, runs `publishData()`
   and waits for the descriptor. The handshake carries `rssi = -128`, which is
   the STM32's cue to send the descriptor.
3. `applyDescriptorRuntime()` → `applyWifiCredentialsFromDescriptor()` saves the
   credentials to NVS and calls `WiFi.begin(ssid, password)` only if they changed.
4. `connectWiFiWithScan()` uses the STM32 credentials (skipping the 5 s "press S"
   scan prompt) and only falls back to NVS / the scan menu if the STM32 is
   silent or the connection fails.
5. `Secrets.h` no longer defines `WIFI_SSID` / `WIFI_PASSWORD`.

**Runtime provisioning over STM32 USB (no reflash, no reboot):**

The STM32 also accepts a USB-CDC command to replace the stored SSID/password:

```
09 <LEN> <ssidLen> <SSID bytes> <password bytes> 0D 0A
```

* `LEN = 1 + ssidLen + passLen` (max `1 + 32 + 63 = 96`, so the frame is at most
  100 bytes; `RX_BUFFER_SIZE` is 128 to fit it).
* SSID: 1..32 bytes; password: 0..63 bytes (empty = open network).
* Both fields must be printable ASCII (`0x20..0x7E`); CR/LF/NUL are rejected.
* The command is accepted only on the USB CDC port, not from RS485 or the ESP32.
* On success the STM32 writes the pair to EEPROM (SSID at `0x0040`, password at
  `0x0060`, both NUL-terminated), reads it back to verify, updates the RAM copy,
  and calls `Telemetry_RequestDescriptor()`. `TelemetryTask` sends a fresh
  descriptor to the ESP32, whose `applyDescriptorRuntime()` sees changed Wi-Fi
  TLVs and reconnects live. There is no STM32 reboot and no ESP32 reflash.
* At boot `ProtocolConfig_InitWifiCredentials()` loads the EEPROM pair; if no
  valid SSID is stored it falls back to the compile-time `PROTOCOL_WIFI_*`
  constants above.
* Example host script (pyserial):

```python
import serial
port = serial.Serial("COM5", 115200, timeout=1)  # STM32 USB CDC port
ssid = b"GUEST_VEIP20011"
password = b"42196631"
payload = bytes([len(ssid)]) + ssid + password
frame = bytes([0x09, len(payload)]) + payload + b"\r\n"
port.write(frame)
# Expected log on the STM32 console:
#   Wi-Fi credentials saved over USB: SSID 15 bytes, password 8 bytes
#   Wi-Fi password is set
# and on the ESP32 console: descriptor accepted + reconnect to the new network
```

**Changing the password by reflash (compile-time fallback) also still works:**

1. Edit `PROTOCOL_WIFI_SSID` / `PROTOCOL_WIFI_PASSWORD` in `ProtocolConfig.h`.
2. Rebuild and flash the STM32 (USB).
3. The STM32 re-sends a changed descriptor; the running ESP32 accepts it in
   `loop()`, `applyWifiCredentialsFromDescriptor()` detects the new values,
   drops the old link and joins the new network. No ESP32 rebuild/reflash.

Because the descriptor blob includes these strings, a changed password changes
the CRC and is accepted even though every other field is identical. An
unchanged descriptor is still ignored by the identical-blob check in
`descriptor_handle_chunk()`.

> If the new password is mistyped, the ESP32 falls into its scan menu. Correct
> it with the USB command above (or the constant + reflash); the new descriptor
> is pushed live, and power-cycle the ESP32 if it is still sitting in the scan
> prompt. The password crosses the internal UART in clear text, so treat the
> STM32 image and EEPROM as sensitive.

Open networks: set `PROTOCOL_WIFI_PASSWORD` to `""` (record length 0 is allowed;
the SSID must be non-empty and a password without an SSID is rejected).

---

## 4. How a topic name travels from STM32 to ESP32

### Step 1 — STM32 declares the template

`App/Inc/ProtocolConfig.h:64`:

```c
/*
 * Topic templates. The ESP32 replaces "{id}" with the UID-derived device ID,
 * so one STM32 image serves every unit. Keep exactly one "{id}" per template.
 */
#define PROTOCOL_TOPIC_TELEMETRY    "aquafarm/v1/feeder/{id}/telemetry"
#define PROTOCOL_TOPIC_COMMAND      "aquafarm/v1/feeder/{id}/command"
#define PROTOCOL_TOPIC_COMMAND_ACK  "aquafarm/v1/feeder/{id}/command/response"
#define PROTOCOL_TOPIC_HEARTBEAT    "aquafarm/v1/feeder/{id}/heartbeat"
#define PROTOCOL_TOPIC_CONFIG       "aquafarm/v1/feeder/{id}/config"
```

For a **new** topic, this is where the template is defined. It is never typed
into the ESP32 source.

### Step 2 — STM32 puts it in the blob

Fixed topics — `App/Src/ProtocolConfig.c:197`:

```c
pos = blob_put(out, pos, maxLen, PROTO_TOPIC_TELEMETRY,
               PROTOCOL_TOPIC_TELEMETRY,
               (uint16_t)strlen(PROTOCOL_TOPIC_TELEMETRY));
if (pos == 0U) return 0U;
```

Extension topics are emitted as TLV `0x61`. Value layout:

| Byte | Field |
|------|-------|
| 0 | `topicId` (1..255, unique among extensions) |
| 1..N | template bytes, **no** NUL terminator |

```c
/* 0x61 extra topic: [topicId][template bytes...] */
extTopic[0] = (uint8_t)PROTOCOL_ADDON_TOPIC_ID;
memcpy(&extTopic[1], PROTOCOL_TOPIC_ADDON, strlen(PROTOCOL_TOPIC_ADDON));
pos = blob_put(out, pos, maxLen, PROTO_EXTRA_TOPIC,
               extTopic,
               (uint16_t)(1U + strlen(PROTOCOL_TOPIC_ADDON)));
if (pos == 0U) return 0U;
```

> The extension insertion point is marked in `ProtocolConfig.c:222` with the
> comment **"Extension records (0x60 frame / 0x61 topic) go here."**

### Step 3 — ESP32 parses the topic TLV

`Descriptor.cpp:251`:

```c
else if ((type == EXTRA_TOPIC_TLV) && (recLen >= 2U) &&
         (recLen <= MAX_TOPIC_LEN))
{
    if (tmp.extraTopicCount >= MAX_EXTRA_TOPICS) return false;

    uint8_t id = value[0];
    for (uint8_t k = 0; k < tmp.extraTopicCount; k++)
    {
        if (tmp.extraTopics[k].id == id) return false;   /* duplicate id */
    }

    tmp.extraTopics[tmp.extraTopicCount].id = id;
    copy_string(tmp.extraTopics[tmp.extraTopicCount].topic,
                MAX_TOPIC_LEN, &value[1], (uint16_t)(recLen - 1U));
    tmp.extraTopicCount++;
}
```

Stored in — `Descriptor.h:82`:

```c
struct ExtraTopic
{
    uint8_t id;
    char topic[MAX_TOPIC_LEN];   /* template, e.g. aquafarm/.../{id}/addon */
};
```

and in `struct ProtocolConfig` (`Descriptor.h:124`):

```c
uint8_t extraTopicCount;
ExtraTopic extraTopics[MAX_EXTRA_TOPICS];
uint8_t extraFrameCount;
ExtraFrame extraFrames[MAX_EXTRA_FRAMES];
```

### Step 4 — ESP32 expands `{id}` only when publishing

`Descriptor.cpp:512`:

```c
bool descriptor_build_extra_topic(uint8_t topicId, const char *deviceId,
                                  char *out, size_t outSize)
{
    if (!g_protocolReady) return false;

    for (uint8_t i = 0; i < g_protocol.extraTopicCount; i++)
    {
        if (g_protocol.extraTopics[i].id == topicId)
        {
            return build_topic_from_template(g_protocol.extraTopics[i].topic,
                                             deviceId, out, outSize);
        }
    }

    return false;
}
```

`build_topic_from_template()` finds `{id}`, replaces it with `deviceId`
(the STM32 UID hex string), and copies the rest.

**Result:** the topic name exists on the STM32 only; the ESP32 stores the
template and substitutes `{id}` with the real device ID.

---

## 5. How a data packet travels from STM32 to ESP32 to AWS

### Step 1 — STM32 declares the frame (TLV `0x60`)

Value layout (10 bytes):

| Byte | Field | Meaning |
|------|-------|---------|
| 0 | `cmd` | UART command byte for this frame |
| 1 | `dataLen` | payload bytes (1..200) |
| 2 | `tailLen` | trailing bytes; always 2 for CRLF |
| 3 | `uidOffset` | offset of 12-byte UID inside payload, or `0xFF` |
| 4 | `utcOffset` | offset of 7-byte UTC stamp, or `0xFF` |
| 5 | `verOffset` | offset of firmware version, or `0xFF` |
| 6 | `restartOffset` | offset of restart reason, or `0xFF` |
| 7 | `reserved` | 0 |
| 8 | `topicId` | extension topic id to publish to |
| 9 | `flags` | bit 0 = `PUBLISH` |

```c
tmp[0] = (uint8_t)UART_CMD_ADDON;
tmp[1] = (uint8_t)PROTOCOL_ADDON_DATA_SIZE;   /* 10 */
tmp[2] = 2U;                                   /* CR/LF */
tmp[3] = 0xFFU;                                /* no UID field */
tmp[4] = 0xFFU;                                /* no UTC field */
tmp[5] = 0xFFU;                                /* no version field */
tmp[6] = 0xFFU;                                /* no restart field */
tmp[7] = 0U;
tmp[8] = (uint8_t)PROTOCOL_ADDON_TOPIC_ID;
tmp[9] = (uint8_t)PROTOCOL_EXTRA_FRAME_FLAG_PUBLISH;
pos = blob_put(out, pos, maxLen, PROTO_EXTRA_FRAME, tmp, 10U);
if (pos == 0U) return 0U;
```

ESP32 counterpart — `Descriptor.h:89`:

```c
struct ExtraFrame
{
    uint8_t cmd;
    uint8_t dataLen;
    uint8_t tailLen;
    uint8_t uidOffset;
    uint8_t utcOffset;
    uint8_t verOffset;
    uint8_t restartOffset;
    uint8_t reserved;
    uint8_t topicId;
    uint8_t flags;
};
```

### Step 2 — STM32 sends the real frame on UART6

Only `TelemetryTask` is allowed to transmit on UART6 (it also sends telemetry,
heartbeat, descriptor and config). Pattern — `App/Src/Telemetry_task.c:1136`:

```c
Telemetry_BuildPacket(packet);

if (HAL_UART_Transmit(&huart6, packet, TELEMETRY_PACKET_SIZE, 100U) != HAL_OK) {
    ULOG_ERROR("Telemetry TX failed");
    continue;
}
```

A new extension sender follows the same shape:

```c
void Telemetry_SendAddonFrame(const uint8_t *data10)
{
    uint8_t frame[2U + PROTOCOL_ADDON_DATA_SIZE + 2U];   /* 14 bytes */

    if (data10 == NULL) return;

    frame[0] = (uint8_t)UART_CMD_ADDON;
    frame[1] = (uint8_t)PROTOCOL_ADDON_DATA_SIZE;
    memcpy(&frame[2], data10, PROTOCOL_ADDON_DATA_SIZE);
    frame[2U + PROTOCOL_ADDON_DATA_SIZE] = 0x0DU;
    frame[3U + PROTOCOL_ADDON_DATA_SIZE] = 0x0AU;

    (void)HAL_UART_Transmit(&huart6, frame, (uint16_t)sizeof(frame), 100U);
}
```

Wire bytes for the 10-byte example:

```
0A 0A <10 payload bytes> 0D 0A        (14 bytes total)
```

### Step 3 — ESP32 assembler accepts any declared extension command

`AquaFeederV1.ino` → `publishData()`:

```c
if ((byteReceived == UART_CMD_DESCRIPTOR) ||
    (byteReceived == UART_CMD_COMMAND_ACK) ||
    (byteReceived == telemetryCmd) ||
    descriptor_extra_cmd_known(byteReceived))       /* <-- extension command */
{
    rxCmd = byteReceived;
    packet[0] = byteReceived;
    rxState = 1U;
}
```

Length validation:

```c
else if (rxCmd == telemetryCmd)
{
    valid = (rxLen == telemetryDataLen) ||
            (rxLen == configDataLen) ||
            (rxLen == hbDataLen) ||
            (descriptor_find_extra_frame(rxCmd, rxLen) != nullptr);
}
else
{
    /* Any other command is valid only if the descriptor declared it. */
    valid = (descriptor_find_extra_frame(rxCmd, rxLen) != nullptr);
}
```

### Step 4 — ESP32 watches for the CR/LF terminator, then dispatches

```c
if ((packet[rxTotal - 2U] != 0x0D) ||
    (packet[rxTotal - 1U] != 0x0A))
{
    Serial.printf("Invalid frame terminator (cmd 0x%02X len %u)\r\n",
                  rxCmd, (unsigned)rxLen);
    continue;
}
```

Dispatch tail (`AquaFeederV1.ino`, `publishData()`):

```c
else
{
    /* Generic extension frame declared by the STM32 descriptor. */
    const ExtraFrame *extra = descriptor_find_extra_frame(rxCmd, rxLen);
    if (extra != nullptr)
    {
        processExtraFrame(packet, extra);
    }
}
```

### Step 5 — ESP32 publishes generically

`AquaFeederV1.ino:3548`:

```c
static void processExtraFrame(uint8_t *packet, const ExtraFrame *frame)
{
    if (!g_protocolReady || (frame == nullptr) || (frame->dataLen == 0U) ||
        (frame->dataLen > 200U))
    {
        return;
    }

    const uint8_t dataLen = frame->dataLen;

    /* Optional: learn the device id from this frame if the STM32 said where. */
    if (!stm32UidReady && (frame->uidOffset != 0xFFU) &&
        (((uint16_t)frame->uidOffset + DEVICE_UID_SIZE) <= dataLen) &&
        !initializeDeviceId(&packet[2U + frame->uidOffset]))
    {
        Serial.println("Extension frame UID initialization failed");
        return;
    }

    if ((frame->flags & EXTRA_FRAME_FLAG_PUBLISH) == 0U)
    {
        return;
    }

    uint8_t payload[200];
    memcpy(payload, &packet[2], dataLen);

    /* Optional: stamp UTC if the STM32 gave a UTC offset. */
    if (frame->utcOffset != 0xFFU)
    {
        (void)stampUtcTimestampAt(payload, frame->utcOffset);
    }

    char topic[MAX_TOPIC_LEN];
    if (!descriptor_build_extra_topic(frame->topicId, deviceId,
                                      topic, sizeof(topic)))
    {
        Serial.printf("Extension topic id %u not buildable - frame dropped\r\n",
                      (unsigned)frame->topicId);
        return;
    }

    print_mqtt_push(topic, payload, dataLen);

    if (client.connected() && stm32UidReady)
    {
        if (client.publish(topic, payload, dataLen, false))
            Serial.println("Extension frame published to AWS");
        else
            Serial.println("Extension frame AWS publish failed");
    }
    else
    {
        Serial.println("AWS not connected - extension frame not published");
    }
}
```

So the ESP32 never saw the topic name or the payload layout in its own source:
it found the frame definition by `(cmd, len)`, found the topic template by
`topicId`, expanded `{id}`, and called `client.publish()`.

---

## 6. Worked example: add a new topic and a 10-byte packet

> The addon example was removed from the tree, but this is the exact recipe to
> recreate it, or to add any future topic/packet.

### 6.1 STM32 — `App/Inc/ProtocolConfig.h`

```c
/* New topic template: exactly one {id}. */
#define PROTOCOL_TOPIC_ADDON        "aquafarm/v1/feeder/{id}/addon"
#define PROTOCOL_ADDON_TOPIC_ID     0x10U      /* unique among extensions */

/* New packet: command + 10-byte payload. */
#define UART_CMD_ADDON              0x0AU      /* must not collide with existing cmds */
#define PROTOCOL_ADDON_DATA_SIZE    10U
```

### 6.2 STM32 — `App/Src/ProtocolConfig.c` (`ProtocolConfig_BuildBlob`)

At the marked extension insertion point:

```c
/* 0x61 extra topic: [topicId][template bytes...] */
extTopic[0] = (uint8_t)PROTOCOL_ADDON_TOPIC_ID;
memcpy(&extTopic[1], PROTOCOL_TOPIC_ADDON, strlen(PROTOCOL_TOPIC_ADDON));
pos = blob_put(out, pos, maxLen, PROTO_EXTRA_TOPIC,
               extTopic,
               (uint16_t)(1U + strlen(PROTOCOL_TOPIC_ADDON)));
if (pos == 0U) return 0U;

/* 0x60 extra frame: cmd, dataLen, tailLen, uidOff, utcOff,
 *                    verOff, restartOff, reserved, topicId, flags */
tmp[0] = (uint8_t)UART_CMD_ADDON;
tmp[1] = (uint8_t)PROTOCOL_ADDON_DATA_SIZE;
tmp[2] = 2U;
tmp[3] = 0xFFU;
tmp[4] = 0xFFU;
tmp[5] = 0xFFU;
tmp[6] = 0xFFU;
tmp[7] = 0U;
tmp[8] = (uint8_t)PROTOCOL_ADDON_TOPIC_ID;
tmp[9] = (uint8_t)PROTOCOL_EXTRA_FRAME_FLAG_PUBLISH;
pos = blob_put(out, pos, maxLen, PROTO_EXTRA_FRAME, tmp, 10U);
if (pos == 0U) return 0U;
```

Add the locals used above:

```c
uint8_t tmp[10];
uint8_t extTopic[sizeof(PROTOCOL_TOPIC_ADDON)];
```

### 6.3 STM32 — `App/Src/Telemetry_task.c`

Add the sender shown in §5 Step 2 and call it from `TelemetryTask` (the only
UART6 transmitter) when the event you want to report occurs.

### 6.4 ESP32

**No firmware change.** The existing extension parser, assembler and
`processExtraFrame()` already cover it.

### 6.5 AWS IoT policy (deployment step)

The device certificate must be allowed to publish to the new topic. The gateway
policy in `iot_policy.json` / `AWS_IOT_POLICY.md` lists explicit topic ARNs, so
add the new topic there and re-attach the policy:

```json
"arn:aws:iot:us-east-1:<account>:topic/aquafarm/v1/feeder/${iot:Connection.Thing.Attributes[device_id]}/addon"
```

Without this, `client.publish()` fails at the broker even though the UART path is
correct. Wildcard publish (`.../feeder/+/...`) is not used for safety.

---

## 7. Validation rules the ESP32 enforces

From `Descriptor.cpp`:

| Rule | Limit |
|------|-------|
| Descriptor size | ≤ 512 bytes (`MAX_DESCRIPTOR`) |
| Descriptor chunk | 60 payload bytes (`PROTOCOL_CHUNK_SIZE`) |
| Extra topics per descriptor | ≤ 8 (`MAX_EXTRA_TOPICS`) |
| Extra frames per descriptor | ≤ 8 (`MAX_EXTRA_FRAMES`) |
| Topic template length | 1..95 chars |
| Topic placeholders | exactly one `{id}` |
| Topic ids | unique among extras |
| Frame `cmd` | non-zero |
| Frame `dataLen` | 1..200 |
| Frame `tailLen` | 0..8 (use 2 for CRLF) |
| `uidOffset` | `0xFF` or `< dataLen` (needs 12 bytes) |
| `utcOffset` | `0xFF` or `utcOffset + 7 ≤ dataLen` |
| `verOffset` | `0xFF` or `verOffset + 4 ≤ dataLen` |
| `restartOffset` | `0xFF` or `< dataLen` |
| `flags` | only bit 0 (`PUBLISH`) is defined |
| `topicId` | must exist when `PUBLISH` is set |
| `(cmd, dataLen)` | must be unique vs fixed frames and other extras |

The firmware prints the counts after accepting a descriptor
(`AquaFeederV1.ino:1180`):

```
Extension topics=1 frames=1
```

---

## 8. When the ESP32 code *does* still need a change

The generic path covers **STM32 → ESP32 → AWS publishing**. ESP32 code is still
required when the new feature involves ESP32-side behaviour:

* the ESP32 must send an **ACK** back to the STM32 (telemetry/heartbeat style),
* the ESP32 must **act** on the data (control command, schedule change),
* a new **cloud → device** topic the ESP32 must subscribe to and forward to the
  STM32,
* data the ESP32 generates itself and sends to the STM32.

For those, add behaviour code in `AquaFeederV1.ino` (and, if it is a new fixed
semantic frame, bump `FRAME_COUNT` in `Descriptor.h`).

---

## 9. Backward compatibility and rollout

* An **older ESP32** (before the `0x60`/`0x61` support) **ignores unknown TLVs**
  and still accepts the descriptor, because the fixed 7 frames / 5 topics are
  still present. So the STM32 can be updated first.
* A **new ESP32** also accepts an **old STM32** descriptor: extension counts are
  simply 0.
* Reflashing both together is still the safest option.

---

## 10. Quick troubleshooting

| Serial message | Meaning |
|----------------|---------|
| `Protocol descriptor accepted` | Blob CRC and validation passed. |
| `Extension topics=... frames=...` | Extension records parsed. |
| `Extension frame published to AWS` | Generic publish succeeded. |
| `Extension topic id N not buildable - frame dropped` | Frame references a topic id not present/wrong template. |
| `Invalid frame terminator (cmd 0x.. len ..)` | A byte was lost/corrupted on the wire; frame discarded. |
| `Invalid telemetry length` | Should no longer occur — the single assembler owns frames by `cmd+len`. |

---

## 11. File reference map

| Concern | STM32 | ESP32 |
|---------|-------|-------|
| Topic templates | `App/Inc/ProtocolConfig.h:64` | — |
| Extension constants | `App/Inc/ProtocolConfig.h:56` | `Descriptor.h:26` |
| Descriptor TLV IDs | `App/Src/ProtocolConfig.c:39` | `Descriptor.cpp` parser |
| Fixed frame builder | `App/Src/ProtocolConfig.c:106` | `Descriptor.h` `FrameSpec` |
| Topic TLV emission | `App/Src/ProtocolConfig.c:197` | `Descriptor.cpp:251` |
| Extension insertion point | `App/Src/ProtocolConfig.c:222` | `Descriptor.cpp:251` (0x61), `:273` (0x60) |
| Blob send / chunks | `App/Src/ProtocolConfig.c:276` | `Descriptor.cpp` `descriptor_rx_process` |
| Frame TX | `App/Src/Telemetry_task.c:1146` | — |
| Frame RX assembler | — | `AquaFeederV1.ino:3623` `publishData()` |
| Generic publish | — | `AquaFeederV1.ino:3548` `processExtraFrame()` |
| Extension lookup | — | `Descriptor.cpp:532` `descriptor_find_extra_frame()` |
| Extension topic build | — | `Descriptor.cpp:512` `descriptor_build_extra_topic()` |

---

## 12. Adding a new topic/packet — checklist

- [ ] Add topic template (`{id}` exactly once) in `ProtocolConfig.h`.
- [ ] Choose a unique extra `topicId`.
- [ ] Choose a UART `cmd` and `dataLen` that do not collide with fixed frames.
- [ ] Add the `0x61` topic record in `ProtocolConfig_BuildBlob()`.
- [ ] Add the `0x60` frame record in `ProtocolConfig_BuildBlob()`.
- [ ] Add a sender in `Telemetry_task.c` and call it from `TelemetryTask`.
- [ ] Allow the new topic in the AWS IoT policy (see §6.5).
- [ ] Rebuild STM32 only. ESP32 firmware rebuild is **not** needed.
- [ ] Confirm the ESP32 banner shows the expected extension counts and the frame
      appears as `Extension frame published to AWS`.
