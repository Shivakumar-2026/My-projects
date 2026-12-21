# ESP32 + STM32 Protocol Descriptor System

## Flow Chart: ESP32 Main Loop

```mermaid
flowchart TD
    %% Styles
    classDef process fill:#E8F5E9,stroke:#1B5E20,stroke-width:2px
    classDef decision fill:#FFF3E0,stroke:#E65100,stroke-width:2px
    classDef action fill:#BBDEFB,stroke:#0D47A1,stroke-width:2px
    classDef standby fill:#E0E0E0,stroke:#616161,stroke-width:1px

    Start([Power On / Reset]) 
    setup() --> STM32_UART_Init
    STM32_UART_Init --> Pull_Descriptor[waitForStm32WifiCredentials:<br/>descriptor delivers SSID/password]
    Pull_Descriptor --> WiFi_Connect
    WiFi_Connect --> NTP_Sync
    NTP_Sync --> LittleFS_Mount
    LittleFS_Mount --> AWS_TLS_Init[Configure Root CA]
    
    %% Main loop starts
    classDef mainLoop fill:#E8F5E9,stroke:#1B5E20,stroke-width:2px
    
    Main_Loop[beginless loop()] 
    %% Check STM32 UID readiness
    g_protocolReady{Descriptor Received?}
    
    g_protocolReady -->|No| Deferred_AWS[Skip AWS connect,<br/>wait for descriptor]
    g_protocolReady -->|Yes| AWS_Ready[AWS identity ready]
    
    %% Serial command task (C/D)
    Serial_Poll{Serial Available?}
    Serial_Poll -->|'C'| dumpCredentialsToSerial()
    Serial_Poll -->|'D'| deleteStoredCredentials()
    
    %% WiFi status check
    wifiUp{(WiFi.status == WL_CONNECTED)}
    wifiUp -->|Yes| AWS_Reconnect_Check
    wifiUp -->|No| WiFi_Retry
    
    AWS_Reconnect_Check{(millis - lastAwsAttempt >= AWS_RETRY_INTERVAL)}
    AWS_Reconnect_Check -->|Yes| tryConnectAWS[ensureAwsReady() → client.connect()]
    AWS_Reconnect_Check -->|No| standby
    
    %% MQTT loop
    client.loop{client.connected()}
    client.loop -->|Yes| Ensure_Subscription
    client.loop -->|No| standby
    
    Ensure_Subscription{commandTopicSubscribed}
    Ensure_Subscription -->|No| subscribeCommandTopic
    Ensure_Subscription -->|Yes| standby
    
    %% Publish data
    publishData{Publish telemetry/heartbeat/config}
    publishData --> publishPendingConfig
    
    %% Scheduled RTC
    sendScheduledRTC{06:00 / 18:00}
    sendScheduledRTC -->|Time| sendRTCToSTM32
    
    %% Delay
    delay10[delay(10ms)]
    delay10 --> Main_Loop
    
    %% Sub-graphs for clarity
    subgraph ESP32_Reception
        direction LR
        descriptor_rx[descriptor_rx_process(byte)]:::process
        chunk_assembly[Assemble 0x09 chunks]<br/>CRC validate<br/>TLV unpacking:::process]
        protocol_ready[g_protocolReady = true<br/>applyDescriptorRuntime()]:::process]
        topic_expansion[refreshTopics():<br/>{id} → deviceId]:::process]
    end
    
    subgraph Telemetry_Publish
        direction LR
        pkt_parser[parse UART frame using<br/>descriptor sizes/offsets]:::process]
        utc_stamp[stampUtcTimestamp(payload,<br/>FRAME_TELEMETRY)]:::process]
        mqtt_publish[client.publish(topic,<br/>payload, length, false)]:::action]
        ack_sent[send ACK to STM32 (0x04)]:::action]
    end
    
    %% Connections
    Main_Loop --> g_protocolReady
    g_protocolReady --> descriptor_rx
    descriptor_rx --> chunk_assembly
    chunk_assembly --> protocol_ready
    protocol_ready --> topic_expansion
    
    Main_Loop --> wifiUp
    wifiUp --> Serial_Poll
    Serial_Poll --> wifiUp
    
    Main_Loop --> client.loop
    client.loop --> Ensure_Subscription
    Ensure_Subscription --> publishData
    publishData --> pkt_parser
    pkt_parser --> utc_stamp
    utc_stamp --> mqtt_publish
    mqtt_publish --> ack_sent
    
    Main_Loop --> sendScheduledRTC
```

## Document: STM32 → ESP32 Packet and Topic Flow

### 1. STM32 Side: Building and Sending the Descriptor

**File**: `C:\Users\shiva\OneDrive\Documents\Aqua_feeder_v2.3\App\Src\ProtocolConfig.c`

The STM32 is the "source of truth" — it builds a TLV (Type-Length-Value) descriptor blob and sends it in chunked `0x09` frames over `huart6` at 115200 baud.

#### Descriptor Frame Format
```
[0x09][2+chunkLen][totalChunks][chunkIndex][chunkBytes...][0x0D][0x0A]
```

**Key code: `ProtocolConfig_BuildBlob()`** (line ~120)
```c
uint16_t ProtocolConfig_BuildBlob(uint8_t *out, uint16_t maxLen)
{
    uint16_t pos = 5U;                          // start after 'P','C',schema
    // Header: magic "PC" + schema version + placeholder for total length
    out[0] = (uint8_t)'P';
    out[1] = (uint8_t)'C';
    out[2] = (uint8_t)PROTOCOL_SCHEMA_VERSION;  // = 1
    
    // ... populate TLVs for:
    //   • Telemetry UID (offset 0, 12 bytes)
    //   • UTC timestamp (offset 15)
    //   • Heartbeat UID/UTC
    //   • Config UID/UTC/ver/restart
    //   • Cloud command length 34, UTC @ offset 12
    //   • RTC 6 bytes
    //   • Status 3 bytes
    //   • ESP ACK 2 bytes
    //   • Device info, pellet duties, NTP/TZ, timings
    // CRC16/CCITT-FALSE appended at end
    
    return pos;  // bytes written
}
```

**Key code: Chunk transmission** (line ~286+)
```c
// Send descriptor in one or more 0x09 frames
frame[0] = PROTOCOL_DESCRIPTOR_CMD;   // 0x09
frame[1] = (uint8_t)(2U + dataLen);   // payload length
frame[2] = (uint8_t)totalChunks;      // total number of chunks
frame[3] = (uint8_t)chunkIndex;       // this chunk index
memcpy(&frame[4], &blob[offset], dataLen);
// CR/LF
frame[2U + dataLen] = 0x0D;
frame[3U + dataLen] = 0x0A;
stm32Write(frame, (size_t)(dataLen + 6U), 100U);  // timeout 100ms
```

**STM32 frame sizes/offsets** (from `ProtocolConfig.h`):
| Field | Offset | Size | Notes |
|-------|--------|------|-------|
| Telemetry UID | 0 | 12 bytes | Device ID (hex from STM32 UID) |
| UTC timestamp | 15 | 6 bytes | YY MM DD hh mm ss |
| Cloud command data | 12 | 34 bytes | START/PAUSE/STOP, pellet sizes, food qty |
| RTC | varies | 6 bytes | HH MM SS DD MM YY |
| Heartbeat UID | 0 | 12 bytes | Same as telemetry UID |

**STM32 UART transmission function** (`stm32Write` in `AquaFeederV1.ino` line ~490):
```c
static void stm32Write(const uint8_t *data, size_t length)
{
    if (stm32TxLock != nullptr) {
        if (xSemaphoreTake(stm32TxLock, portMAX_DELAY) != pdTRUE) return;
        STM32.write(data, length);
        STM32.flush();
        xSemaphoreGive(stm32TxLock);
        return;
    }
    STM32.write(data, length);
    STM32.flush();
}
```

#### Boot Sequence: Descriptor First
1. ESP32 sends `0x07` handshake (wifi/cloud/RSSI) → STM32 answers with chunked `0x09` descriptor
2. `Telemetry_RequestDescriptor()` sets `g_protocol_tx_pending = 1`
3. `Telemetry_SendPendingConfig()` sends descriptor **before** boot config
4. First valid ESP32 frame after reset wakes TelemetryTask to release queued descriptor

---

### 2. ESP32 Side: Receiving and Using the Descriptor

**File**: `C:\Users\shiva\OneDrive\Documents\Arduino\AquaFeederV1\AquaFeederV1.ino` + `Descriptor.h/.cpp`

#### Descriptor Chunk Reception
**RX frame format**: `09 <2+chunkLen> <total> <index> <chunk> 0D 0A`

**Key function: `descriptor_rx_process()`** (line ~4050)
```c
void descriptor_rx_process(uint8_t byte)
{
    if (descriptor_rx_state == 0U) {          // idle
        if (byte == UART_CMD_DESCRIPTOR) {    // 0x09
            descriptor_rx_packet[0] = byte;
            descriptor_rx_state = 1U;         // expect totalChunks
        }
        return;
    }

    if (descriptor_rx_state == 1U) {          // expect totalChunks
        uint16_t total = (uint16_t)(4U + byte); // 4 header bytes + totalChunks
        if ((byte < 3U) || (total > sizeof(descriptor_rx_packet))) {
            descriptor_rx_state = 0U; return;
        }
        descriptor_rx_packet[1] = byte;
        descriptor_rx_state = 2U;             // receiving chunks
        descriptor_rx_index = 2U;             // start at chunk data
        return;
    }

    if (descriptor_rx_state == 2U) {          // receiving chunk data
        uint16_t total = (uint16_t)(4U + descriptor_rx_packet[1]);
        if (descriptor_rx_index < total) {
            descriptor_rx_packet[descriptor_rx_index++] = byte;
        }
        if (descriptor_rx_index >= total) {     // chunk complete
            descriptor_rx_state = 0U;
            descriptor_rx_index = 0U;
            // Validate CR/LF terminator
            if ((descriptor_rx_packet[total-2] != 0x0D) ||
                (descriptor_rx_packet[total-1] != 0x0A)) {
                Serial.println("Invalid descriptor chunk terminator");
                return;
            }
            // Hand off to parser/validator
            if (descriptor_handle_chunk(&descriptor_rx_packet[2],
                                        descriptor_rx_packet[1])) {
                Serial.println("Protocol descriptor accepted");
                applyDescriptorRuntime();  // topics, NTP, timings
            }
        }
    }
}
```

**Key function: `descriptor_handle_chunk()`** (`Descriptor.cpp`):
- Assembles full descriptor from all chunks
- Validates CRC16/CCITT-FALSE
- Unpacks TLV records into `g_protocol.ProtocolConfig` struct
- Populates `FrameSpec` entries: `cmd`, `dataLen`, `tailLen`, `uidOffset`, `utcOffset`, `verOffset`, `restartOffset`
- Sets `g_protocolReady = true`

#### Frame Parsing Uses Descriptor Offsets
After descriptor is accepted, all telemetry/heartbeat/config/RTC/ACK parsing uses descriptor-owned sizes/offsets:

**Key macros** (`AquaFeederV1.ino` lines ~277-287):
```c
static uint8_t frame_cmd(FrameId id, uint8_t fallback)
{
    return g_protocolReady ? g_protocol.frames[id].cmd : fallback;
}

static uint8_t frame_data_len(FrameId id, uint8_t fallback)
{
    return g_protocolReady ? g_protocol.frames[id].dataLen : fallback;
}

static uint8_t frame_tail_len(FrameId id, uint8_t fallback)
{
    return g_protocolReady ? g_protocol.frames[id].tailLen : fallback;
}
```

**Telemetry publishing** (line ~3336+):
```c
const uint8_t telemetryDataLen  = frame_data_len(FRAME_TELEMETRY, STM32_TELEMETRY_DATA_SIZE);
// telemetryTotal = 2 + dataLen + tailLen (CR/LF)
const uint16_t telemetryTotal   = (uint16_t)(2U + telemetryDataLen + telemetryTailLen);

// In publishData() byte-by-byte parser:
// - Validates packet[1] == telemetryDataLen (expected length)
// - Copies payload bytes at correct offsets per descriptor
// - Calls stampUtcTimestamp(awsPayload, FRAME_TELEMETRY)
// - Publishes to AWS_IOT_PUBLISH_TOPIC
```

#### Topic Expansion from Descriptor
**Key function: `refreshTopics()`** (line ~943)
```c
void refreshTopics()
{
    topicsReady = false;
    if (!g_protocolReady || (deviceId[0] == '\0')) return;

    bool ok = true;
    ok = ok && descriptor_build_topic(TOPIC_TELEMETRY, deviceId,
                                      AWS_IOT_PUBLISH_TOPIC,
                                      sizeof(AWS_IOT_PUBLISH_TOPIC));
    ok = ok && descriptor_build_topic(TOPIC_COMMAND, deviceId,
                                      AWS_IOT_SUBSCRIBE_TOPIC,
                                      sizeof(AWS_IOT_SUBSCRIBE_TOPIC));
    ok = ok && descriptor_build_topic(TOPIC_COMMAND_ACK, deviceId,
                                      AWS_IOT_RESPONSE_TOPIC,
                                      sizeof(AWS_IOT_RESPONSE_TOPIC));
    ok = ok && descriptor_build_topic(TOPIC_HEARTBEAT, deviceId,
                                      AWS_IOT_HEARTBEAT_TOPIC,
                                      sizeof(AWS_IOT_HEARTBEAT_TOPIC));
    ok = ok && descriptor_build_topic(TOPIC_CONFIG, deviceId,
                                      AWS_IOT_CONFIG_TOPIC,
                                      sizeof(AWS_IOT_CONFIG_TOPIC));

    if (!ok) return;
    topicsReady = true;

    // Resubscribe if command topic changed
    if (strcmp(oldSubscribe, AWS_IOT_SUBSCRIBE_TOPIC) != 0) {
        commandTopicSubscribed = false;
    }
}
```

**Topic template format** (from `ProtocolConfig.h` line ~52-56):
```
#define PROTOCOL_TOPIC_TELEMETRY    "aquafarm/v1/feeder/{id}/telemetry"
#define PROTOCOL_TOPIC_COMMAND      "aquafarm/v1/feeder/{id}/command"
#define PROTOCOL_TOPIC_COMMAND_ACK  "aquafarm/v1/feeder/{id}/command/response"
#define PROTOCOL_TOPIC_HEARTBEAT    "aquafarm/v1/feeder/{id}/heartbeat"
#define PROTOCOL_TOPIC_CONFIG       "aquafarm/v1/feeder/{id}/config"
```

The `{id}` placeholder is replaced with the device ID derived from the STM32 UID (12 bytes → hex string like `SHIVA_TEST_DEVICE`).

#### NTP/Timezone from Descriptor
**Key function: `applyDescriptorRuntime()`** (line ~993)
```c
void applyDescriptorRuntime()
{
    if (!g_protocolReady) return;

    uint16_t generation = descriptor_generation();
    if (generation == appliedDescriptorGeneration) return;  // already applied

    appliedDescriptorGeneration = generation;
    refreshTopics();

    // Apply NTP servers and timezone from descriptor
    configTzTime(g_protocol.tz, g_protocol.ntp1, g_protocol.ntp2);

    // Adjust MQTT buffer size based on max frame data length
    uint16_t maxPayload = 0U;
    for (uint8_t i = 0; i < FRAME_COUNT; i++) {
        if (g_protocol.frames[i].dataLen > maxPayload)
            maxPayload = g_protocol.frames[i].dataLen;
    }
    if ((uint16_t)(maxPayload + 128U) > 1024U)
        client.setBufferSize((uint16_t)(maxPayload + 128U));

    // Log accepted descriptor details
    Serial.println("==============================================");
    Serial.println("STM32 PROTOCOL DESCRIPTOR ACCEPTED");
    Serial.print("Schema version: "); Serial.println(g_protocol.version);
    Serial.print("UID size: "); Serial.println(g_protocol.uidSize);
    // ... print frame lengths, NTP, timezone
    Serial.println("==============================================");
}
```

#### UTC Timestamp Stamping
**Key function: `stampUtcTimestamp()`** (line ~2342, modified to accept `FrameId`):
```c
static bool stampUtcTimestamp(uint8_t *payload, FrameId frameId)
{
    if (!g_protocolReady ||
        (g_protocol.frames[frameId].utcOffset == 0xFFU)) {
        return false;   // UTC field not defined in descriptor
    }

    time_t epoch = time(nullptr);
    struct tm utc;
    if (epoch < 1600000000L || gmtime_r(&epoch, &utc) == nullptr) return false;

    // Write at descriptor-defined offset (not fixed at 15 anymore)
    uint8_t *p = payload + g_protocol.frames[frameId].utcOffset;
    p[0] = 0x00;                           // year high byte (always 0)
    p[1] = (uint8_t)(utc.tm_year % 100);  // years since 2000
    p[2] = (uint8_t)(utc.tm_mon + 1);     // month 1-12
    p[3] = (uint8_t)utc.tm_mday;          // day 1-31
    p[4] = (uint8_t)utc.tm_hour;          // hour 0-23
    p[5] = (uint8_t)utc.tm_min;           // minute 0-59
    p[6] = (uint8_t)utc.tm_sec;           // second 0-59

    return true;
}
```

### 3. End-to-End Flow Summary

```
STM32 (Source of Truth)
│
├─ Builds TLV descriptor blob (ProtocolConfig.c)
│  ├─ Header: 'P','C',schema version 1
│  ├─ TLVs: UID, UTC, config, heartbeat, cloud cmd, RTC, status, device info
│  ├─ CRC16/CCITT-FALSE at end
│  └─ Sends in chunked 0x09 frames: [0x09][2+len][total][index][data][0D 0A]
│
└─ ESP32 receives → assembles → validates CRC → unpacks TLVs
   │
   ├─ Sets g_protocolReady = true
   ├─ refreshTopics(): builds MQTT topics from templates + deviceId
   ├─ applyDescriptorRuntime(): NTP/timezone, buffer size
   └─ All subsequent frames parsed using descriptor offsets/sizes
   │
   └─ Telemetry/heartbeat/config published to:
       • aquafarm/v1/feeder/{deviceId}/telemetry
       • aquafarm/v1/feeder/{deviceId}/heartbeat
       • aquafarm/v1/feeder/{deviceId}/config
       • aquafarm/v1/feeder/{deviceId}/command/response  (ACKs)
```

### 4. Code Reference Summary

| Purpose | STM32 File/Line | ESP32 File/Line |
|---------|-----------------|-----------------|
| Build descriptor blob | `ProtocolConfig.c:120-300` | — |
| Send 0x09 chunks on UART6 | `ProtocolConfig.c:286-302` | — |
| Frame sizes/offsets | `ProtocolConfig.h:44-68` | `Descriptor.h:46-56` (FrameSpec) |
| Receive & assemble chunks | — | `AquaFeederV1.ino:4050-4110` (descriptor_rx_process) |
| CRC + TLV validation | — | `Descriptor.cpp` (descriptor_handle_chunk) |
| Set g_protocolReady | — | `Descriptor.cpp` (end of valid descriptor) |
| Topic template expansion | — | `AquaFeederV1.ino:943-1010` (refreshTopics) |
| NTP/timezone from descriptor | — | `AquaFeederV1.ino:993-1030` (applyDescriptorRuntime) |
| Frame parsing (dataLen/tailLen) | — | `AquaFeederV1.ino:277-287` (frame_* macros) |
| UTC stamping at descriptor offset | — | `AquaFeederV1.ino:2342` (stampUtcTimestamp with FrameId) |
| Config publishing to AWS_IOT_CONFIG_TOPIC | — | `AquaFeederV1.ino:3824+` (publishData) |
| C/D credential commands | — | `AquaFeederV1.ino:4439-4497` (serialCommandTask) |
| Provisioning flow (claim→fleet) | — | `AquaFeederV1.ino:1504-1900` (configureTlsClaim/provisionDevice) |

### 5. Key Integration Points

1. **Descriptor command `0x09`** avoids collision with existing `0x08` = `UART_CMD_COMMAND_ACK` on both sides. (The USB host→STM32 provisioning command also reuses `0x09`; it is accepted only on the USB CDC parser, so it never collides with the STM32→ESP32 descriptor or the ESP32 parser.)
2. **STM32 owns all frame sizes/offsets** — ESP32 must read them from the descriptor
3. **Topics use `{id}` → deviceId** from STM32 UID (12 bytes → hex string)
4. **NTP/timezone exclusively from descriptor** — fallback only until first descriptor arrives
5. **Config publishes to `AWS_IOT_CONFIG_TOPIC`** using descriptor command/length/tail and config field offsets
6. **Handshake (`0x07`) triggers descriptor re-request** on every ESP32 state change, so reconnecting ESP32 re-learns protocol without STM32 reset
7. **C/D serial commands** now provide full credential dump/re-provisioning (ported from `AWS_MQTT_1`)

---

## File Generation

This document has been saved as:
- `C:\Users\shiva\OneDrive\Documents\Aqua_feeder_v2.3\ESP32_STM32_Protocol_Descriptor.md`

You can convert this Markdown file to PDF using:
- Microsoft Word (paste and export as PDF)
- Online Markdown-to-PDF converters
- VS Code: `Markdown PDF` extension
- Command line: `pandoc ESP32_STM32_Protocol_Descriptor.md -o ESP32_STM32_Protocol_Descriptor.pdf`