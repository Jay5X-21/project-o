/* stream_proto.h — UDP wire format for the camera stream.
 *
 * Each JPEG frame is split into chunks of at most STREAM_CHUNK_PAYLOAD bytes.
 * Every UDP datagram carries one stream_hdr_t followed by one chunk, so the
 * receiver can reassemble frames that arrive out of order and drop frames
 * that lose a chunk (a lost frame is replaced by the next one ~33 ms later,
 * which is better than stalling a TCP stream while the drone is moving).
 *
 * All fields are little-endian. The receiver must use the same layout:
 * ros_workspace/src/camera_bridge/camera_bridge/stream_receiver.py
 */
#pragma once

#include <stdint.h>

#define STREAM_MAGIC    0x4D41434FUL   /* "OCAM" read as little-endian bytes */
#define STREAM_VERSION  1

/* 1500 B Wi-Fi MTU − 20 B IPv4 − 8 B UDP = 1472 B max datagram payload
 * without IP fragmentation. 44 B header + 1400 B chunk = 1444 B. */
#define STREAM_CHUNK_PAYLOAD 1400

#define STREAM_FLAG_GRAYSCALE 0x01     /* sensor produced a grayscale JPEG */

typedef struct __attribute__((packed)) {
    uint32_t magic;          /* STREAM_MAGIC */
    uint8_t  version;        /* STREAM_VERSION */
    uint8_t  device_id;      /* drone ID, lets one receiver serve several drones */
    uint8_t  flags;          /* STREAM_FLAG_* */
    uint8_t  quality;        /* JPEG quality used for this frame (lower = better) */
    uint32_t frame_id;       /* increments per sent frame */
    uint32_t frame_len;      /* total JPEG bytes in the frame */
    uint32_t chunk_offset;   /* byte offset of this chunk in the frame */
    uint16_t chunk_index;
    uint16_t chunk_count;
    uint64_t capture_us;     /* esp_timer time at start of frame capture (VSYNC) */
    uint32_t tx_delay_us;    /* this datagram's send time − capture_us */
    uint16_t width;
    uint16_t height;
    int8_t   rssi;           /* Wi-Fi RSSI in dBm, 0 = unknown */
    uint8_t  reserved;
    uint16_t session;        /* random per boot; receiver resets on change */
} stream_hdr_t;

_Static_assert(sizeof(stream_hdr_t) == 44, "stream_hdr_t layout changed: update the receiver");
