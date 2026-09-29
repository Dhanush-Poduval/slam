#ifndef SERIAL_HPP
#define SERIAL_HPP

#include <boost/asio.hpp>
#include <cmath>
#include <cobs.h>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdint.h>

using namespace boost::asio;

namespace serial {

enum Error : uint8_t {
  WriteSuccess = 0,
  ReadSuccess,
  CobsEncodeError,
  CobsDecodeError,
  AsioWriteError,
  AsioReadError,
  CrcError
};

uint32_t crc32_ieee(const uint8_t *data, size_t len);

uint32_t crc32_ieee_update(uint32_t crc, const uint8_t *data, size_t len);

/* The CRC of a wire struct covers every byte before its crc field. That is
   not sizeof(msg) - sizeof(crc): the two agree for tarzan_msg (12 bytes, crc
   at 8) and differ for geodetic_msg (40 bytes, crc at 32, four bytes of
   padding after it), where the subtraction folds the crc field itself into
   what it covers. The sim bridge computes it this way; the Nucleo firmware
   has to as well, and serial_test says so when it does not. */
template <typename msg_type> uint32_t crc_of(const msg_type &msg) {
  return crc32_ieee(reinterpret_cast<const uint8_t *>(&msg),
                    offsetof(msg_type, crc));
}

/* Writes a whole COBS frame, blocking until every byte has gone out. */
Error writeFrame(serial_port *serial, const uint8_t msg[], size_t MSG_LEN);

template <typename msgType>
Error write_msg(serial_port *serial, const msgType &msg, size_t MSG_LEN) {

  uint8_t buffer[MSG_LEN];

  if (auto result =
          cobs_encode(reinterpret_cast<void *>(buffer), MSG_LEN,
                      reinterpret_cast<const void *>(&msg), sizeof(msgType));
      result.status != COBS_ENCODE_OK) {
    return Error::CobsEncodeError;
  }

  buffer[MSG_LEN - 1] = 0x00;

  return writeFrame(serial, buffer, MSG_LEN);
}

/* Fills read_buffer with the newest complete MSG_LEN frame, delimiter
   included. Blocks until one is available or the port times out. */
Error readFrame(serial_port *serial, uint8_t *read_buffer, size_t MSG_LEN);

/* Reads the newest well-formed frame and COBS-decodes it. It does NOT verify
   the CRC: the Tarzan computes its base_station_msg CRC over the struct
   *including its own crc field* (drive/src/main.c: crc32_ieee over
   sizeof(base_station_msg) - sizeof(uint32_t), which still covers offset
   24..27), so the value on the wire cannot be reproduced by a receiver -- the
   firmware's own scripts/gps.py disables the check for the same reason.
   Corruption is caught downstream instead: a mangled frame decodes to
   nonsense lat/lon that tarzan::has_fix() rejects on range, which is what
   filtered the one bad frame per burst in the live bring-up. */
template <typename msg_type>
Error read_msg(serial_port *serial, msg_type *buffer, size_t MSG_LEN) {

  uint8_t read_buffer[MSG_LEN];
  if (Error err = readFrame(serial, read_buffer, MSG_LEN);
      err != Error::ReadSuccess) {
    return err;
  }

  if (auto result = cobs_decode(reinterpret_cast<void *>(buffer), MSG_LEN - 2,
                                reinterpret_cast<const void *>(read_buffer),
                                MSG_LEN - 1);
      result.status != COBS_DECODE_OK) {
    return Error::CobsDecodeError;
  }

  return Error::ReadSuccess;
}

void close(serial_port *serial);

serial_port *open(io_context &io, const std::string port,
                  unsigned int baudrate);

const char *get_error(enum Error err);
}; // namespace serial

namespace tarzan {

/* The GPS/heading the rest of mario reasons about: plain degrees and metres.
   This is the *logical* fix -- get_local_goal(), plan() and has_fix() all use
   it. The wire never carries doubles (see base_station_msg below); localize/
   plan convert into this with from_wire(). */
struct geodetic {
  double lat;
  double lon;
  double alt;
  double head;
};

/* The GPS packet exactly as the Tarzan sends it -- github.com/dagaayush1205/
   Tarzan, drive/src/main.c:
     struct gps_data { int64 latitude; int64 longitude;
                       int32 altitude; int32 bearing; };
     struct base_station_msg { gps_data data; uint32 crc; };
   latitude/longitude are DEGREES * 1e9 (int64), altitude is millimetres, and
   bearing is u-blox headMot in DEGREES * 1e5. 32 bytes on the wire (crc at
   offset 24, four bytes of tail padding), COBS-framed with a 0x00 delimiter.
   The crc is not verifiable here (see read_msg). Confirmed live 2026-09-29:
   these fields decode to 12.8212 N, 80.0383 E at SRM KTR. */
struct base_station_msg {
  int64_t latitude;
  int64_t longitude;
  int32_t altitude;
  int32_t bearing;
  uint32_t crc;
};

/* Wire fix -> logical fix. The scale factors are the firmware's; if the
   firmware team changes them, this is the one place to follow. bearing is
   heading of *motion* (u-blox headMot), valid only while the rover is moving
   -- stationary it is stale, the same limitation the compass note in
   KNOWN_ISSUES already carries. */
inline geodetic from_wire(const base_station_msg &m) {
  geodetic g;
  g.lat = static_cast<double>(m.latitude) / 1e9;   // deg * 1e9 -> deg
  g.lon = static_cast<double>(m.longitude) / 1e9;
  g.alt = static_cast<double>(m.altitude) / 1000.0; // mm -> m
  g.head = static_cast<double>(m.bearing) / 1e5;    // deg * 1e5 -> deg
  return g;
}

/* Whether a fix carries a position worth navigating on. The Tarzan streams
   before the receiver has a lock -- zeros, typically -- and plan() used to
   take whatever came: a goal ten thousand kilometres away, clamped to one hop
   in a meaningless direction, and driven. (0, 0) is a real place in the Gulf
   of Guinea that no course is at, so it counts as no fix, along with anything
   non-finite or outside the range a latitude or longitude can have. A frame
   the wire mangled also lands here as out-of-range and is dropped. */
inline bool has_fix(const struct geodetic &g) {
  return std::isfinite(g.lat) && std::isfinite(g.lon) &&
         std::isfinite(g.head) && std::abs(g.lat) <= 90.0 &&
         std::abs(g.lon) <= 180.0 && !(g.lat == 0.0 && g.lon == 0.0);
}

/* msg for Tarzan msg */
struct DiffDriveTwist {
  float linear_x;
  float angular_z;
};

struct tarzan_msg {
  struct DiffDriveTwist cmd;
  uint32_t crc;
};

/* The wire layout is whatever the compiler makes of these structs, on both
   ends. tarzan_msg (two floats + uint32) is 12 bytes. base_station_msg is
   32: two int64 (8-aligned) then two int32 then the uint32 crc at offset 24,
   with four bytes of tail padding to the int64 alignment -- which is exactly
   what the Tarzan firmware's own struct produces and sends. Pinned so a
   change to either struct, or a build that packs them, fails here rather than
   as garbage fixes on the rover. */
static_assert(sizeof(tarzan_msg) == 12, "tarzan_msg wire layout changed");
static_assert(sizeof(base_station_msg) == 32, "base_station_msg wire layout changed");
static_assert(offsetof(base_station_msg, crc) == 24, "base_station_msg crc moved");

constexpr size_t TARZAN_MSG_LEN = sizeof(tarzan_msg) + 2; // tarzan message len
constexpr size_t GEODETIC_MSG_LEN =
    sizeof(base_station_msg) + 2; // base-station (GPS) message len -> 34

// construct tarzan message
struct tarzan_msg get_tarzan_msg(float linear_x, float angular_z);

}; // namespace tarzan
#endif
