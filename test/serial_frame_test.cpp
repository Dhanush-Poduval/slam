/* Drives serial::read_msg over a pty pair, the way the Tarzan feeds mario, and
 * checks tarzan::from_wire and tarzan::has_fix. The Tarzan's GPS packet is
 * base_station_msg: int64 lat/lon (degrees * 1e9), int32 alt (mm) / bearing
 * (deg * 1e5), uint32 crc, COBS-framed. Its crc is computed over its own crc
 * field so it is not verifiable (see read_msg) -- this exercises decode +
 * conversion + validity, which is what actually gates navigation.
 */

#include "serial.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <pty.h>
#include <string>
#include <thread>
#include <unistd.h>

static int g_failures = 0;
static void check(bool ok, const std::string &what) {
  std::printf("    [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
  if (!ok) g_failures++;
}

/* Build a wire packet for a fix given in degrees, the way the firmware would:
   degrees * 1e9 into the int64 fields. crc is filled the firmware's way (over
   the struct minus its crc) -- unverified on read, present for realism. */
static tarzan::base_station_msg wire_of(double lat_deg, double lon_deg,
                                        double alt_m, double head_deg) {
  tarzan::base_station_msg m{};
  m.latitude = (int64_t)llround(lat_deg * 1e9);
  m.longitude = (int64_t)llround(lon_deg * 1e9);
  m.altitude = (int32_t)llround(alt_m * 1000.0);
  m.bearing = (int32_t)llround(head_deg * 1e5);
  m.crc = serial::crc32_ieee((const uint8_t *)&m,
                             sizeof(m) - sizeof(uint32_t));
  return m;
}

static void send_frame(int fd, const tarzan::base_station_msg &m) {
  uint8_t buf[tarzan::GEODETIC_MSG_LEN];
  auto r = cobs_encode(buf, sizeof buf, &m, sizeof m);
  if (r.status != COBS_ENCODE_OK) { std::fprintf(stderr, "encode fail\n"); std::exit(2); }
  buf[sizeof buf - 1] = 0x00;
  if (::write(fd, buf, sizeof buf) != (ssize_t)sizeof buf) { perror("write"); std::exit(2); }
}

int main() {
  std::printf("serial_frame_test\n");

  std::printf("  wire layout\n");
  check(sizeof(tarzan::base_station_msg) == 32, "base_station_msg is 32 bytes");
  check(tarzan::GEODETIC_MSG_LEN == 34, "GEODETIC_MSG_LEN is 34 (32 + COBS + delim)");

  std::printf("  from_wire\n");
  {
    // SRM KTR, the numbers the live board produced on 2026-09-29
    tarzan::base_station_msg m{};
    m.latitude = 12821101800LL; m.longitude = 80038504500LL;
    m.altitude = 95604; m.bearing = 10176;
    tarzan::geodetic g = tarzan::from_wire(m);
    check(std::abs(g.lat - 12.8211018) < 1e-7, "latitude deg*1e9 -> 12.8211018");
    check(std::abs(g.lon - 80.0385045) < 1e-7, "longitude deg*1e9 -> 80.0385045");
    check(std::abs(g.alt - 95.604) < 1e-3, "altitude mm -> 95.604 m");
    check(std::abs(g.head - 0.10176) < 1e-5, "bearing deg*1e5 -> 0.10176 deg");
  }

  std::printf("  has_fix\n");
  {
    check(tarzan::has_fix(tarzan::from_wire(wire_of(12.82, 80.04, 50, 90))), "a real fix is a fix");
    check(!tarzan::has_fix(tarzan::from_wire(wire_of(0, 0, 0, 0))), "0,0 is no fix");
    check(!tarzan::has_fix({91.0, 80.0, 0, 0}), "latitude past 90");
    check(!tarzan::has_fix({12.0, 181.0, 0, 0}), "longitude past 180");
    check(tarzan::has_fix({0.0, 80.04, 0, 0}), "the equator is still a fix");
  }

  int master = -1, slave = -1; char name[64] = {0};
  if (openpty(&master, &slave, name, nullptr, nullptr) != 0) { perror("openpty"); return 2; }
  ::close(slave);
  boost::asio::io_context io;
  boost::asio::serial_port *port = serial::open(io, name, 115200);
  if (!port) { std::fprintf(stderr, "open %s failed\n", name); return 2; }

  std::printf("  read_msg over a pty\n");
  {
    send_frame(master, wire_of(12.8211, 80.0385, 60, 12));
    tarzan::base_station_msg got{};
    serial::Error err = serial::read_msg<tarzan::base_station_msg>(
        port, &got, tarzan::GEODETIC_MSG_LEN);
    tarzan::geodetic g = tarzan::from_wire(got);
    check(err == serial::ReadSuccess, "a well-formed frame reads");
    check(std::abs(g.lat - 12.8211) < 1e-6 && std::abs(g.lon - 80.0385) < 1e-6,
          "and decodes to the sent position");
  }
  {
    // newest of a backlog is taken
    send_frame(master, wire_of(1.0, 1.0, 0, 0));
    send_frame(master, wire_of(12.8211, 80.0385, 60, 0));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    tarzan::base_station_msg got{};
    serial::read_msg<tarzan::base_station_msg>(port, &got, tarzan::GEODETIC_MSG_LEN);
    tarzan::geodetic g = tarzan::from_wire(got);
    check(std::abs(g.lat - 12.8211) < 1e-6, "the newest frame in the backlog is taken");
  }
  {
    tarzan::base_station_msg got{};
    serial::Error err = serial::read_msg<tarzan::base_station_msg>(
        port, &got, tarzan::GEODETIC_MSG_LEN);
    check(err == serial::AsioReadError, "a silent peer is a read error");
  }

  serial::close(port); ::close(master);
  std::printf("\n%s (%d failures)\n",
              g_failures ? "FAILURES" : "ALL SERIAL FRAME CHECKS PASSED", g_failures);
  return g_failures ? 1 : 0;
}
