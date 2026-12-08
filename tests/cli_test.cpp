#include "check.hpp"
#include "cli.hpp"
#include <cstdint>
#include <string>
#include <vector>

int main() {
  std::string err;

  auto ids = rs::parse_ids("1-7", err);
  CHECK(ids && ids->size() == 7 && (*ids)[0] == 1 && (*ids)[6] == 7);

  auto dup = rs::parse_ids("1,3,5,3", err);
  CHECK(dup && dup->size() == 3);

  CHECK(!rs::parse_ids("3-1", err));
  CHECK(!rs::parse_ids("0-256", err));
  CHECK(!rs::parse_ids("", err));

  char p0[] = "motor_monitor";
  char* argv0[] = {p0};
  auto def = rs::parse_args(1, argv0, err);
  CHECK(def && def->interface == "can0" && def->ids.size() == 7);
  CHECK(def && def->rate_hz == 200 && def->timeout_ms == 500);
  CHECK(def && def->index == 0x7019 && !def->self_test && !def->help);
  CHECK(def && def->udp_host == "127.0.0.1" && def->udp_port == 8888);
  CHECK(def && def->record_enabled && def->record_path == "servo_recording.jsonl");
  CHECK(def && def->record_capacity == 3000 && def->record_flush_ms == 1000);

  char p1[] = "motor_monitor", p2[] = "--ids", p3[] = "2-4",
       p4[] = "--rate", p5[] = "100", p6[] = "--index", p7[] = "0x7014";
  char* argv1[] = {p1, p2, p3, p4, p5, p6, p7};
  auto opt = rs::parse_args(7, argv1, err);
  CHECK(opt && opt->ids.size() == 3 && opt->rate_hz == 100);
  CHECK(opt && opt->index == 0x7014);

  char u1[] = "motor_monitor", u2[] = "--udp-host", u3[] = "192.168.0.5",
       u4[] = "--udp-port", u5[] = "9000";
  char* argv2[] = {u1, u2, u3, u4, u5};
  auto udp = rs::parse_args(5, argv2, err);
  CHECK(udp && udp->udp_host == "192.168.0.5" && udp->udp_port == 9000);

  char w1[] = "motor_monitor", w2[] = "--record", w3[] = "/tmp/run.jsonl",
       w4[] = "--record-capacity", w5[] = "100", w6[] = "--record-flush-ms",
       w7[] = "250";
  char* rec[] = {w1, w2, w3, w4, w5, w6, w7};
  auto rec_opt = rs::parse_args(7, rec, err);
  CHECK(rec_opt && rec_opt->record_enabled && rec_opt->record_path == "/tmp/run.jsonl");
  CHECK(rec_opt && rec_opt->record_capacity == 100 && rec_opt->record_flush_ms == 250);

  char n1[] = "motor_monitor", n2[] = "--no-record";
  char* no_rec[] = {n1, n2};
  auto no_rec_opt = rs::parse_args(2, no_rec, err);
  CHECK(no_rec_opt && !no_rec_opt->record_enabled);

  char v1[] = "motor_monitor", v2[] = "--udp-port", v3[] = "0";
  char* bad_port[] = {v1, v2, v3};
  CHECK(!rs::parse_args(3, bad_port, err));

  char x1[] = "motor_monitor", x2[] = "--record-capacity", x3[] = "0";
  char* bad_capacity[] = {x1, x2, x3};
  CHECK(!rs::parse_args(3, bad_capacity, err));

  char q1[] = "motor_monitor", q2[] = "--rate", q3[] = "0";
  char* bad[] = {q1, q2, q3};
  CHECK(!rs::parse_args(3, bad, err));

  char r1[] = "motor_monitor", r2[] = "--bogus";
  char* unknown[] = {r1, r2};
  CHECK(!rs::parse_args(2, unknown, err));

  return g_failures ? 1 : 0;
}
