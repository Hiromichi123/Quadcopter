// This decoder has no transmit function. The parent supplies a read-only fd.
#include <mavlink/v2.0/common/mavlink.h>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <poll.h>
#include <unistd.h>

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  const int system = std::atoi(argv[1]);
  if (system < 1 || system > 255) return 2;
  using Clock = std::chrono::steady_clock;
  auto start = Clock::now(), last = start;
  mavlink_message_t msg{};
  mavlink_status_t status{};
  unsigned count = 0;
  int last_seq = -1;
  pollfd input{STDIN_FILENO, POLLIN, 0};
  while (Clock::now() - start < std::chrono::seconds(7)) {
    const int ready = poll(&input, 1, 100);
    if (ready < 0) return 3;
    if (!ready) continue;
    uint8_t buf[512];
    auto n = read(STDIN_FILENO, buf, sizeof(buf));
    if (n <= 0) return 3;
    for (int i = 0; i < n; i++) {
      if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status) != MAVLINK_FRAMING_OK ||
          msg.msgid != MAVLINK_MSG_ID_HEARTBEAT || msg.compid != MAV_COMP_ID_AUTOPILOT1)
        continue;
      mavlink_heartbeat_t h{};
      mavlink_msg_heartbeat_decode(&msg, &h);
      std::cout << "system=" << int(msg.sysid) << " autopilot=" << int(h.autopilot)
                << " type=" << int(h.type) << " status=" << int(h.system_status)
                << " armed=" << bool(h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) << std::endl;
      if ((h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) || h.autopilot != MAV_AUTOPILOT_PX4 ||
          h.type != MAV_TYPE_QUADROTOR || msg.sysid != system) return 4;
      if (last_seq == msg.seq) continue;
      if (count && Clock::now() - last > std::chrono::milliseconds(2500)) return 5;
      last_seq = msg.seq;
      last = Clock::now();
      ++count;
    }
    if (count >= 3 && last - start >= std::chrono::seconds(1)) return 0;
  }
  return 6;
}
