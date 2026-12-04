// Direct Unitree D1 client. Talks DDS on the Go2 internal NIC (eth0) and
// optionally serves a localhost line protocol for the ROS 2 bridge.
//
// The arm's own CycloneDDS and ROS 2 Foxy's CycloneDDS cannot share a
// process, so this binary never links rclcpp.

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree_arm/idl/ArmString_.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;

namespace {

constexpr const char* kCmdTopic = "rt/arm_Command";
constexpr const char* kFbTopic = "rt/arm_Feedback";
constexpr int kNum = 7;

// Stops enforced by the arm controller (marm_controller_node.cpp).
constexpr float kMin[kNum] = {-135.f, -90.f, -90.f, -135.f, -90.f, -135.f, -20.f};
constexpr float kMax[kNum] = {135.f, 90.f, 90.f, 135.f, 90.f, 135.f, 50.f};
constexpr const char* kName[kNum] = {
    "base", "epaule", "coude", "avant-bras", "poignet", "rotation", "pince"};
constexpr float kMaxStepDeg = 20.f;
// Firmware: damping < 1000 is "released". 80000 is accepted as "enabled"
// but the servos do not track a new angle. 5000 both enables and moves.
constexpr int kHold = 5000;
constexpr int kMoveMs = 1500;

struct State {
  bool has_angles{false};
  float ang[kNum]{};
  bool has_status{false};
  int enable{0};
  int power{0};
  int error{0};
  int ack_seq{-1};
  int recv_status{-1};
  int exec_status{-1};
};

bool find_number(const std::string& s, const char* key, double& out) {
  const std::string token = std::string("\"") + key + "\"";
  auto p = s.find(token);
  if (p == std::string::npos) return false;
  p = s.find(':', p + token.size());
  if (p == std::string::npos) return false;
  char* end = nullptr;
  out = std::strtod(s.c_str() + p + 1, &end);
  return end != s.c_str() + p + 1;
}

class Arm {
 public:
  explicit Arm(std::string iface) : iface_(std::move(iface)) {}

  void start() {
    // A sourced ROS env points CYCLONEDDS_URI at wlan0. The arm is on eth0.
    unsetenv("CYCLONEDDS_URI");
    ChannelFactory::Instance()->Init(0, iface_);
    sub_.reset(new ChannelSubscriber<unitree_arm::msg::dds_::ArmString_>(kFbTopic));
    sub_->InitChannel([this](const void* raw) { this->on_feedback(raw); });
    pub_.reset(new ChannelPublisher<unitree_arm::msg::dds_::ArmString_>(kCmdTopic));
    pub_->InitChannel();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }

  State snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    return state_;
  }

  bool wait_angles(double seconds) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      if (snapshot().has_angles) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return snapshot().has_angles;
  }

  bool wait_power(int want, double seconds) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      State s = snapshot();
      if (s.has_status && s.power == want) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return snapshot().power == want;
  }

  void send(const std::string& json) {
    unitree_arm::msg::dds_::ArmString_ msg;
    msg.data_() = json;
    // Discovery can drop the first sample. The command is idempotent.
    for (int i = 0; i < 3; ++i) {
      pub_->Write(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }
  }

  int next_seq() { return ++seq_; }

  std::string power_json(int on) {
    std::ostringstream os;
    os << "{\"seq\":" << next_seq()
       << ",\"address\":1,\"funcode\":6,\"data\":{\"power\":" << (on ? 1 : 0) << "}}";
    return os.str();
  }

  std::string enable_json(int mode) {
    std::ostringstream os;
    os << "{\"seq\":" << next_seq()
       << ",\"address\":1,\"funcode\":5,\"data\":{\"mode\":" << mode << "}}";
    return os.str();
  }

  std::string joint_json(int id, double deg) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\"seq\":" << next_seq()
       << ",\"address\":1,\"funcode\":1,\"data\":{\"id\":" << id
       << ",\"angle\":" << deg << ",\"delay_ms\":" << kMoveMs << "}}";
    return os.str();
  }

  std::string pose_json(const float deg[kNum]) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\"seq\":" << next_seq()
       << ",\"address\":1,\"funcode\":2,\"data\":{\"mode\":1";
    for (int i = 0; i < kNum; ++i) os << ",\"angle" << i << "\":" << deg[i];
    os << "}}";
    return os.str();
  }

 private:
  void on_feedback(const void* raw) {
    const auto* msg = static_cast<const unitree_arm::msg::dds_::ArmString_*>(raw);
    const std::string& s = msg->data_();
    double v = 0.0;
    std::lock_guard<std::mutex> lock(mu_);
    if (find_number(s, "angle0", v)) {
      state_.has_angles = true;
      state_.ang[0] = static_cast<float>(v);
      for (int i = 1; i < kNum; ++i) {
        char key[16];
        std::snprintf(key, sizeof(key), "angle%d", i);
        if (find_number(s, key, v)) state_.ang[i] = static_cast<float>(v);
      }
    }
    if (find_number(s, "enable_status", v)) {
      state_.has_status = true;
      state_.enable = static_cast<int>(v);
      if (find_number(s, "power_status", v)) state_.power = static_cast<int>(v);
      if (find_number(s, "error_status", v)) state_.error = static_cast<int>(v);
    }
    if (find_number(s, "recv_status", v)) {
      state_.recv_status = static_cast<int>(v);
      double seq = 0;
      if (find_number(s, "seq", seq)) state_.ack_seq = static_cast<int>(seq);
    }
    if (find_number(s, "exec_status", v)) state_.exec_status = static_cast<int>(v);
  }

  std::string iface_;
  std::atomic<int> seq_{20};
  mutable std::mutex mu_;
  State state_;
  std::unique_ptr<ChannelSubscriber<unitree_arm::msg::dds_::ArmString_>> sub_;
  std::unique_ptr<ChannelPublisher<unitree_arm::msg::dds_::ArmString_>> pub_;
};

std::string format_state(const State& s) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1);
  if (!s.has_angles) {
    os << "pas encore de retour du bras";
    return os.str();
  }
  os << "J0=" << s.ang[0] << " J1=" << s.ang[1] << " J2=" << s.ang[2]
     << " J3=" << s.ang[3] << " J4=" << s.ang[4] << " J5=" << s.ang[5]
     << " J6=" << s.ang[6];
  if (s.has_status) {
    os << "  power=" << s.power << " enable=" << s.enable
       << " error=" << s.error;
  }
  return os.str();
}

std::string state_json(const State& s) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"ready\":" << (s.has_angles ? "true" : "false") << ",\"angles\":[";
  for (int i = 0; i < kNum; ++i) {
    if (i) os << ",";
    os << (s.has_angles ? s.ang[i] : 0.f);
  }
  os << "],\"enable\":" << s.enable << ",\"power\":" << s.power
     << ",\"error\":" << s.error << "}";
  return os.str();
}

std::string check_joint(int id, double deg) {
  if (id < 0 || id >= kNum) return "joint hors 0..6";
  if (!std::isfinite(deg)) return "angle invalide";
  if (deg < kMin[id] || deg > kMax[id]) {
    std::ostringstream os;
    os << "J" << id << " " << deg << " deg hors limites [" << kMin[id] << ", "
       << kMax[id] << "]";
    return os.str();
  }
  return "";
}

std::string check_step(const State& s, int id, double deg, bool force) {
  if (!s.has_angles || force) return "";
  // Feedback hors butées (ex. J6=404) : encoder glitch — ne pas bloquer.
  if (s.ang[id] < kMin[id] - 1.f || s.ang[id] > kMax[id] + 1.f) {
    return "";
  }
  if (std::fabs(deg - s.ang[id]) > kMaxStepDeg) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(1);
    os << "pas de " << std::fabs(deg - s.ang[id])
       << " deg sur J" << id << " (max " << kMaxStepDeg
       << " sans --yes). Actuel " << s.ang[id];
    return os.str();
  }
  return "";
}

struct Options {
  std::string iface{"eth0"};
  int port{5591};
  bool yes{false};
  std::vector<std::string> args;
};

void usage() {
  std::cerr
      << "Usage: d1 [--iface eth0] [--yes] <commande>\n"
      << "  status                 angles et etat (degres)\n"
      << "  power on|off           alimentation des moteurs\n"
      << "  enable [mode]          couple des moteurs (5000 bouge, <1000 lache)\n"
      << "  release                relacher les moteurs\n"
      << "  joint <id> <deg>       un joint, degres\n"
      << "  nudge <id> <delta>     relatif, max 20 deg sans --yes\n"
      << "  pose <7 degres>        J0..J6, lissage trajectoire\n"
      << "  sweep                  chaque axe de ~12 deg, puis retour\n"
      << "  play                   clavier : 0-6 axe, a/d -10/+10, q quitte\n"
      << "  zero --yes             retour usine, grand mouvement\n"
      << "  serve [--port 5591]    pont localhost pour ROS 2\n"
      << "J0 base, J1 epaule, J2 coude, J3 avant-bras, J4 poignet, J5 rotation, J6 pince.\n";
}

Options parse(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--iface" && i + 1 < argc) {
      opt.iface = argv[++i];
    } else if (a == "--port" && i + 1 < argc) {
      opt.port = std::atoi(argv[++i]);
    } else if (a == "--yes") {
      opt.yes = true;
    } else if (a == "-h" || a == "--help") {
      usage();
      std::exit(0);
    } else {
      opt.args.push_back(a);
    }
  }
  return opt;
}

// Évite de renvoyer enable à chaque fpose (ça coupe le mouvement en cours
// et provoque des aller-retour après la séquence / pendant la remonte).
std::chrono::steady_clock::time_point g_last_enable_tp{};
bool g_have_enabled = false;

std::string ensure_ready(Arm& arm, int stiffness, bool force_enable = false) {
  if (!arm.wait_angles(2.0)) return "pas de retour sur rt/arm_Feedback";
  State s = arm.snapshot();
  if (!s.has_status || s.power != 1) {
    std::cout << "alimentation moteurs..." << std::endl;
    arm.send(arm.power_json(1));
    if (!arm.wait_power(1, 1.5)) {
      return "power_status reste a 0 : le 24 V du bras ne repond pas";
    }
  }
  const auto now = std::chrono::steady_clock::now();
  const bool enable_fresh =
      g_have_enabled &&
      (now - g_last_enable_tp) < std::chrono::seconds(8);
  if (force_enable || !enable_fresh) {
    std::cout << "couple " << stiffness << std::endl;
    arm.send(arm.enable_json(stiffness));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    g_last_enable_tp = std::chrono::steady_clock::now();
    g_have_enabled = true;
  }
  return "";
}

bool angle_sane(int id, float deg) {
  return std::isfinite(deg) && deg >= kMin[id] - 1.f && deg <= kMax[id] + 1.f;
}

bool close_enough(Arm& arm, int id, double target, double tol, double seconds) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(seconds);
  // Si encoder HS : open-loop, on ne bloque que le temps d'un move (~delay_ms).
  const auto wild_deadline = std::chrono::steady_clock::now() +
                             std::chrono::milliseconds(kMoveMs + 200);
  while (std::chrono::steady_clock::now() < deadline) {
    State s = arm.snapshot();
    if (s.has_angles) {
      if (!angle_sane(id, s.ang[id])) {
        if (std::chrono::steady_clock::now() >= wild_deadline) return true;
      } else if (std::fabs(s.ang[id] - target) <= tol) {
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

int cmd_status(Arm& arm) {
  if (!arm.wait_angles(2.0)) {
    std::cerr << "pas de retour du bras sur " << kFbTopic << std::endl;
    return 1;
  }
  std::cout << format_state(arm.snapshot()) << std::endl;
  return 0;
}

int cmd_power(Arm& arm, bool on) {
  arm.send(arm.power_json(on ? 1 : 0));
  arm.wait_power(on ? 1 : 0, 1.5);
  State s = arm.snapshot();
  std::cout << format_state(s) << std::endl;
  if (s.recv_status >= 0) {
    std::cout << "ack recv=" << s.recv_status << " exec=" << s.exec_status << std::endl;
  }
  if (s.has_status && s.power == (on ? 1 : 0)) return 0;
  std::cerr << "le bras n'a pas confirme power=" << (on ? 1 : 0) << std::endl;
  return 1;
}

int cmd_enable(Arm& arm, int mode) {
  arm.send(arm.enable_json(mode));
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::cout << format_state(arm.snapshot()) << std::endl;
  return 0;
}

int cmd_joint(Arm& arm, int id, double deg, bool force, int stiffness) {
  std::string err = check_joint(id, deg);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 2;
  }
  if (!arm.wait_angles(2.0)) {
    std::cerr << "pas de retour du bras" << std::endl;
    return 1;
  }
  err = check_step(arm.snapshot(), id, deg, force);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 2;
  }
  // force/fjoint : ne pas ré-armyer le couple à chaque fois.
  err = ensure_ready(arm, stiffness, /*force_enable=*/!force);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 1;
  }
  std::cout << "J" << id << " -> " << deg << " deg" << std::endl;
  arm.send(arm.joint_json(id, deg));
  // Pince (J6) : une prise bloque avant la consigne → ne pas attendre 6 s
  // ni renvoyer ERR (sinon la file ROS continue après la séquence).
  if (force || id == 6) {
    std::this_thread::sleep_for(std::chrono::milliseconds(kMoveMs + 100));
    std::cout << format_state(arm.snapshot()) << std::endl;
    return 0;
  }
  bool ok = close_enough(arm, id, deg, 3.0, 6.0);
  std::cout << format_state(arm.snapshot()) << std::endl;
  if (!ok) {
    std::cerr << "J" << id << " n'a pas atteint " << deg
              << " deg. Le couple par defaut est " << kHold
              << ". En dessous de 1000 les moteurs sont libres." << std::endl;
    return 1;
  }
  return 0;
}

int cmd_pose(Arm& arm, const float deg[kNum], bool force, int stiffness) {
  if (!arm.wait_angles(2.0)) {
    std::cerr << "pas de retour du bras" << std::endl;
    return 1;
  }
  State s = arm.snapshot();
  for (int i = 0; i < kNum; ++i) {
    std::string err = check_joint(i, deg[i]);
    if (!err.empty()) {
      std::cerr << err << std::endl;
      return 2;
    }
    err = check_step(s, i, deg[i], force);
    if (!err.empty()) {
      std::cerr << err << std::endl;
      return 2;
    }
  }
  // fpose : enable au plus toutes les 8 s (évite de couper la trajectoire).
  std::string err = ensure_ready(arm, stiffness, /*force_enable=*/!force);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 1;
  }
  arm.send(arm.pose_json(deg));
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  std::cout << format_state(arm.snapshot()) << std::endl;
  return 0;
}

void write_line(int fd, std::mutex& mu, const std::string& line) {
  std::string out = line + "\n";
  std::lock_guard<std::mutex> lock(mu);
  ::send(fd, out.data(), out.size(), MSG_NOSIGNAL);
}

void serve(Arm& arm, int port) {
  int srv = ::socket(AF_INET, SOCK_STREAM, 0);
  if (srv < 0) {
    std::perror("socket");
    std::exit(1);
  }
  int yes = 1;
  setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    std::perror("bind");
    std::exit(1);
  }
  listen(srv, 4);
  std::cout << "d1 serve 127.0.0.1:" << port << " iface ok" << std::endl;

  std::mutex clients_mu;
  struct Client {
    int fd;
    std::mutex mu;
  };
  std::vector<std::shared_ptr<Client>> clients;

  std::thread pump([&]() {
    while (true) {
      std::string line = "STATE " + state_json(arm.snapshot());
      std::vector<std::shared_ptr<Client>> copy;
      {
        std::lock_guard<std::mutex> lock(clients_mu);
        copy = clients;
      }
      for (auto& c : copy) write_line(c->fd, c->mu, line);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  pump.detach();

  while (true) {
    int fd = accept(srv, nullptr, nullptr);
    if (fd < 0) continue;
    std::thread([fd, &arm, &clients, &clients_mu]() {
      auto client = std::make_shared<Client>();
      client->fd = fd;
      {
        std::lock_guard<std::mutex> lock(clients_mu);
        clients.push_back(client);
      }
      std::string buf;
      char tmp[512];
      auto reply = [&](const std::string& s) { write_line(fd, client->mu, s); };
      static std::mutex bus;
      while (true) {
        ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        buf.append(tmp, tmp + n);
        for (;;) {
          auto nl = buf.find('\n');
          if (nl == std::string::npos) break;
          std::string line = buf.substr(0, nl);
          buf.erase(0, nl + 1);
          if (!line.empty() && line.back() == '\r') line.pop_back();
          if (line.empty()) continue;
          std::lock_guard<std::mutex> bus_lock(bus);
          std::istringstream is(line);
          std::string cmd;
          is >> cmd;
          if (cmd == "status") {
            reply(std::string("OK ") + format_state(arm.snapshot()));
          } else if (cmd == "power") {
            std::string v;
            is >> v;
            bool on = (v == "1" || v == "on");
            int rc = cmd_power(arm, on);
            reply(rc == 0 ? "OK" : "ERR power");
          } else if (cmd == "enable") {
            int mode = 1;
            if (is >> mode) {
            }
            cmd_enable(arm, mode);
            reply("OK");
          } else if (cmd == "release") {
            cmd_enable(arm, 0);
            reply("OK");
          } else if (cmd == "joint" || cmd == "fjoint") {
            const bool force = (cmd == "fjoint");
            int id = 0;
            double deg = 0;
            if (!(is >> id >> deg)) {
              reply(force ? "ERR usage: fjoint <id> <deg>"
                          : "ERR usage: joint <id> <deg>");
            } else {
              int rc = cmd_joint(arm, id, deg, force, kHold);
              reply(rc == 0 ? "OK" : "ERR joint");
            }
          } else if (cmd == "pose" || cmd == "fpose") {
            // fpose = force (ignore plafond 20°) — utilisé par la séquence ROS.
            const bool force = (cmd == "fpose");
            float deg[kNum];
            bool ok = true;
            for (int i = 0; i < kNum; ++i) {
              if (!(is >> deg[i])) ok = false;
            }
            if (!ok) {
              reply(force ? "ERR usage: fpose <7 degres>"
                          : "ERR usage: pose <7 degres>");
            } else {
              int rc = cmd_pose(arm, deg, force, kHold);
              reply(rc == 0 ? "OK" : "ERR pose");
            }
          } else {
            reply("ERR commande inconnue");
          }
        }
      }
      {
        std::lock_guard<std::mutex> lock(clients_mu);
        clients.erase(std::remove_if(clients.begin(), clients.end(),
                                     [&](const std::shared_ptr<Client>& c) {
                                       return c->fd == fd;
                                     }),
                      clients.end());
      }
      ::close(fd);
    }).detach();
  }
}

float clamp_deg(int id, float deg) {
  if (deg < kMin[id]) return kMin[id];
  if (deg > kMax[id]) return kMax[id];
  return deg;
}

// Base pour le pas max : feedback réel si sain, sinon dernier goal clampé.
float play_base(int id, float measured, float goal) {
  if (angle_sane(id, measured)) return measured;
  return clamp_deg(id, goal);
}

int cmd_sweep(Arm& arm) {
  if (!arm.wait_angles(2.0)) {
    std::cerr << "pas de retour du bras" << std::endl;
    return 1;
  }
  std::string err = ensure_ready(arm, kHold);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 1;
  }
  State start = arm.snapshot();
  const float amp = 12.f;
  for (int id = 0; id < kNum; ++id) {
    float up = kMax[id] - start.ang[id];
    float down = start.ang[id] - kMin[id];
    float delta = (up >= down) ? std::min(amp, up) : -std::min(amp, down);
    float target = clamp_deg(id, start.ang[id] + delta);
    float back = clamp_deg(id, start.ang[id]);
    if (std::fabs(target - start.ang[id]) < 4.f) {
      std::cout << "J" << id << " " << kName[id] << " trop proche de la butee, saute"
                << std::endl;
      continue;
    }
    std::cout << "--- J" << id << " " << kName[id] << "  "
              << start.ang[id] << " -> " << target << " deg ---" << std::endl;
    if (cmd_joint(arm, id, target, true, kHold) != 0) {
      std::cerr << "J" << id << " n'a pas fait l'aller" << std::endl;
    }
    std::cout << "--- J" << id << " retour " << back << " ---" << std::endl;
    if (cmd_joint(arm, id, back, true, kHold) != 0) {
      std::cerr << "J" << id << " n'est pas revenu" << std::endl;
    }
  }
  std::cout << "sweep termine" << std::endl;
  std::cout << format_state(arm.snapshot()) << std::endl;
  return 0;
}

int cmd_play(Arm& arm) {
  if (!isatty(STDIN_FILENO)) {
    std::cerr << "play demande un terminal. Lance-le en SSH interactif." << std::endl;
    return 2;
  }
  if (!arm.wait_angles(2.0)) {
    std::cerr << "pas de retour du bras" << std::endl;
    return 1;
  }
  std::string err = ensure_ready(arm, kHold);
  if (!err.empty()) {
    std::cerr << err << std::endl;
    return 1;
  }

  termios saved{};
  if (tcgetattr(STDIN_FILENO, &saved) != 0) {
    std::perror("tcgetattr");
    return 1;
  }
  termios raw = saved;
  raw.c_lflag &= ~(ICANON | ECHO);
  raw.c_cc[VMIN] = 1;
  raw.c_cc[VTIME] = 0;
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);

  int id = 0;
  float step = 10.f;
  float goal[kNum];
  {
    State s = arm.snapshot();
    for (int i = 0; i < kNum; ++i) {
      float a = s.has_angles ? s.ang[i] : 0.f;
      // Feedback aberrant (J6≈400°) : démarrer sur la butée clampée, pas 404.
      goal[i] = angle_sane(i, a) ? a : clamp_deg(i, a);
      if (s.has_angles && !angle_sane(i, a)) {
        std::cout << "J" << i << " feedback " << std::fixed << std::setprecision(1)
                  << a << " aberrant — play base=" << goal[i] << std::endl;
      }
    }
  }
  auto show = [&]() {
    State s = arm.snapshot();
    const float raw = s.has_angles ? s.ang[id] : 0.f;
    std::cout << "\r\nJ" << id << " " << kName[id] << " = " << std::fixed
              << std::setprecision(1) << raw;
    if (s.has_angles && !angle_sane(id, raw)) {
      std::cout << " (HS, goal " << goal[id] << ")";
    }
    std::cout << " deg   pas " << step
              << "   [0-6 axe] [a/d -/+] [s etat] [r lache] [e couple] [q quitte]"
              << std::flush;
  };
  std::cout << "0 base  1 epaule  2 coude  3 avant-bras  4 poignet  5 rotation  6 pince";
  show();

  int rc = 0;
  while (true) {
    char c = 0;
    if (read(STDIN_FILENO, &c, 1) != 1) break;
    if (c == 27) {
      char seq[2] = {};
      if (read(STDIN_FILENO, &seq[0], 1) == 1 && seq[0] == '[') {
        if (read(STDIN_FILENO, &seq[1], 1) == 1) {
          if (seq[1] == 'D') c = 'a';
          else if (seq[1] == 'C') c = 'd';
          else continue;
        }
      } else {
        continue;
      }
    }
    if (c >= '0' && c <= '6') {
      id = c - '0';
      State s = arm.snapshot();
      if (s.has_angles) {
        if (angle_sane(id, s.ang[id])) {
          goal[id] = s.ang[id];
        } else {
          goal[id] = clamp_deg(id, goal[id]);
          std::cout << "\r\nJ" << id << " feedback " << std::fixed
                    << std::setprecision(1) << s.ang[id]
                    << " HS — on continue depuis goal " << goal[id];
        }
      }
      show();
      continue;
    }
    if (c == 'a' || c == 'd' || c == '-' || c == '+' || c == '=') {
      float delta = (c == 'a' || c == '-') ? -step : step;
      State s = arm.snapshot();
      if (!s.has_angles) continue;
      float base = play_base(id, s.ang[id], goal[id]);
      float target = clamp_deg(id, goal[id] + delta);
      if (std::fabs(target - base) > kMaxStepDeg) {
        target = clamp_deg(id, base + std::copysign(kMaxStepDeg, delta));
      }
      if (std::fabs(target - base) < 0.5f) {
        std::cout << "\r\nJ" << id << " en butee (goal " << std::fixed
                  << std::setprecision(1) << target << ")" << std::flush;
        continue;
      }
      goal[id] = target;
      arm.send(arm.joint_json(id, target));
      std::cout << "\r\nJ" << id << " " << kName[id] << " -> " << std::fixed
                << std::setprecision(1) << target;
      if (!angle_sane(id, s.ang[id])) {
        std::cout << " (open-loop, fb=" << s.ang[id] << ")";
      }
      std::cout << std::flush;
      continue;
    }
    if (c == 's') {
      std::cout << "\r\n" << format_state(arm.snapshot()) << std::flush;
      continue;
    }
    if (c == 'r') {
      arm.send(arm.enable_json(0));
      std::cout << "\r\nmoteurs libres" << std::flush;
      continue;
    }
    if (c == 'e') {
      arm.send(arm.enable_json(kHold));
      std::cout << "\r\ncouple " << kHold << std::flush;
      continue;
    }
    if (c == 'q' || c == 3) break;
  }

  tcsetattr(STDIN_FILENO, TCSANOW, &saved);
  std::cout << std::endl << format_state(arm.snapshot()) << std::endl;
  return rc;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt = parse(argc, argv);
  if (opt.args.empty()) {
    usage();
    return 2;
  }
  Arm arm(opt.iface);
  arm.start();
  const std::string& cmd = opt.args[0];
  if (cmd == "serve") {
    if (!arm.wait_angles(2.0)) {
      std::cerr << "avertissement: pas encore de retour du bras" << std::endl;
    } else {
      std::cout << format_state(arm.snapshot()) << std::endl;
    }
    serve(arm, opt.port);
    return 0;
  }
  if (cmd == "status") return cmd_status(arm);
  if (cmd == "power") {
    if (opt.args.size() != 2) {
      usage();
      return 2;
    }
    const std::string& v = opt.args[1];
    if (v != "on" && v != "off" && v != "1" && v != "0") {
      usage();
      return 2;
    }
    return cmd_power(arm, v == "on" || v == "1");
  }
  if (cmd == "enable") {
    int mode = kHold;
    if (opt.args.size() == 2) mode = std::atoi(opt.args[1].c_str());
    if (opt.args.size() > 2) {
      usage();
      return 2;
    }
    return cmd_enable(arm, mode);
  }
  if (cmd == "release") return cmd_enable(arm, 0);
  if (cmd == "joint") {
    if (opt.args.size() != 3) {
      usage();
      return 2;
    }
    return cmd_joint(arm, std::atoi(opt.args[1].c_str()), std::atof(opt.args[2].c_str()),
                     opt.yes, kHold);
  }
  if (cmd == "nudge") {
    if (opt.args.size() != 3) {
      usage();
      return 2;
    }
    int id = std::atoi(opt.args[1].c_str());
    double delta = std::atof(opt.args[2].c_str());
    if (!opt.yes && std::fabs(delta) > kMaxStepDeg) {
      std::cerr << "delta trop grand sans --yes" << std::endl;
      return 2;
    }
    if (!arm.wait_angles(2.0)) {
      std::cerr << "pas de retour du bras" << std::endl;
      return 1;
    }
    State s = arm.snapshot();
    if (id < 0 || id >= kNum || !s.has_angles) {
      std::cerr << "joint invalide" << std::endl;
      return 2;
    }
    return cmd_joint(arm, id, s.ang[id] + delta, true, kHold);
  }
  if (cmd == "sweep") return cmd_sweep(arm);
  if (cmd == "play") return cmd_play(arm);
  if (cmd == "pose") {
    if (opt.args.size() != 8) {
      usage();
      return 2;
    }
    float deg[kNum];
    for (int i = 0; i < kNum; ++i) deg[i] = std::atof(opt.args[i + 1].c_str());
    return cmd_pose(arm, deg, opt.yes, kHold);
  }
  if (cmd == "zero") {
    if (!opt.yes) {
      std::cerr << "zero deplace tout le bras. Relancer avec: d1 zero --yes" << std::endl;
      return 2;
    }
    std::string err = ensure_ready(arm, kHold);
    if (!err.empty()) {
      std::cerr << err << std::endl;
      return 1;
    }
    std::ostringstream os;
    os << "{\"seq\":" << arm.next_seq() << ",\"address\":1,\"funcode\":7}";
    arm.send(os.str());
    std::this_thread::sleep_for(std::chrono::seconds(2));
    std::cout << format_state(arm.snapshot()) << std::endl;
    return 0;
  }
  usage();
  return 2;
}
