// tracker-report: one zip for a tracker that is connected but gets no light. It runs next to SteamVR (the dongle's
// answers reach every open handle), and for every device on every Doorman Dongle it saves the version, config, link
// counters and when light came and went. A VIVE Tracker 3.0's console (feature 0x21) also gives its own log since it
// was turned on, its battery and power state. On Borealis firmware a dark tracker is then asked to decide about its
// light again, and last its light is turned on by hand for a moment: that tells a tracker that was told to keep its
// light off from one whose sensors don't work. The zip is the usual bug report (logs, config, recording) with this.
// Built only when asked for, and in no package: cmake --build <build folder> --target tracker-report
#include <hidapi.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "device_config.hpp"
#include "lh/bug_report.hpp"
#include "lh/version.hpp"
#include "platform/platform.hpp"

#ifdef _WIN32
#include <knownfolders.h>
#include <shlobj.h>
#include <shellapi.h>
#endif

namespace {
namespace fs = std::filesystem;
using Bytes = std::vector<uint8_t>;

constexpr uint16_t kVid = 0x6767, kPid = 0x0727;
constexpr int kSlots = 16;
constexpr uint32_t kTracker3 = 0x84020109;
constexpr uint8_t kLightReg = 0x22;        // the FPGA's: light is sent on only with kLightOn set
constexpr uint16_t kLightOn = 0x0100;

double Now() {
  static const auto t0 = std::chrono::steady_clock::now();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
std::string Clock() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  const int ms = int(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
  char a[32], b[48];
  std::strftime(a, sizeof a, "%H:%M:%S", std::localtime(&t));
  std::snprintf(b, sizeof b, "%s.%03d", a, ms);
  return b;
}
std::string Format(const char* f, ...) {
  char b[512];
  va_list a;
  va_start(a, f);
  std::vsnprintf(b, sizeof b, f, a);
  va_end(a);
  return b;
}
std::string Hex(const uint8_t* p, size_t n) {
  std::string s;
  for (size_t i = 0; i < n; ++i) s += Format("%02x", p[i]);
  return s;
}
uint32_t Rd32(const uint8_t* p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }

std::string g_timeline;                    // what happened when, every device
void Event(const std::string& s) { g_timeline += Clock() + "  " + s + "\n"; }
void Say(const std::string& s) { std::cout << s << "\n" << std::flush; Event("> " + s); }

struct Device {
  bool used = false, active = false;
  std::string id, serial;
  uint32_t build = 0, hwid = 0;
  double since = 0;                        // connected at
  int joins = 0;
  double lastLight = -1e9;
  bool lit = false;
  uint64_t imu = 0, light = 0, lightThisLink = 0;
  uint64_t hits = 0;                       // pulses it saw and couldn't use, as it counts them (frame 'r')
  std::map<int, uint64_t> kinds;
  Bytes frag;
  int packSeq = -1;
  bool logged = false, done = false;       // its log is saved; everything is
  int tries = 0;
  std::string text;                        // its part of the report
  std::string verdict;
};

class Dongle {
 public:
  std::string serial, product;
  std::array<Device, kSlots> dev;
  std::function<void()> idle;              // the other dongles' data, read while this one waits
  bool gone = false;

  bool Open(const std::vector<std::pair<int, std::string>>& paths) {
    for (const auto& [itf, path] : paths) {
      hid_device* h = hid_open_path(path.c_str());
      if (!h) { Event("can't open interface " + std::to_string(itf)); if (itf <= 0) return false; continue; }
      hid_set_nonblocking(h, 1);
      (itf <= 0 ? main_ : itfs_.emplace_back()) = h;
    }
    if (!main_) return false;
    Bytes r;
    if (!Command(0x01, {}, &r)) return false;
    info_ = Hex(r.data(), r.size());
    slots_ = r.size() > 60 && std::memcmp(r.data(), "OHDG", 4) == 0 && r[60] >= 1 && r[60] <= kSlots ? r[60] : 8;
    Command(0x37, {1}, &r);                // full reports, as the driver asks for
    Poll();
    return true;
  }
  ~Dongle() {
    if (main_) hid_close(main_);
    for (auto* h : itfs_) hid_close(h);
  }

  // Everything that came in since; true if anything did.
  bool Pump() {
    bool got = false;
    uint8_t r[64];
    const auto drain = [&](hid_device* h) {
      for (int k = 0; k < 256; ++k) {
        const int n = hid_read(h, r, sizeof r);
        if (n < 0) { gone = true; return; }
        if (n == 0) return;
        got = true;
        Report(r, n);
      }
    };
    if (gone) return false;
    drain(main_);
    for (auto* h : itfs_) drain(h);
    const double now = Now();
    for (int i = 0; i < slots_; ++i) {
      Device& d = dev[i];
      if (d.lit && now - d.lastLight > 1.5) { d.lit = false; Event(Name(i) + " light stopped"); }
    }
    return got;
  }

  bool Wait(double seconds, const std::function<bool()>& until = {}) {
    const double end = Now() + seconds;
    for (;;) {
      const bool got = Pump();
      if (idle) idle();
      if (until && until()) return true;
      if (gone || Now() >= end) return false;
      if (!got) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  bool Command(uint8_t cmd, const Bytes& args, Bytes* reply, uint8_t* status = nullptr) {
    uint8_t out[65] = {};
    seq_ = uint8_t(0x80 | ((seq_ + 1) & 0x7F));   // 0x80 and up: the driver uses 1 to 127
    out[1] = cmd; out[2] = seq_;
    std::copy_n(args.begin(), std::min<size_t>(args.size(), 62), out + 3);
    answer_.clear();
    waiting_ = cmd;
    const bool ok = hid_write(main_, out, sizeof out) >= 0 && Wait(1.0, [&] { return !answer_.empty(); });
    waiting_ = 0;
    if (!ok) return false;
    if (status) *status = answer_[2];
    reply->assign(answer_.begin() + 3, answer_.end());
    return true;
  }

  // Which slots are used and on.
  void Poll() {
    for (int first = 0; first < slots_; first += 6) {
      Bytes r;
      if (!Command(0x25, {uint8_t(first)}, &r)) return;
      for (int i = first; i < std::min(first + 6, slots_); ++i) {
        const uint8_t* e = r.data() + (i - first) * 10;
        Device& d = dev[i];
        const std::string id = Hex(e + 2, 8);
        const bool used = e[0] != 0, active = used && e[1] != 0;
        if (used && !d.id.empty() && id != d.id) {
          Event(Format("slot %d is another device now", i));
          const Bytes frag = d.frag; const int seq = d.packSeq;
          if (!d.text.empty()) old_ += d.text;
          d = Device{};
          d.frag = frag; d.packSeq = seq;
        }
        if (used) d.id = id;
        d.used = used;
        if (active && !d.active) {
          d.since = Now(); d.lightThisLink = 0; d.lit = false; ++d.joins;
          Event(Name(i) + (d.joins == 1 ? " connected" : " connected again"));
        } else if (!active && d.active) {
          Event(Name(i) + " disconnected");
        }
        d.active = active;
      }
    }
  }

  bool Send(int slot, Bytes frame) {
    frame.insert(frame.begin(), {uint8_t(slot), uint8_t(frame.size())});
    for (int k = 0; k < 30; ++k) {
      Bytes r;
      uint8_t st = 1;
      if (Command(0x21, frame, &r, &st) && st == 0) return true;
      if (gone) return false;
      Wait(0.05);
    }
    return false;
  }
  // A feature read: what follows the report id, empty if it didn't answer.
  Bytes Read(int slot, uint8_t id, int tries = 3) {
    for (int k = 0; k < tries && !gone; ++k) {
      tag_ = uint8_t(128 + (tag_ + 1 - 128) % 122);
      if (tag_ < 128) tag_ = 128;
      tagged_.clear(); tagSlot_ = slot;
      haveTagged_ = false;
      if (!Send(slot, {0xC5, tag_, id})) return {};
      if (Wait(0.6, [&] { return haveTagged_; })) return tagged_;
    }
    return {};
  }
  // The console's text since the last read.
  std::string Text(int slot, int* lost = nullptr) {
    std::string out;
    int misses = 0;
    for (int k = 0; k < 400; ++k) {
      const Bytes r = Read(slot, 0x21, 1);
      if (r.size() < 2) {                  // an answer lost took its text along
        if (lost) ++*lost;
        if (++misses >= 4) break;
        out += "[...]";
        continue;
      }
      misses = 0;
      const size_t n = std::min<size_t>(r[1], r.size() - 2);
      if (!n) break;
      out.append(reinterpret_cast<const char*>(r.data()) + 2, n);
      if (n < 0x3D) break;
    }
    return out;
  }
  std::string Console(int slot, const std::string& line, double wait = 0.7) {
    Poll();                                // a disconnect in the middle of it all is noticed
    Text(slot);
    Bytes f = {'P', 0x21, 0, uint8_t(line.size() + 1)};
    f.insert(f.end(), line.begin(), line.end());
    f.push_back('\r');
    if (!Send(slot, f)) return "(not sent)\n";
    Wait(wait);
    return Text(slot);
  }
  // An FPGA register, -1 if it couldn't be read.
  int Register(int slot, uint8_t reg) {
    for (int k = 0; k < 3; ++k) {
      if (!Send(slot, {'P', 0x0B, reg})) return -1;
      Wait(0.15);
      const Bytes r = Read(slot, 0x0B);
      if (r.size() >= 3 && r[0] == reg) return r[1] | r[2] << 8;
    }
    return -1;
  }

  std::string Name(int i) const {
    const Device& d = dev[i];
    return d.serial.empty() ? "slot " + std::to_string(i) + " (" + d.id + ")" : d.serial + " (slot " + std::to_string(i) + ")";
  }
  std::string Stats(int slot) {
    static const char* const names[15] = {"polls", "resp_ok", "crc_err", "timeouts", "dup", "frames_up", "bytes_up", "drops", "down_frames",
                                          "down_resends", "rssi_dongle", "rssi_device", "device_missed", "device_crc", "ms_since_resp"};
    Bytes r;
    if (!Command(0x23, {uint8_t(slot)}, &r) || r.size() < 60) return "no counters\n";
    std::string s;
    for (int k = 0; k < 15; ++k) s += Format("%s %u ", names[k], unsigned(Rd32(&r[size_t(k) * 4])));
    return s + "\n";
  }
  std::string Timing() {
    Bytes r;
    return Command(0x2D, {0xFF}, &r) ? Hex(r.data(), r.size()) : std::string("no answer");
  }
  int slots() const { return slots_; }
  const std::string& info() const { return info_; }
  const std::string& old() const { return old_; }

 private:
  void Report(const uint8_t* r, int n) {
    if (waiting_ && n >= 3 && r[0] == waiting_ && r[1] == seq_ && answer_.empty()) {
      answer_.assign(r, r + n);
      answer_.resize(64);
      return;
    }
    if (n < 3 || r[1] >= kSlots) return;
    Device& d = dev[r[1]];
    if (r[0] == 0x82 && n >= 5) {          // [0x82][slot][n][seq][where the first item starts][n bytes]
      const int len = std::min<int>(r[2], n - 5), first = r[4];
      int from = 0;
      if (d.packSeq != r[3]) {
        d.frag.clear();
        if (first == 0xFF || first > len) { d.packSeq = -1; return; }
        from = first;
      }
      d.packSeq = (r[3] + 1) & 0xFF;
      d.frag.insert(d.frag.end(), r + 5 + from, r + 5 + len);
      if (!Items(r[1], d)) d.packSeq = -1;
    } else if (r[0] == 0x81) {
      const int len = std::min<int>(r[2], n - 3);
      d.frag.insert(d.frag.end(), r + 3, r + 3 + len);
      Items(r[1], d);
    } else if (r[0] == 0x80) {
      const int len = std::min<int>(r[2], n - 3);
      d.frag.assign(r + 3, r + 3 + len);
      Items(r[1], d);
      d.frag.clear();
    }
  }
  bool Items(int slot, Device& d) {
    size_t i = 0;
    while (i < d.frag.size() && i + 1 + d.frag[i] <= d.frag.size()) {
      const int n = d.frag[i];
      if (!n) { d.frag.clear(); return false; }
      Frame(slot, d, d.frag.data() + i + 1, n);
      i += size_t(1 + n);
    }
    d.frag.erase(d.frag.begin(), d.frag.begin() + long(i));
    return true;
  }
  void Frame(int slot, Device& d, const uint8_t* f, int n) {
    if (f[0] == 0xC4) {
      if (n >= 2 && slot == tagSlot_ && f[1] == tag_ && !haveTagged_) { tagged_.assign(f + 2, f + n); haveTagged_ = true; }
      return;
    }
    if (!d.kinds[f[0]]++ && f[0] != 'p' && f[0] != 'q' && f[0] != 's')
      Event(Name(slot) + Format(" first frame of kind %02x: ", f[0]) + Hex(f, size_t(n)));
    if (f[0] == 'p') ++d.imu;
    if (f[0] == 'r' && n >= 3) d.hits += f[1] | f[2] << 8;
    if (f[0] == 'q' || f[0] == 's') {
      ++d.light; ++d.lightThisLink;
      d.lastLight = Now();
      if (!d.lit) { d.lit = true; Event(Name(slot) + (f[0] == 's' ? " light (2.0)" : " light (1.0)")); }
    }
  }

  hid_device* main_ = nullptr;
  std::vector<hid_device*> itfs_;
  int slots_ = 8;
  std::string info_, old_;
  uint8_t seq_ = 0x80, waiting_ = 0;
  Bytes answer_;
  uint8_t tag_ = 128;
  int tagSlot_ = -1;
  bool haveTagged_ = false;
  Bytes tagged_;
};

std::string Clean(const std::string& s) {  // console text as plain text
  std::string out;
  for (const char c : s)
    if (c == '\n' || c == '\t' || (uint8_t(c) >= 32 && uint8_t(c) < 127)) out += c;
    else if (c != '\r') out += '?';
  if (!out.empty() && out.back() != '\n') out += '\n';
  return out;
}

// Who it is. False: it doesn't answer yet.
bool Identify(Dongle& g, int slot) {
  Device& d = g.dev[size_t(slot)];
  if (d.hwid) return true;
  const Bytes v = g.Read(slot, 0x05);
  if (v.size() < 44 || !Rd32(&v[40])) return false;
  d.build = Rd32(&v[0]);
  d.hwid = Rd32(&v[40]);
  d.text += Format("main firmware 0x%08x, hardware 0x%08x\n", d.build, d.hwid) + "version report " + Hex(v.data(), v.size()) + "\n";
  return true;
}

std::string SerialIn(const std::string& json) {
  const std::string key = "\"device_serial_number\"";
  const size_t k = json.find(key);
  if (k == std::string::npos) return {};
  const size_t a = json.find('"', k + key.size()), b = a == std::string::npos ? a : json.find('"', a + 1);
  return b == std::string::npos ? std::string() : json.substr(a + 1, b - a - 1);
}

// Its own log first: a tracker without light writes a line every 3 s, and what it said when it was turned on is
// only kept for a few minutes.
void SaveLog(Dongle& g, int slot) {
  Device& d = g.dev[size_t(slot)];
  if (d.hwid == kTracker3) {
    std::string best;
    int bestLost = 1 << 20;
    for (int k = 0; k < 2 && bestLost; ++k) {   // again from the start if something was lost on the way
      g.Send(slot, {'P', 0x22, 0x02, 0x00});
      g.Wait(0.1);
      int lost = 0;
      std::string t = g.Text(slot, &lost);
      if (lost < bestLost || best.empty()) { best = std::move(t); bestLost = lost; }
    }
    d.text += "\n---- its log, read " + Clock() + Format(", %d parts lost ----\n", bestLost) + Clean(best);
  }
  d.logged = true;
}

bool LitWithin(Dongle& g, int slot, double seconds) {
  const Device& d = g.dev[size_t(slot)];
  const uint64_t before = d.light;
  return g.Wait(seconds, [&] { return d.light >= before + 5; });
}

void Collect(Dongle& g, int slot) {
  Device& d = g.dev[size_t(slot)];
  const int join = d.joins;
  const auto show = [&](const std::string& what, const std::string& text) { d.text += "\n---- " + what + " (" + Clock() + ") ----\n" + Clean(text); };
  const bool dark = !LitWithin(g, slot, 2.0);
  d.text += "\nlight at " + Clock() + (dark ? ": none\n" : ": yes\n");
  bool borealis = false;
  if (d.hwid == kTracker3) {
    const std::string info = g.Console(slot, "info");
    borealis = info.find("borealis") != std::string::npos;
    show("info", info);
    show("battery", g.Console(slot, "battery update", 1.5));
    show("route", g.Console(slot, "route"));
    show("power get", g.Console(slot, "power get"));
    show("lep", g.Console(slot, "lep"));
    if (borealis) {                        // (stock firmware: only what is known to just print there)
      show("schedule stats", g.Console(slot, "schedule stats"));
      show("schedule beams", g.Console(slot, "schedule beams"));
      show("tasks", g.Console(slot, "tasks"));
      show("config", g.Console(slot, "config", 2.0));
    }
  }
  for (const uint8_t id : {0x01, 0x03, 0x04, 0x0D, 0x13}) {
    if (d.hwid != kTracker3) break;
    const Bytes r = g.Read(slot, id);
    d.text += Format("feature 0x%02x: ", id) + Hex(r.data(), r.size()) + "\n";
  }
  if (borealis) {
    const int before = g.Register(slot, kLightReg);
    const auto state = [](int v) { return v < 0 ? std::string("not read") : Format("0x%04x, light %s", v, v & kLightOn ? "allowed" : "not allowed"); };
    d.text += "\nlight register: " + state(before) + "\n";
    if (!dark) {
      d.verdict = "has light";
    } else {
      show("route wireless, so it decides about its light again", g.Console(slot, "route wireless"));
      const bool again = LitWithin(g, slot, 4.0);
      const int after = g.Register(slot, kLightReg);
      d.text += "light after that: " + std::string(again ? "yes" : "none") + ", register " + state(after) + "\n";
      if (again) {
        d.verdict = "no light, came back when it decided again";
      } else if (after >= 0 && !(after & kLightOn)) {
        const uint16_t on = uint16_t(after | kLightOn);
        g.Send(slot, {'P', 0x0A, kLightReg, uint8_t(on), uint8_t(on >> 8)});
        const bool forced = LitWithin(g, slot, 5.0);
        d.text += "light turned on by hand: " + std::string(forced ? "it works" : "still none") + ", register " + state(g.Register(slot, kLightReg)) + "\n";
        show("battery with it on", g.Console(slot, "battery update", 1.5));
        g.Send(slot, {'P', 0x0A, kLightReg, uint8_t(after), uint8_t(after >> 8)});   // as it was
        d.verdict = forced ? "no light, the tracker itself keeps it off" : "no light, not even when turned on by hand";
      } else {
        d.verdict = after < 0 ? "no light, register not read" : "no light although it's allowed";
      }
      show("its log after the tests", g.Text(slot));
    }
  } else {
    d.verdict = dark ? "no light" : "has light";
  }
  std::string json, error;
  const bool ok = lh::usb::ReadDeviceConfig([&](uint8_t* data, size_t size) {
    const Bytes r = g.Read(slot, data[0], 1);
    if (r.empty() || r.size() + 1 > size) return -1;
    std::copy(r.begin(), r.end(), data + 1);
    return int(r.size() + 1);
  }, &json, &error, true);
  if (ok) {
    if (const std::string s = SerialIn(json); !s.empty()) d.serial = s;
    d.text += "\n---- config ----\n" + json + "\n";
  } else {
    d.text += "\nconfig not read: " + error + "\n";
  }
  // Dropped while being asked: once more when it's back.
  g.Poll();
  d.done = (d.active && d.joins == join) || ++d.tries >= 2;
  d.text += "link: " + g.Stats(slot);
  Event(g.Name(slot) + " " + d.verdict + (d.done ? "" : ", but it disconnected meanwhile"));
  std::string who = d.serial.empty() ? d.id : d.serial;
  Say("  " + who + (borealis ? " (Borealis)" : "") + ": " + d.verdict);
}

std::vector<std::unique_ptr<Dongle>> OpenDongles() {
  std::map<std::string, std::pair<std::string, std::vector<std::pair<int, std::string>>>> found;
  hid_device_info* list = hid_enumerate(kVid, kPid);
  for (auto* e = list; e; e = e->next) {
    std::string serial, product;
    for (const wchar_t* p = e->serial_number; p && *p; ++p) serial += char(*p < 128 ? *p : '?');
    for (const wchar_t* p = e->product_string; p && *p; ++p) product += char(*p < 128 ? *p : '?');
    auto& f = found[serial];
    f.first = product;
    f.second.push_back({e->interface_number, e->path});
  }
  hid_free_enumeration(list);
  std::vector<std::unique_ptr<Dongle>> out;
  for (auto& [serial, f] : found) {
    std::sort(f.second.begin(), f.second.end());
    auto g = std::make_unique<Dongle>();
    g->serial = serial; g->product = f.first;
    if (g->Open(f.second)) out.push_back(std::move(g));
    else Event("dongle " + serial + " doesn't answer");
  }
  return out;
}

fs::path Desktop() {
#ifdef _WIN32
  PWSTR p = nullptr;
  fs::path out;
  if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Desktop, 0, nullptr, &p))) out = p;
  CoTaskMemFree(p);
  return out;
#else
  return fs::path(lh::platform::Home()) / "Desktop";
#endif
}

std::atomic<int> g_enters{0};
bool g_ended = false;
// Waits for the next Enter (the reader thread counts them).
void WaitEnter() {
  const int had = g_enters;
  while (g_enters == had && !g_ended) std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

int Run() {
  std::cout << "openhouse tracker report\n\n";
  Event(std::string("openhouse ") + lh::kVersion + " tracker report");
  if (!lh::platform::VrserverRunning()) {
    Say("SteamVR isn't running. Start it so your base stations are on, then press Enter.");
    WaitEnter();
  }
  Event(lh::platform::VrserverRunning() ? "SteamVR is running" : "SteamVR is not running");
  if (hid_init() != 0) { Say("Couldn't start USB. Press Enter to close."); WaitEnter(); return 1; }
  auto dongles = OpenDongles();
  while (dongles.empty()) {
    Say("No Doorman Dongle found. Plug it in and press Enter.");
    WaitEnter();
    if (g_ended) return 1;
    dongles = OpenDongles();
  }
  for (auto& g : dongles) {
    Event("dongle " + g->product + " " + g->serial + ", info " + g->info());
    g->idle = [&dongles, self = g.get()] { for (auto& o : dongles) if (o.get() != self) o->Pump(); };
  }
  Say("Turn on all your trackers and put them where the base stations can see them.");
  Say("Each one takes about 30 seconds. Don't close this window.\n");

  const int startEnters = g_enters;
  double nextPoll = 0, nextCount = Now() + 10, finishing = 0;
  bool told = false;
  for (;;) {
    bool allGone = true;
    for (auto& g : dongles) { g->Pump(); allGone = allGone && g->gone; }
    if (allGone) { Say("The dongle was unplugged. Saving what we have."); break; }
    if (Now() >= nextPoll) {
      nextPoll = Now() + 0.5;
      for (auto& g : dongles) if (!g->gone) g->Poll();
    }
    if (Now() >= nextCount) {
      nextCount = Now() + 10;
      for (auto& g : dongles)
        for (int i = 0; i < g->slots(); ++i) {
          const Device& d = g->dev[size_t(i)];
          if (d.active) Event(g->Name(i) + Format(" so far: motion %llu, light %llu, unused pulses %llu", (unsigned long long)d.imu, (unsigned long long)d.light, (unsigned long long)d.hits));
        }
    }
    // The next thing to do: logs first, they're only kept for a while.
    Dongle* g = nullptr;
    int slot = -1, on = 0, left = 0;
    bool log = false;
    for (auto& c : dongles) {
      if (c->gone) continue;
      for (int i = 0; i < c->slots(); ++i) {
        const Device& d = c->dev[size_t(i)];
        if (!d.active) continue;
        ++on;
        if (d.done) continue;
        ++left;
        if (Now() - d.since < 10) continue;   // let it start up, and its light come
        if (!d.logged && !log) { g = c.get(); slot = i; log = true; }
        else if (d.logged && !g) { g = c.get(); slot = i; }
      }
    }
    if (g) {
      Device& d = g->dev[size_t(slot)];
      told = false;
      if (log) {
        if (Identify(*g, slot)) { Say("Reading " + d.id + "..."); SaveLog(*g, slot); }
        else if (++d.tries >= 5) { d.logged = d.done = true; d.verdict = "doesn't answer"; Say("  " + d.id + ": doesn't answer"); }
        else d.since = Now() - 5;
      } else {
        d.tries = 0;
        Collect(*g, slot);
      }
      continue;
    }
    if (on && !left && !told) {
      told = true;
      Say("\n" + std::to_string(on) + (on == 1 ? " device is done." : " devices are done.") + " Press Enter to save the report, or turn on another one.");
    }
    if (g_enters != startEnters || g_ended) {
      if (!left) break;
      if (!finishing) { finishing = Now(); Say("Finishing the ones still left first..."); }
      if (Now() - finishing > 600) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  std::string devices, summary = "tracker report:\n";
  for (auto& g : dongles) {
    devices += "==== dongle " + g->product + " " + g->serial + " ====\ninfo " + g->info() + "\ntiming " + (g->gone ? "unplugged" : g->Timing()) + "\n" + g->old();
    for (int i = 0; i < g->slots(); ++i) {
      Device& d = g->dev[size_t(i)];
      if (!d.used) continue;
      devices += "\n\n======== " + g->Name(i) + " ========\n";
      if (!d.joins) { devices += "was off\n"; continue; }
      devices += d.text + "link at the end: " + (g->gone ? "unplugged\n" : g->Stats(i));
      devices += Format("connected %d times, motion %llu, light %llu, unused pulses %llu, frames by kind:", d.joins, (unsigned long long)d.imu, (unsigned long long)d.light, (unsigned long long)d.hits);
      for (const auto& [k, n] : d.kinds) devices += Format(" %02x=%llu", unsigned(k), (unsigned long long)n);
      devices += "\n";
      summary += "  " + g->Name(i) + Format(" firmware 0x%08x: ", d.build) + d.verdict + "\n";
    }
  }
  std::cout << "Saving...\n" << std::flush;
  lh::BugReportOptions o;
  o.summary = summary;
  o.log = "==== timeline ====\n" + g_timeline + "\n" + devices;
  std::string error;
  const std::string saved = lh::SaveBugReport(o, &error);
  if (saved.empty()) { std::cout << "Couldn't save the report. " << error << "\nPress Enter to close.\n" << std::flush; WaitEnter(); return 1; }
  fs::path zip = lh::platform::FsPath(saved);
  std::error_code ec;
  const fs::path desktop = Desktop();
  if (!desktop.empty() && fs::is_directory(desktop, ec)) {
    std::string name = zip.filename().string();
    name.replace(0, std::strlen("openhouse-report"), "tracker-report");
    const fs::path to = desktop / name;
    fs::copy_file(zip, to, ec);            // (it may be another drive: a copy, not a rename)
    if (!ec) { fs::remove(zip, ec); zip = to; }
    else fs::remove(to, ec);
  }
  const auto shown = zip.u8string();
  std::cout << "\nDone! Please send this file:\n" << std::string(shown.begin(), shown.end()) << "\n\nPress Enter to close.\n" << std::flush;
#ifdef _WIN32
  ShellExecuteW(nullptr, L"open", L"explorer.exe", (L"/select,\"" + zip.wstring() + L"\"").c_str(), nullptr, SW_SHOWNORMAL);
#endif
  WaitEnter();
  return 0;
}
}  // namespace

int main() {
#ifdef _WIN32
  SetConsoleOutputCP(CP_UTF8);
#endif
  std::thread([] { std::string l; while (std::getline(std::cin, l)) ++g_enters; g_ended = true; }).detach();
  int r = 1;
  try { r = Run(); } catch (const std::exception& e) { std::cout << "Something went wrong. " << e.what() << "\n" << std::flush; WaitEnter(); }
  std::cout << std::flush;
  std::_Exit(r);                           // the reader thread still waits for a line
}
