// The robot's real program with a pretend chip around it, as a library for robot.py. robot.py puts the forward declarations in front, as Arduino does.
#include "ino.cpp"

Clock CLOCK;
thread_local bool STEPPING = false;
std::mutex QUEUE;
Pretend WIRES;
static std::mutex WEB;

static std::string plain(const char* s, size_t n) {
  std::string o;
  for (size_t i = 0; i < n; i++)
    if (s[i] == '%' && i + 2 < n) { char h[3] = {s[i + 1], s[i + 2], 0}; o += (char)strtol(h, nullptr, 16); i += 2; } else o += s[i] == '+' ? ' ' : s[i];
  return o;
}

extern "C" {
void b_start(int docked) {
  Preferences::kept["place/docked"] = docked;
  setup();
  std::unique_lock<std::mutex> l(CLOCK.m);
  CLOCK.moved.wait(l, [] { return CLOCK.resting; });
  CLOCK.started = true;
}
// 20 ms. rate: how fast the body really turns. -> what each servo is told, and whether it gets pulses at all (bit j = joint j)
int b_step(float rate, float* q) {
  STEPPING = true;
  { std::lock_guard<std::mutex> l(WIRES.m); WIRES.rate = rate; }
  {
    std::unique_lock<std::mutex> l(CLOCK.m);
    CLOCK.ms += 20; CLOCK.turns++; CLOCK.resting = false; CLOCK.moved.notify_all();
    CLOCK.moved.wait(l, [] { return CLOCK.resting; });
  }
  if (WEB.try_lock()) { loop(); WEB.unlock(); }
  int on = 0;
  std::lock_guard<std::mutex> l(WIRES.m);
  for (int j = 0; j < NJ; j++) {                  // back from the pulse's length to the joint's angle
    const uint8_t* r = WIRES.servo + 4 * SERVO_MAP[j].channel;
    if (r[3] & 0x10 || !(r[0] | r[1] | r[2] | r[3])) { q[j] = motion.out[j]; continue; }
    const int us = lroundf(((r[2] | r[3] << 8) - (r[0] | r[1] << 8)) * 20000 / 4096.0f);
    q[j] = SERVO_MAP[j].centre + SERVO_MAP[j].dir * (us - SERVO_MID_US) * 90.0f / SERVO_US_PER_90;
    on |= 1 << j;
  }
  return on;
}
// One request, answered by the robot's own handler. -> the code; the answer goes to out
int b_ask(int post, const char* path, const char* query, char* out, int size) {
  std::lock_guard<std::mutex> l(WEB);
  server.how = post ? HTTP_POST : HTTP_GET; server.path = path; server.args.clear(); server.code = 0; server.body.clear();
  for (const char* p = query; *p;) {
    const char* e = strchr(p, '&'); if (!e) e = p + strlen(p);
    const char* q = (const char*)memchr(p, '=', e - p); if (!q) q = e;
    if (q > p) server.args[plain(p, q - p)] = q < e ? plain(q + 1, e - q - 1) : "";
    p = *e ? e + 1 : e;
  }
  auto f = server.on_.find(path);
  if (f != server.on_.end()) f->second(); else server.lost();
  snprintf(out, size, "%s", server.body.c_str());
  return server.code;
}
void b_unplug(int board, int gyro) { std::lock_guard<std::mutex> l(WIRES.m); WIRES.board = !board; WIRES.gyro = !gyro; }
void b_mic(int on) { listening = on; }
void b_eyes(char* out, int size) { eyes.line(out, size); }
}
