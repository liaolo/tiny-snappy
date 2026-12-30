// Runs the firmware's own player, clip tables and servo table on a computer. tests/run.sh builds and runs it.
//   host_test          checks everything, exits 1 on a failure
//   host_test NAME...  plays those commands in turn, as the robot would, and prints the angles 50 times a second
#include <cstdio>
#include <cstdlib>
#include <set>

#include "clips.h"                   // of the firmware given with -I; ONE_BOARD: firmware/tiny-snappy-one
#include "servo-map.h"

static int bad = 0;
#define CHECK(ok, ...) do { if (!(ok)) { bad++; printf("FAIL " __VA_ARGS__); printf("\n"); } } while (0)

#ifdef ONE_BOARD
static Player make() { return Player(CLIPS, CLIP_COUNT, POSES, CLIP_RISE, CLIP_SIT, CLIP_CLAWS_UP, CLIP_CLAWS_DOWN, MAX_JOINT_RATE, CLIP_REST_DOWN, CLIP_REST_UP); }
#else
static Player make() { return Player(CLIPS, CLIP_COUNT, POSES, CLIP_RISE, CLIP_SIT, CLIP_CLAWS_UP, CLIP_CLAWS_DOWN, MAX_JOINT_RATE); }
#endif
static const float DT = 0.02f;
static const struct NoTest { int16_t t[NJ]; NoTest() { for (int16_t& x : t) x = -1; } operator const int16_t*() const { return t; } } NO_TEST;
static const float APART[2] = {0, 0};

static void safe(const float* want, const float* least, const int16_t* test, const int8_t* flip, float* q) {
  int8_t dir[NJ];
  for (int j = 0; j < NJ; j++) dir[j] = flip ? flip[j] : SERVO_MAP[j].dir;
  safeAngles(SERVO_MAP, dir, want, least, test, q);
}
// What must hold for anything sent to the servos
static void checkSafe(const float* q, const float* least, const char* what) {
  const float D = 0.0174533f, E = 0.002f;
  for (int j = 0; j < NJ; j++) CHECK(q[j] >= SERVO_MAP[j].lo / 1000.0f - E && q[j] <= SERVO_MAP[j].hi / 1000.0f + E, "%s: joint %d at %.3f", what, j, q[j]);
  for (int s = 0; s < 2; s++) {
    float m = q[MIDDLE_HIP[s]] * (s ? -1 : 1);
    CHECK(hipGap(q, s) >= least[s] - E && least[s] >= -3.1f * D, "%s: hips %d too close: %.3f", what, s, hipGap(q, s));
    CHECK(m >= -35 * D - E && m <= 24 * D + E, "%s: middle hip %d at %.1f", what, s, m / D);
    for (int j : {MIDDLE_HIP[s] + 1, REAR_HIP[s] + 1}) CHECK(q[j] * (s ? -1 : 1) >= -15 * D - E && q[j] * (s ? -1 : 1) <= 85 * D + E, "%s: lift %d", what, j);
  }
}

static void watch(Player& p, int ticks, const char* what) {
  for (int k = 0; k < ticks; k++) {
    float was[NJ], sentWas[NJ], sent[NJ];
    memcpy(was, p.out, sizeof(was));
    safe(p.out, p.least, NO_TEST, nullptr, sentWas);
    p.tick(DT);
    safe(p.out, p.least, NO_TEST, nullptr, sent);
    checkSafe(sent, p.least, what);
    for (int s = 0; s < 2; s++) {                         // closer than 0 only where the movement itself, as recorded, is
      float closest = 0;
      if (p.playing() >= 0) for (int k = 0; k < CLIPS[p.playing()].count; k++) {
        float f[NJ];
        for (int j = 0; j < NJ; j++) f[j] = CLIPS[p.playing()].frames[k][j] / 1000.0f;
        closest = fminf(closest, hipGap(f, s));
      }
      CHECK(p.least[s] >= closest - 1e-4f, "%s: hips %d may come closer than recorded", what, s);
    }
    for (int j = 0; j < NJ; j++) CHECK(fabsf(sent[j] - sentWas[j]) <= MAX_JOINT_RATE * DT + 0.03f, "%s: servo %d jumps %.3f rad", what, j, sent[j] - sentWas[j]);
    for (int j = 0; j < NJ; j++) {
      CHECK(std::isfinite(p.out[j]), "%s: joint %d not finite", what, j);
      CHECK(fabsf(p.out[j] - was[j]) <= MAX_JOINT_RATE * DT + 1e-4f, "%s: joint %d jumps %.3f rad", what, j, p.out[j] - was[j]);
      int us = jointToMicros(SERVO_MAP[j], SERVO_MAP[j].dir, p.out[j], 0, 1500, 1000);
      CHECK(us >= 500 && us <= 2500, "%s: joint %d pulse %d", what, j, us);
    }
  }
}

int main(int argc, char** argv) {
  if (argc > 1) {
    Player p = make();
    if (getenv("SPEED")) p.speed = atof(getenv("SPEED"));
    for (int i = 1; i < argc; i++) {
      char* colon = strchr(argv[i], ':');
      float seconds = colon ? atof(colon + 1) : 0;
      if (colon) *colon = 0;
      if (!strcmp(argv[i], "stand")) p.goTo(STANDING);
      else if (!strcmp(argv[i], "sit")) p.goTo(SITTING);
      else if (!strcmp(argv[i], "stop")) p.stop();
#ifdef ONE_BOARD
      else if (!strcmp(argv[i], "rest")) p.rest();
#endif
      else p.play(p.find(argv[i]));
      int k = 0;
      do {
        p.tick(DT);
        float sent[NJ];
        safe(p.out, p.least, NO_TEST, nullptr, sent);
        printf("%s %d", argv[i], p.playing());
        for (float q : sent) printf(" %.4f", q);
        puts("");
      } while (++k < 3000 && (seconds ? k * DT < seconds : !p.still()));
    }
    return 0;
  }

  // the tables
  std::set<int> plugs;
  for (int j = 0; j < NJ; j++) {
    const ServoDef& s = SERVO_MAP[j];
    plugs.insert(s.board * 100 + s.channel);
#ifdef ONE_BOARD
    // Build it and the wiring table: left board 0-8, right board (turned round) 15 down to 7: middle leg, rear leg, arm
    static const struct { const char* joint; int board, channel; } PLUG[NJ] = {
      {"LM_J0", 0, 0}, {"LM_J1", 0, 1}, {"LM_J2", 0, 2}, {"LR_J0", 0, 3}, {"LR_J1", 0, 4}, {"LR_J2", 0, 5}, {"LF_J0", 0, 6}, {"LF_J1", 0, 7}, {"LF_J4", 0, 8},
      {"RM_J0", 1, 15}, {"RM_J1", 1, 14}, {"RM_J2", 1, 13}, {"RR_J0", 1, 12}, {"RR_J1", 1, 11}, {"RR_J2", 1, 10}, {"RF_J0", 1, 9}, {"RF_J1", 1, 8}, {"RF_J4", 1, 7}};
    CHECK(!strcmp(s.joint, PLUG[j].joint) && s.board == PLUG[j].board && s.channel == PLUG[j].channel, "%s: wrong plug, %d on board %d", s.joint, s.channel, s.board);
#else
    CHECK(s.board == 0 ? s.channel < 16 : s.channel < 6, "%s: no such plug", s.joint);
#endif
    CHECK(s.dir == 1 || s.dir == -1, "%s: direction", s.joint);
    CHECK(s.lo < s.centre && s.centre < s.hi && s.hi - s.lo <= 3143, "%s: limits", s.joint);
    // centre is 1500 us; angle and pulse go the same way for +1 and opposite ways for -1; limits and trim hold
    CHECK(jointToMicros(s, 1, s.centre / 1000.0f, 0, 1500, 1000) == 1500, "%s: centre", s.joint);
    int up = jointToMicros(s, 1, s.centre / 1000.0f + 0.1f, 0, 1500, 1000), dn = jointToMicros(s, -1, s.centre / 1000.0f + 0.1f, 0, 1500, 1000);
    CHECK(up == 1564 && dn == 1436, "%s: slope %d %d", s.joint, up, dn);
    CHECK(jointToMicros(s, 1, 99, 0, 1500, 1000) <= 2500 && jointToMicros(s, 1, -99, -30, 1500, 1000) >= 500, "%s: runs out of travel", s.joint);
    CHECK(jointToMicros(s, 1, s.centre / 1000.0f, 9, 1500, 1000) == 1600, "%s: trim", s.joint);
  }
  CHECK(plugs.size() == NJ, "two servos share a plug");
  for (int i = 0; i < CLIP_COUNT; i++) {
    const Clip& c = CLIPS[i];
    float worst = 0;
    for (int k = 0; k < c.count; k++)
      for (int j = 0; j < NJ; j++) {
        CHECK(c.frames[k][j] >= SERVO_MAP[j].lo && c.frames[k][j] <= SERVO_MAP[j].hi, "%s: frame %d joint %d outside its limits", c.name, k, j);
        if (c.loop && k == 0) {
          float seam = abs(c.frames[0][j] - c.frames[c.count - 1][j]) * c.hz / 1000.0f;
          worst = fmaxf(worst, seam);
        }
      }
    CHECK(worst <= MAX_JOINT_RATE * 1.05f, "%s: seam %.1f rad/s", c.name, worst);
  }

  // the limits hold for any angles at all, and for "Test" by hand whichever way the servo turns
  srand(2);
  for (int n = 0; n < 200000; n++) {
    float want[NJ], q[NJ];
    int8_t dir[NJ];
    int16_t test[NJ];
    for (int j = 0; j < NJ; j++) {
      want[j] = n % 3 == 2 ? POSES[rand() % 3][j] / 1000.0f : (rand() % 8000 - 4000) / 1000.0f;
      if (n % 1000 == 0) want[j] = NAN;
      dir[j] = rand() % 2 ? 1 : -1;
      test[j] = n % 3 && rand() % 4 == 0 ? rand() % 181 : -1;
    }
    safe(want, APART, test, dir, q);
    checkSafe(q, APART, "any angles");
    // one servo that turns the other way from what the table says: its joint really goes to the mirror image about its middle
    int j = rand() % NJ;
    int16_t one[NJ];
    memcpy(one, NO_TEST, sizeof(one));
    one[j] = rand() % 181;
    const int16_t* pose = POSES[rand() % 3];
    for (int i = 0; i < NJ; i++) want[i] = n % 2 ? SERVO_MAP[i].centre / 1000.0f : pose[i] / 1000.0f;
    safe(want, APART, one, dir, q);
    checkSafe(q, APART, "test");
    q[j] = 2 * SERVO_MAP[j].centre / 1000.0f - q[j];
    checkSafe(q, APART, "test, servo turning the other way");
  }

  // every movement from every posture, then stop, then sit: ends where it should, never jumps
  for (int i = 0; i < CLIP_COUNT; i++)
    for (int from = 0; from < 3; from++) {
      Player p = make();
      p.speed = from == 0 ? 0.3f : (from == 1 ? 0.7f : 1.2f);
      p.goTo((Posture)from);
      watch(p, 2500, "getting ready");
      CHECK(p.still() && p.posture() == from, "posture %d not reached", from);
      p.play(i);
      watch(p, 3500, CLIPS[i].name);
      if (CLIPS[i].loop) CHECK(p.playing() == i, "%s from %d: not looping", CLIPS[i].name, from);
      else CHECK(p.still() && p.posture() == CLIPS[i].to, "%s from %d: did not finish", CLIPS[i].name, from);
      p.stop();
      watch(p, 150, "stopping");
      CHECK(p.still() || p.speed < 0.5f, "%s: did not stop", CLIPS[i].name);
      p.goTo(SITTING);
      watch(p, 3500, "sitting");
      CHECK(p.still() && p.posture() == SITTING, "%s: did not sit after", CLIPS[i].name);
    }

#ifdef ONE_BOARD
  // the quick rest, from every posture and out of every walk: down in 2 s, up in 2 s, and Snappy's own sit still works
  for (int i = 0; i < CLIP_COUNT; i++) {
    if (CLIPS[i].from == ANY) continue;
    Player p = make();
    p.speed = 0.7f;
    p.play(i);
    watch(p, 2000, "before a rest");
    p.stop();
    p.rest();
    for (int k = 0; k < 900 && !p.still(); k++) watch(p, 1, "resting");
    CHECK(p.still() && p.posture() == SITTING, "%s: no rest after it", CLIPS[i].name);
    if (CLIPS[i].to != SITTING) CHECK(p.rested(), "%s: took the slow way", CLIPS[i].name);
    p.goTo(STANDING);
    int k = 0;
    for (; k < 900 && !p.still(); k++) watch(p, 1, "getting up");
    CHECK(p.posture() == STANDING && (CLIPS[i].to == SITTING || k <= 100), "%s: getting up took %d ticks", CLIPS[i].name, k);
    p.goTo(SITTING);
    watch(p, 900, "Snappy's sit");
    CHECK(p.still() && !p.rested(), "%s: not Snappy's own sit", CLIPS[i].name);
  }
#endif

  // orders arriving at random, as from someone mashing buttons
  srand(1);
  {
    Player p = make();                       // fallen over in the middle of a walk
    p.play(p.find("forward"));
    watch(p, 800, "walking");
    p.play(p.find("get_up"));
    p.tick(DT);
    CHECK(p.playing() == p.find("get_up"), "get_up did not start at once");
    watch(p, 600, "get_up");
    CHECK(p.still() && p.posture() == STANDING, "get_up did not end standing");
  }
  Player p = make();
  for (int k = 0; k < 4000; k++) {
    int r = rand() % (CLIP_COUNT + 4);
    if (r < CLIP_COUNT) p.play(r);
    else if (r == CLIP_COUNT) p.stop();
#ifdef ONE_BOARD
    else if (rand() % 3 == 0) p.rest();
#endif
    else p.goTo((Posture)(r - CLIP_COUNT - 1));
    watch(p, rand() % 120, "random orders");
  }
  p.goTo(SITTING);
  watch(p, 3000, "last sit");
  CHECK(p.still() && p.posture() == SITTING, "stuck after random orders");

  printf(bad ? "%d checks failed\n" : "all checks passed: %d clips, %d servos\n", bad ? bad : CLIP_COUNT, NJ);
  return bad ? 1 : 0;
}
