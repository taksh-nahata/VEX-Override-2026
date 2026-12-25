#include "main.h"
#include "pros/apix.h"
#include <cmath>
#include <cstdio>

namespace recorder {

// records the robot while you push or drive it through an auton: 20 times a second it stores the odom pose, the lift height and the claw
// state in memory (up to 6 minutes). the data stays in memory after you press R1 + R2 to stop, and it is printed over USB as CSV between
// REC_BEGIN,<rows> and REC_END,<rows> when you TAP THE BRAIN SCREEN (or hold LEFT and press R1 + R2). as many times as you want.
// so: start  pros terminal --output rec.csv  FIRST (a terminal that starts late misses the beginning), then tap the brain screen.
// the terminal can use the controller's USB port: the Brain keeps running while the controller is on the download channel, but the
// controller can't drive the robot until the terminal is closed.
// starting a recording sets the odom pose to 0, 0, 0 like the autons do, so put the robot at the start spot first.
constexpr int MAX_ROWS = 7200;   // 6 minutes at 20 rows a second, about 170 KB
constexpr int SAMPLE_MS = 50;
constexpr int LINE_GAP_MS = 10;  // wired (USB) link: 10 ms per line, ~2.5x faster than the 25 ms the wireless link needed. rows are checksummed and sent twice (forward + reverse), so a few lost rows are recovered; if a print loses many, raise this back to 25
struct Row { std::uint32_t t; float x, y, th, lift; int claw; short d[ALIGN_N]; };   // d: the wall distance sensors in mm, -1 = nothing
Row rows[MAX_ROWS];
volatile bool want = false;          // the button wants a recording
volatile bool active = false;        // recording
volatile bool sending = false;       // printing
volatile bool send_request = false;  // the controller asked for a print
volatile int count = 0;              // rows stored so far
std::uint32_t t_start = 0;            // millis() when the log began, for event times
struct Ev { std::uint32_t t; char tag[8]; float a, b, c; };
constexpr int MAX_EV = 120;
Ev evs[MAX_EV];
volatile int ev_count = 0;
volatile unsigned long rec_id = 0;   // the Brain's clock when the recording started: tells recordings apart
// a REPLAY is a recording the robot makes of itself while a generated auton runs (align::start() begins it, run_selected_auton() ends it). it is
// stored and printed like a recording (tap the brain screen), marked as a replay, and path_to_auton.py compares it with the code it came from:
// where each stop really was against where the code sent it. it never overwrites a recording that has not been printed yet.
volatile bool want_replay = false;
volatile bool is_replay = false;     // the rows in memory are a replay
volatile bool unsent = false;        // the rows in memory have not been printed yet
volatile bool replay_skipped = false;
// MARK: a person stands next to the robot while you push it, and the distance sensors would read their legs. so while RECORDING the sensor columns are -1 except for
// the half second after a mark (DOWN on the controller, 1 s after the press so you can step away). those rows also carry flag bit 3. a replay logs the sensors all the time.
constexpr std::uint32_t MARK_DELAY_MS = 1000, MARK_MS = 500, AUTO_MARK_MS = 3000;
volatile std::uint32_t mark_at = 0;   // when the reading window opens (0 = no mark waiting)
volatile bool mark_done = false;

// every line carries the recording's id, its row number and a checksum, so the computer can throw away lines that arrive damaged, notice rows
// that never arrived, and fill the holes from a second print. (the link from the Brain to the computer drops data when it is sent fast.)
// it prints the whole recording TWICE by itself, the second time backwards. the link loses data in bursts, and the worst burst is right at the
// start of a print (the terminal waking up), so the rows lost at the start of pass 1 are the last ones sent in pass 2, and the other way round.
// the computer merges the passes, so one tap is normally enough. a few SYNC lines after each REC_BEGIN take that start-up loss instead of data.
// the checksum on every line is a Fletcher-16 (catches swapped and changed characters, which a plain sum does not), and REC_END carries the sum of
// every row's checksum, so the computer can prove that what it merged is exactly what was recorded.
unsigned fletcher16(const char* s, int len) {
  unsigned a = 0, b = 0;
  for (int k = 0; k < len; k++) { a = (a + static_cast<unsigned char>(s[k])) % 255; b = (b + a) % 255; }
  return (b << 8) | a;
}

int format_row(char* line, unsigned long id, int i, const Row& r) {   // the row as a line without its checksum; returns the length
  int len = std::snprintf(line, 128, "D,%lu,%d,%lu,%ld,%ld,%ld,%ld,%d", id, i, static_cast<unsigned long>(r.t), std::lround(r.x * 10),
                          std::lround(r.y * 10), std::lround(r.th * 10), std::lround(r.lift * 100), r.claw);
  for (int k = 0; k < ALIGN_N && len < 120; k++) len += std::snprintf(line + len, 128 - len, ",%d", r.d[k]);
  if (len >= 128) len = 127;
  return len;
}

unsigned print_row(unsigned long id, int i, const Row& r) {   // prints one row, returns its checksum
  char line[128];
  int len = format_row(line, id, i, r);
  unsigned cs = fletcher16(line, len);
  std::printf("%s*%04X\n", line, cs);
  return cs;
}

// the sensors' places on the robot, so the computer can work out where the start really was (x, y, direction, all times 10), checksummed like a row
void print_sensors(unsigned long id) {
  char line[128];
  int len = std::snprintf(line, sizeof line, "S,%lu", id);
  for (int k = 0; k < ALIGN_N; k++)
    len += std::snprintf(line + len, sizeof line - len, ",%ld,%ld,%ld", std::lround(ALIGN_SENSORS[k].x * 10), std::lround(ALIGN_SENSORS[k].y * 10),
                         std::lround(ALIGN_SENSORS[k].deg * 10));
  std::printf("%s*%04X\n", line, fletcher16(line, len));
}

// what kind of recording this is (1 = a replay of an auton), checksummed like a row
void print_kind(unsigned long id) {
  char line[48];
  int len = std::snprintf(line, sizeof line, "K,%lu,%d", id, is_replay ? 1 : 0);
  std::printf("%s*%04X\n", line, fletcher16(line, len));
}

void send() {
  sending = true;
  int n = count;
  unsigned long id = rec_id;
  for (int pass = 0; pass < 2; pass++) {
    std::printf("\nREC_BEGIN,%lu,%d\n", id, n);
    pros::delay(300);
    for (int s = 0; s < 4; s++) { std::printf("SYNC\n"); pros::delay(LINE_GAP_MS); }
    print_sensors(id);
    pros::delay(LINE_GAP_MS);
    print_kind(id);
    pros::delay(LINE_GAP_MS);
    unsigned total = 0;
    for (int j = 0; j < n; j++) {
      int i = pass == 0 ? j : n - 1 - j;
      total += print_row(id, i, rows[i]);
      pros::delay(LINE_GAP_MS);
    }
    for (int e = 0; e < ev_count; e++) {
      char line[96];
      int len = std::snprintf(line, sizeof line, "V,%lu,%lu,%s,%ld,%ld,%ld", id, static_cast<unsigned long>(evs[e].t), evs[e].tag, std::lround(evs[e].a * 100), std::lround(evs[e].b * 100), std::lround(evs[e].c * 100));
      std::printf("%s*%04X\n", line, fletcher16(line, len));
      pros::delay(LINE_GAP_MS);
    }
    std::printf("REC_END,%lu,%d,%u\n", id, n, total & 0xFFFF);
    pros::delay(300);
  }
  unsent = false;
  sending = false;
}

// ONE-TIME LINK TEST (tap the brain screen with nothing recorded, terminal open): the same 200 made-up rows at faster and faster speeds, the first
// four normally, the last three with blocking writes (the Brain waits for the link instead of dropping data). run  python tools/path_to_auton.py
// --linktest rec.csv  on the capture: it shows how many rows of each speed arrived, and which is the fastest that lost nothing.
// the id of each print is its gap in ms (+1000 for blocking writes).
// SD BACKUP: while a recording runs, the rows are appended to /usd/rec_<id>.csv every 2 s (same lines as the USB print, same checksums). if the Brain is switched off or the program
// stopped in the middle of a recording, everything up to the last 2 s is on the card: take the card out and run  python tools/path_to_auton.py rec_<id>.csv name --force
FILE* sd = nullptr;
int sd_done = 0;
void sd_write(bool final) {
  if (!pros::usd::is_installed()) return;
  if (!sd) {
    char name[40];
    std::snprintf(name, sizeof name, "/usd/rec_%lu.csv", rec_id);
    sd = std::fopen(name, "w");
    if (!sd) return;
    std::fprintf(sd, "REC_BEGIN,%lu,0\n", rec_id);
    char l[128];   // the same sensor-places and kind lines the USB print has, so a card file converts like a capture
    int m = std::snprintf(l, sizeof l, "S,%lu", rec_id);
    for (int k = 0; k < ALIGN_N; k++)
      m += std::snprintf(l + m, sizeof l - m, ",%ld,%ld,%ld", std::lround(ALIGN_SENSORS[k].x * 10), std::lround(ALIGN_SENSORS[k].y * 10), std::lround(ALIGN_SENSORS[k].deg * 10));
    std::fprintf(sd, "%s*%04X\n", l, fletcher16(l, m));
    m = std::snprintf(l, sizeof l, "K,%lu,%d", rec_id, is_replay ? 1 : 0);
    std::fprintf(sd, "%s*%04X\n", l, fletcher16(l, m));
    sd_done = 0;
  }
  int n = count;
  char line[128];
  for (; sd_done < n; sd_done++) {
    int len = format_row(line, rec_id, sd_done, rows[sd_done]);
    std::fprintf(sd, "%s*%04X\n", line, fletcher16(line, len));
  }
  if (final) {   // the diagnostic events go last
    for (int e = 0; e < ev_count; e++) {
      int len = std::snprintf(line, sizeof line, "V,%lu,%lu,%s,%ld,%ld,%ld", rec_id, static_cast<unsigned long>(evs[e].t), evs[e].tag, std::lround(evs[e].a * 100), std::lround(evs[e].b * 100), std::lround(evs[e].c * 100));
      std::fprintf(sd, "%s*%04X\n", line, fletcher16(line, len));
    }
  }
  std::fflush(sd);
  if (final) { std::fclose(sd); sd = nullptr; }
}

void link_test() {
  sending = true;
  const int gaps[] = {25, 12, 6, 3, 6, 3, 1};
  for (int s = 0; s < 7; s++) {
    bool blocking = s >= 4;
    pros::c::fdctl(1, blocking ? SERCTL_BLKWRITE : SERCTL_NOBLKWRITE, NULL);   // 1 = stdout
    unsigned long id = gaps[s] + (blocking ? 1000 : 0);
    std::printf("\nREC_BEGIN,%lu,200\n", id);
    pros::delay(300);
    for (int k = 0; k < 4; k++) { std::printf("SYNC\n"); pros::delay(25); }
    unsigned total = 0;
    for (int i = 0; i < 200; i++) {
      Row r = {static_cast<std::uint32_t>(i * 50), i * 0.1f, i * 0.2f, i * 0.5f, 5.0f, static_cast<std::uint8_t>(i / 50 % 2)};
      for (int k = 0; k < ALIGN_N; k++) r.d[k] = -1;
      total += print_row(id, i, r);
      pros::delay(gaps[s]);
    }
    std::printf("REC_END,%lu,200,%u\n", id, total & 0xFFFF);
    pros::delay(500);
  }
  pros::c::fdctl(1, SERCTL_NOBLKWRITE, NULL);
  sending = false;
}

void initialize() {
  static pros::Task logger([] {
    std::uint32_t t0 = 0, next = 0;
    bool touched = false;
    while (true) {
      std::uint32_t now = pros::millis();
      if ((want || want_replay) && !active && !sending) {   // never starts in the middle of a print
        is_replay = !want;
        mark_at = 0;
        if (!is_replay) {   // a replay keeps the odom the auton set up
          if (!chassis.odom_enabled()) chassis.odom_enable(true);
          align::Pose origin;
          bool known = align::field_start(origin);   // where the robot starts (the auton's, or the default), the frame of this recording's odom
          chassis.odom_xyt_set(0_in, 0_in, 0_deg);
          if (known) align::snap_begin(origin);      // the wall snap keeps the recorded path honest while you push
        }
        if (!is_replay) mark_at = now + AUTO_MARK_MS;   // the start reading takes itself: you press R1 + R2 and step back. DOWN takes another one (a person standing there when this one is taken is why DOWN exists)
        t0 = now;
        t_start = now;
        ev_count = 0;
        rec_id = now;
        next = now;
        count = 0;
        active = true;
      }
      if (active) {
        if ((!want && !want_replay) || count >= MAX_ROWS) {   // stopped, or memory full
          want = false;
          want_replay = false;
          unsent = !is_replay && count > 0;   // a replay log is only the latest run, the next one may overwrite it. a recording may not be lost
          if (!is_replay) align::snap_end();
          sd_write(true);   // a replay is written once, at the end (never during the run: a card write could stall the drive)
          active = false;
        } else if (now >= next) {
          const char* st = claw::state_name();   // closing / closed / holding = 1, opening / open = 0
          bool closed = st[0] == 'c' || st[0] == 'h';
          int c = count;
          bool marking = !is_replay && mark_at && now >= mark_at && now < mark_at + MARK_MS;
          if (mark_at && now >= mark_at + MARK_MS) { mark_at = 0; mark_done = true; }
          rows[c] = {now - t0, static_cast<float>(chassis.odom_x_get()), static_cast<float>(chassis.odom_y_get()),
                     static_cast<float>(chassis.odom_theta_get()), static_cast<float>(lift::claw_distance_in()),
                     closed | (toggles::spinning() << 1) | ((closed && claw::gripped()) << 2) | (marking << 3) | (lift::is_homing() << 4) | (static_cast<int>(std::lround(lift::target() * 2)) << 5)};   // bit 0 = claw closed, bit 1 = a toggle is spinning, bit 2 = the claw closed ON something (its current spiked), bit 3 = a deliberate sensor reading (mark)
          for (int k = 0; k < ALIGN_N; k++) rows[c].d[k] = is_replay || marking ? static_cast<short>(align::raw_mm(k)) : -1;
          count = c + 1;
          if (!is_replay && count % 40 == 0) sd_write(false);
          next += SAMPLE_MS;
          if (static_cast<int>(now - next) > 4 * SAMPLE_MS) next = now + SAMPLE_MS;   // fell far behind: don't try to catch up with a burst
        }
      }
      // polled every 10 ms so even a quick tap is seen
      bool tap = pros::screen::touch_status().touch_status == pros::E_TOUCH_PRESSED;
      if (!active && ((tap && !touched) || send_request)) {
        send_request = false;
        if (testbot::has_data()) testbot::print();   // the TEST run's results (until the next reboot)
        else if (count == 0) link_test();   // nothing recorded yet: the one-time test of the USB link
        else send();
      }
      touched = tap;
      pros::delay(10);
    }
  });
}

void toggle() { want = !want; }
void mark() { if (active && !is_replay) mark_at = pros::millis() + MARK_DELAY_MS; }
bool mark_taken() { bool d = mark_done; mark_done = false; return d; }
void replay_begin() {
  replay_skipped = unsent || active || sending;   // never overwrite a recording that has not been printed
  if (!replay_skipped) want_replay = true;
}
void replay_end() { want_replay = false; }
void event(const char* tag, double a, double b, double c) {
  if (!active || ev_count >= MAX_EV) return;
  Ev& e = evs[ev_count];
  e.t = pros::millis() - t_start;
  std::snprintf(e.tag, sizeof e.tag, "%s", tag);
  e.a = static_cast<float>(a); e.b = static_cast<float>(b); e.c = static_cast<float>(c);
  ev_count = ev_count + 1;
}
bool replaying() { return active && is_replay; }
bool replay_not_logged() { return replay_skipped; }
void resend() { send_request = true; }

bool recording() { return active && !is_replay; }   // a replay capture is not "recording": no buzz, no REC text
bool busy() { return sending; }
int rows_stored() { return count; }
bool pending() { return recording() || (unsent && !sending); }
bool row_pose(int i, double& x, double& y, double& th) {
  if (i < 0 || i >= count) return false;
  x = rows[i].x; y = rows[i].y; th = rows[i].th;
  return true;
}

}  // namespace recorder
