// The board's program, built for a laptop: the same brain.h, the same serial
// protocol, over stdin/stdout. hil.py can fly against it (--brain exe:PATH)
// to check the C++ port without a board.
//
//   zig c++ -O2 -DBRAIN_DOUBLE host.cpp -o brain_double.exe   (matches Python)
//   zig c++ -O2 host.cpp -o brain_float.exe                   (what the board runs)

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../brain/brain.h"

int main() {
  static brain::Brain b;
  char line[512];
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  std::printf("READY\n");
  std::fflush(stdout);
  while (std::fgets(line, sizeof line, stdin)) {
    double v[12] = {0};
    int n = 0;
    char* p = line + 1;
    while (n < 12) {
      char* e;
      double d = std::strtod(p, &e);
      if (e == p) break;
      v[n++] = d;
      p = e;
    }
    if (line[0] == 'P') {
      std::printf("READY\n");
    } else if (line[0] == 'R' && n >= 7) {
      b.reset(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
      std::printf("OK\n");
    } else if (line[0] == 'S' && n >= 9) {
      auto t0 = std::chrono::steady_clock::now();
      brain::Out o = b.step(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
      long us = (long)std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - t0).count();
      std::printf("C %.17g %.17g %.17g %.17g %.17g %.17g %d %ld\n", (double)o.turn, (double)o.k,
                  (double)o.mu_gust, (double)o.wx, (double)o.wy, (double)o.wind_sigma, o.phase, us);
    } else {
      std::printf("ERR\n");
    }
    std::fflush(stdout);
  }
  return 0;
}
