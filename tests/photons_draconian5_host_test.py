"""zt photons_draconian5_host_test. Compile the production selector."""
import os
from pathlib import Path
import subprocess
import tempfile

SRC = r"""
#include "photons_draconian.h"
#include <cassert>
#include <initializer_list>

using S = draconian_state_t;
static void check(std::initializer_list<unsigned> bins, int left, int right,
                  unsigned start = 0) {
    photons_envelope_histogram_t h{};
    h.origin_cycles = 3070 - start;
    unsigned i = start;
    for (auto n : bins) {
        h.bins[i++] = n;
        h.count += n;
    }
    uint32_t lo, hi;
    assert(draconian_peak(h, lo, hi) == S::KEEP);
    assert(lo == 3070u + left && hi == 3070u + right);
}

int main() {
    // One possible one-cycle realization of the first displayed row.
    check({31,0,1,0,1,0,62,0,1595,0,118,0,1}, 2, 12, 50);
    check({31,1,1,62,500,118,1,7}, 1, 6);
    check({1,0,0,3,9,4,0,0,1}, 3, 5);
    check({2,0,3,0,9,0,4,0,2}, 0, 8);
    check({5,1,5}, 0, 1);
    check({3,9,9,4}, 0, 3, 124);
    check({30,0,0,0,19,20}, 4, 5);
    check({1}, 0, 0);
    photons_envelope_histogram_t h{};
    uint32_t lo, hi;
    assert(draconian_peak(h, lo, hi) == S::EMPTY);
    h.bins[0] = 90;
    h.underflow = 1;
    h.count = 91;
    assert(draconian_peak(h, lo, hi) == S::CLIPPED);
}
"""

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "draconian5"
    fw = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"
    subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2",
                    "-I", str(fw), "-x", "c++", "-", "-o", str(exe)],
                   input=SRC, text=True, check=True)
    subprocess.run([str(exe)], check=True)
print("PASS DRACONIAN V: valleys, gaps, ties, edges, mass and censoring")
