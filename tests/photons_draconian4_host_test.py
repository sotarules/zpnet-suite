"""Build and exercise the production DRACONIAN IV selector on the host."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SRC = r"""
#include "photons_draconian.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <utility>

using S = draconian_state_t;
static photons_envelope_histogram_t h;
static uint32_t lo, hi;
static S cut(std::initializer_list<std::pair<unsigned, unsigned>> bins,
             unsigned under=0, unsigned over=0, unsigned origin=3000) {
    h = {};
    h.origin_cycles = origin;
    h.underflow = under;
    h.overflow = over;
    h.count = under + over;
    for (auto [x,n] : bins) {
        assert(x >= origin && x-origin < PHOTONS_ENVELOPE_BINS);
        h.bins[x-origin] += n;
        h.count += n;
    }
    return draconian_largest(h, lo, hi);
}

int main() {
    assert(cut({}) == S::EMPTY && !lo && !hi);
    // Integrated population mass wins, not largest individual bin.
    assert(cut({{3034,410},{3050,50},{3078,300},{3079,400},{3080,100}})
           == S::KEEP && lo==3078 && hi==3080);
    uint64_t n=0, sum=0, sq=0;
    for (uint32_t x=lo; x<=hi; ++x) {
        const uint64_t count=h.bins[x-h.origin_cycles];
        n+=count; sum+=count*x; sq+=count*x*x;
    }
    assert(h.count==1260 && n==800 && sum==n*3078+600);
    assert(n*sq-sum*sum==280000);
    const double sd=std::sqrt(double(n*sq-sum*sum)/(n*(n-1)));
    const double se=sd/std::sqrt(double(n));
    assert(std::abs(sd*sd-0.4375*800/799)<1e-12);
    assert(std::abs(se*se-0.4375/799)<1e-12);

    // Two empty bins bridge; three separate. No fixed centroid or width.
    assert(cut({{3034,40},{3037,40},{3041,70}})
           == S::KEEP && lo==3034 && hi==3037);
    // The next fragment can select either earlier or later, even a singleton.
    assert(cut({{3034,900},{3078,800}})==S::KEEP && lo==3034 && hi==3034);
    assert(cut({{3034,1},{3078,2}})==S::KEEP && lo==3078 && hi==3078);
    assert(cut({{3034,9},{3078,9}})==S::KEEP && lo==3034 && hi==3034);
    assert(cut({{3078,1}})==S::KEEP && lo==3078 && hi==3078);
    // Histogram origin is immaterial.
    assert(cut({{3034,2},{3078,800}},0,0,3010)==S::KEEP && lo==3078);
    // A tiny censored tail does not dominate an interior population.
    assert(cut({{3000,2},{3078,800}},1,2)==S::KEEP && lo==3078);
    // A competing clipped population may outweigh the observed winner.
    assert(cut({{3000,700},{3078,800}},101,0)==S::CLIPPED && !lo && !hi);
    assert(cut({{3127,800}},0,1)==S::CLIPPED && !lo && !hi);
    assert(cut({},800,0)==S::CLIPPED && !lo && !hi);
    puts("PASS DRACONIAN IV: mass, exact selected moments, SD/SE, switches, ties, censoring");
}
"""

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "draconian4"
    subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2",
                    "-I", str(ROOT / "pnc/firmware/teensy"),
                    "-x", "c++", "-", "-o", str(exe)],
                   input=SRC, text=True, check=True)
    subprocess.run([str(exe)], check=True)
