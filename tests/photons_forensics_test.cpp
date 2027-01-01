#include "../pnc/firmware/teensy/photons_forensics.h"
#include <cassert>
using namespace pf;
static Collector c{};
int main() {
  // A witnessed rise delay belongs to the completed-race ledger even
  // when the ordinary classifier or the pair gate supplies no pair.
  Second cut{};
  c.cut(cut,10,true);
  Frame peer{};
  peer.flags=Frame::SEEN|Frame::PEER;
  for (uint32_t i=1; i<=3; ++i) {
    c.observe(0,peer,verdict(peer,false));
    c.live.delay.rise(c.live.edge[0].events[DELAYED], i, i==2 ? 51 : 0, i==1, i!=3);
  }
  c.live.delay.bin(0,128,0,1,3041,6168); // HOLD
  c.cut(cut,11,true);
  assert(cut.edge[0].events[DELAYED]==3 && !cut.edge[0].pairs[DELAYED].n);
  assert(cut.delay.pending_at_entry==1 && cut.delay.unclassified==1);
  assert(!cut.delay.min_gap && cut.delay.max_gap==51 && cut.delay.rise_pc==2);
  assert(!cut.delay.earlier.n && !cut.delay.later.n && !cut.delay.selected.n);
  auto& bands=c.live.delay;
  bands.bin(40,83,86,1,3041,6168);
  bands.bin(83,83,86,2,6168,12336);
  bands.bin(86,83,86,1,3087,6170);
  bands.bin(88,83,86,1,3089,6180);
  c.cut(cut,12,false);
  assert(!cut.delay.max_gap && !cut.edge[0].events[DELAYED]);
  assert(cut.delay.earlier.n==1 && cut.delay.earlier.fall==3084);
  assert(cut.delay.selected.n==3 && cut.delay.selected.rise==9255);
  assert(cut.delay.selected.fall==9253 && cut.delay.later.fall==3090);
  assert(!c.live.delay.selected.n);
  Frame r{}, f{};
  assert(context(r)==NONE && verdict(r,true)==UNKNOWN);
  r.flags=Frame::SEEN|Frame::THREAD|Frame::SPIN;
  assert(context(r)==SPIN && verdict(r,true)==ON_TIME && verdict(r,false)==ELIGIBLE);
  r.flags |= Frame::LAUNCH;
  assert(context(r)==LAUNCH && verdict(r,true)==ELIGIBLE);
  f.flags=Frame::SEEN|Frame::PEER;
  f.exception=33;
  assert(context(f)==HANDLER && verdict(f,true)==DELAYED);
  f.flags=Frame::SEEN;
  Second s;
  c.cut(s,1,true);
  assert(!s.enabled && c.live.enabled);
  for (unsigned i=0;i<2;++i) {
    c.observe(0,r,ELIGIBLE);
    c.observe(1,f,ELIGIBLE);
    c.pair(0,r,ELIGIBLE,i?3086:3041,i?85:40);
    c.pair(1,f,ELIGIBLE,3085,i?85:40);
  }
  c.select(85);
  c.cut(s,2,true);
  const auto& t=c.pages[c.active^1];
  assert(t.sequence==2 && t.enabled && t.edge[0].rows[0].low==3041);
  assert(t.edge[0].rows[0].high==3086 && t.edge[1].rows[0].timing.n==2);
  assert(s.edge[0].pairs[ELIGIBLE].sum==6127 && s.edge[1].peak[ELIGIBLE]==1);
  c.select(85);
  assert(!c.live.edge[0].peak[ELIGIBLE]);
  for(unsigned i=0;i<512;++i) {
    f.pc=i*2;
    c.pair(1,f,ELIGIBLE,3100,128);
  }
  c.cut(s,3,false);
  unsigned total=0;
  const auto& table=c.pages[c.active^1].edge[1];
  for(const auto& row:table.rows) total+=row.timing.n;
  assert(table.overflow && table.overflow+total==512);
  assert(s.edge[1].pairs[ELIGIBLE].n==512 && !s.edge[1].peak[ELIGIBLE]);
  assert(!c.live.enabled && !c.pages[c.active].edge[0].rows[0].timing.n);
  c.targets={{0x1000,148},{0x2000,56}};
  c.cut(s,4,true);
  r.r0=0x1000;
  r.lr=0x1080;
  c.pair(0,r,ELIGIBLE,3080,80);
  c.pair(0,r,ELIGIBLE,3080,80);
  r.r0=0x2014;
  r.lr=0x2020;
  c.pair(0,r,ELIGIBLE,3079,79);
  c.pair(1,r,ELIGIBLE,3077,79);
  c.cut(s,5,true);
  const auto& page=c.pages[c.active^1];
  const auto& row=page.edge[0].rows[0];
  assert(row.timing.n==3 && row.foreground_n==2 && row.launch_n==1);
  assert(row.r0_changes==1 && row.lr_changes==1 && row.last.lr==0x2020);
  assert(page.edge[1].rows[0].launch_n==1 && !page.edge[1].rows[0].r0_changes);
  assert(!c.targets.launch.contains(0x2038) && !c.targets.foreground.contains(0xfff));

  // Same PC with different exceptions forces a full linear probe. Saturating
  // the optional PC table must leave every timing bin and the other edge intact.
  f.pc=0x1234;
  for (unsigned i=0; i<128; ++i) {
    f.exception=i;
    c.pair(0,f,ELIGIBLE,3100,i);
    c.select(i);
  }
  f.exception=0;
  c.pair(0,f,DELAYED,3110,127); // existing PC still updates when full
  c.pair(1,f,ON_TIME,3080,127);
  c.cut(s,6,true);
  const auto& full=c.pages[c.active^1];
  assert(full.edge[0].overflow==128-Table::SLOTS && !full.edge[1].overflow);
  unsigned hits=0;
  for (const auto& entry:full.edge[0].rows) {
    assert(entry.timing.n && entry.last.pc==f.pc);
    hits+=entry.timing.n;
    if (!entry.last.exception) assert(entry.delayed==1 && entry.high==3110);
  }
  assert(hits==Table::SLOTS+1 && s.edge[0].peak[ELIGIBLE]==128);
  assert(s.edge[1].pairs[ON_TIME].n==1 && !c.pages[c.active].edge[0].overflow);
  c.select(127);
  assert(!c.live.edge[0].peak[DELAYED] && !c.live.edge[1].peak[ON_TIME]);
}
