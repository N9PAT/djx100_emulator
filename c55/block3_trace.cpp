// block3_trace: standalone driver that loads the merged DigRxx107_t61patched image + its real
// dis55 listing into a bare c55::Cpu, sets up controlled preconditions at the confirmed block3
// RPTCC/MOV-dbl copy loop (0x03702c), and empirically observes how many times the MOV dbl body
// actually executes under different initial AC1 values -- this is the dynamic trace requested
// instead of guessing RPTCC semantics from static reading.
//   usage: block3_trace <patched_image.bin> <patched_listing.dis>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include "c55sim.h"

static int g_hits = 0;
static void count_hook(void *user, c55::Cpu &cpu, uint32_t addr) { g_hits++; }
static void trace_hook(void *user, c55::Cpu &cpu, uint32_t addr)
{
    printf("    TRACE pc=%06X ac1=%lld\n", addr, (long long)cpu.r.ac[1]);
}

static bool run_case(const std::vector<uint8_t> &img, const std::string &dis, int64_t ac1_init, const char *label)
{
    c55::Cpu cpu;
    cpu.tolerant = true;   // the full 128KB region includes decode-desync garbage outside our confirmed
                           // block3 window (see Part 51) -- skip unknown forms there, we only need 0x03702c-0x037047
    if (!cpu.load_boot_image(img)) { fprintf(stderr, "load_boot_image: %s\n", cpu.error.c_str()); return false; }
    if (!cpu.load_disassembly(dis)) { fprintf(stderr, "load_disassembly: %s\n", cpu.error.c_str()); return false; }
    cpu.reset();

    const uint32_t AR1_SRC = 0x03F000;   // word address, scratch source buffer (clear of any real firmware data)
    const uint32_t AR0_DST = 0x03F800;   // word address, scratch destination buffer

    // fill source buffer with a recognizable incrementing pattern so we can see how far the copy got
    for (int i = 0; i < 512; i++) cpu.wr16(AR1_SRC + i, (uint16_t)(0xA000 + i));
    for (int i = 0; i < 512; i++) cpu.wr16(AR0_DST + i, 0x0000);   // clear destination

    cpu.r.xar[1] = AR1_SRC;
    cpu.r.xar[0] = AR0_DST;
    cpu.r.ac[1] = ac1_init;
    cpu.pc = 0x03702c;

    g_hits = 0;
    cpu.set_hook(0x03702c, trace_hook, nullptr);
    cpu.set_hook(0x03702f, trace_hook, nullptr);
    cpu.set_hook(0x037032, count_hook, nullptr);   // 0x037032 = the MOV dbl(*AR1),dbl(*AR0) instruction
    cpu.set_hook(0x037035, trace_hook, nullptr);
    std::vector<uint32_t> profile(0x80000, 0);
    cpu.profile = profile.data();   // profile[addr] accumulates (k-1) EXTRA executions from a repeat beyond
                                     // the one hook-counted dispatch -- real total = g_hits_at_that_addr + profile[addr]

    cpu.run(cpu.cycles + 60);   // small budget so the trace print stays readable

    printf("=== %s (AC1 init = %lld) ===\n", label, (long long)ac1_init);
    printf("  MOV dbl hook fires (outer dispatches): %d, profile[0x037032] (extra reps): %u, TOTAL executions: %d\n",
           g_hits, profile[0x037032], g_hits + (int)profile[0x037032]);
    printf("  final AC1 = %lld, AR0=%06X AR1=%06X\n", (long long)cpu.r.ac[1], cpu.r.xar[0], cpu.r.xar[1]);
    printf("  final pc = %06X  halted=%d idle=%d error=%s\n", cpu.pc, cpu.halted, cpu.idle, cpu.error.c_str());
    // how many destination words actually got overwritten (non-zero)?
    int written = 0;
    for (int i = 0; i < 512; i++) if (cpu.rd16(AR0_DST + i) != 0) written = i + 1;
    printf("  destination words touched (highest non-zero index+1): %d\n", written);
    // sample first few destination words
    printf("  dest[0..7]: ");
    for (int i = 0; i < 8; i++) printf("%04X ", cpu.rd16(AR0_DST + i));
    printf("\n\n");
    return true;
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s patched.bin patched.dis\n", argv[0]); return 2; }
    std::vector<uint8_t> img;
    { std::ifstream f(argv[1], std::ios::binary); if (!f) { fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
      img.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()); }
    std::string dis;
    { std::ifstream f(argv[2]); if (!f) { fprintf(stderr, "cannot open %s\n", argv[2]); return 1; }
      std::ostringstream ss; ss << f.rdbuf(); dis = ss.str(); }

    printf("image: %zu bytes, listing: %zu bytes\n\n", img.size(), dis.size());

    // Case A: AC1 negative and never changes inside the loop body (per the no-guess finding:
    // nothing in this single-instruction loop body touches AC1) -> expect full 256 iterations.
    run_case(img, dis, -1, "AC1 = -1 (always negative)");
    // Case B: AC1 non-negative from the start -> expect exactly 1 iteration (q=0 always runs,
    // then q=1's pre-check fails immediately).
    run_case(img, dis, 0, "AC1 = 0 (non-negative)");
    run_case(img, dis, 5, "AC1 = 5 (positive)");
    return 0;
}
