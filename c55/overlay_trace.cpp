// overlay_trace: dynamically trace from the newly-relocated candidate MCELP/T61 overlay entry
// point (0x044962, a real confirmed call target from the resident framework at 0x046951) in the
// merged DigRxx107_t61patched image, to see how far real execution actually goes and which
// addresses get visited -- empirical, not static guessing (Part 53 follow-up).
//   usage: overlay_trace <patched_image.bin> <patched_listing.dis> [start_pc_hex]
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <set>
#include "c55sim.h"

static std::set<uint32_t> *g_hit_set = nullptr;
static void mark_hook(void *user, c55::Cpu &cpu, uint32_t addr) { if (g_hit_set) g_hit_set->insert(addr); }

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s patched.bin patched.dis [start_pc_hex]\n", argv[0]); return 2; }
    std::vector<uint8_t> img;
    { std::ifstream f(argv[1], std::ios::binary); img.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()); }
    std::string dis;
    { std::ifstream f(argv[2]); std::ostringstream ss; ss << f.rdbuf(); dis = ss.str(); }
    uint32_t start_pc = argc > 3 ? (uint32_t)strtoul(argv[3], nullptr, 16) : 0x044962;

    c55::Cpu cpu;
    cpu.tolerant = true;
    if (!cpu.load_boot_image(img)) { fprintf(stderr, "load_boot_image: %s\n", cpu.error.c_str()); return 1; }
    if (!cpu.load_disassembly(dis)) { fprintf(stderr, "load_disassembly: %s\n", cpu.error.c_str()); return 1; }
    cpu.reset();
    cpu.pc = start_pc;

    std::vector<uint32_t> profile(0x80000, 0);
    cpu.profile = profile.data();
    cpu.ring = new uint32_t[65536]();

    std::set<uint32_t> hit_set;
    g_hit_set = &hit_set;
    uint32_t checkpoints[] = {0x044962, 0x045568, 0x047468, 0x0491ee, 0x0451ae, 0x044191, 0x042e54, 0x04318c};
    for (uint32_t c : checkpoints) cpu.set_hook(c, mark_hook, nullptr);

    printf("starting at pc=%06X\n", start_pc);
    uint64_t budget = 4000;
    cpu.run(cpu.cycles + budget);

    printf("stopped: pc=%06X halted=%d idle=%d insns=%llu cycles=%llu error=%s\n",
           cpu.pc, cpu.halted, cpu.idle, (unsigned long long)cpu.insns, (unsigned long long)cpu.cycles, cpu.error.c_str());

    // print the last N addresses actually executed, from the ring buffer, in order
    printf("\nlast 40 executed addresses (ring buffer, oldest first of the tail):\n");
    uint32_t n = 40;
    for (uint32_t i = cpu.ring_i - (cpu.ring_i < n ? cpu.ring_i : n); i != cpu.ring_i; i++) {
        uint32_t a = cpu.ring[i & 65535];
        c55::Insn *insn = cpu.insn_at(a);
        printf("  %06X  %s\n", a, insn ? insn->text.c_str() : "(no insn)");
    }

    // distinct addresses visited, and which of the 8 real call targets / their callees were reached
    std::set<uint32_t> visited;
    for (uint32_t a = 0; a < 0x80000; a++) if (profile[a]) visited.insert(a);
    printf("\ndistinct addresses with profile hits (repeated instrs only): %zu\n", visited.size());
    for (uint32_t c : checkpoints) {
        printf("  checkpoint %06X: reached=%s\n", c, hit_set.count(c) ? "yes" : "no");
    }
    return 0;
}
