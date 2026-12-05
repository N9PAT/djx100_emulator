"""Rebuild firmware/DigRxx107.bin with (a) the T61_DSP_STOCK_full.mot overlay content spliced
into the known boot-table gap (0x0356F0-0x046200, via the Part 50 container-offset formula
file_offset = C55x_addr + 0x18040 applied to /tmp/stock_fresh.bin), and (b) EVERY section (both
the newly-added gap content and the pre-existing real resident sections) re-sliced at a given
list of extra byte-address "anchors" so that TI's dis55 (a linear-sweep disassembler, not a
call-graph-aware one) is forced to restart its decode exactly at each anchor, instead of
possibly landing mid-instruction there after walking linearly from a section's natural start.

This directly addresses the "6/8 call targets decode cleanly, 2/8 don't, and even real resident
framework addresses sometimes have no clean dis55 Insn" problem from Part 53/54: it's a known
linear-vs-recursive-descent disassembly limitation, not a sign the container-offset formula or
the gap-splice is wrong. Giving dis55 a fresh section start at each anchor sidesteps it.

usage: anchor_split.py out.bin anchor1_hex anchor2_hex ...
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bootimg

OFFSET_CONST = 0x18040
GAP_START, GAP_END = 0x0356F0, 0x046200
STOCK_FRESH = '/tmp/stock_fresh.bin'
ORIG_BIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'firmware', 'DigRxx107.bin')


def main():
    out_path = sys.argv[1]
    anchors = sorted(set(int(a, 16) for a in sys.argv[2:]) | {GAP_START, GAP_END})
    anchors = [a - (a % 2) for a in anchors]  # force word alignment

    orig = bootimg.parse(open(ORIG_BIN, 'rb').read())
    overlay_src = open(STOCK_FRESH, 'rb').read()

    # start from the real sections, split any that straddle an anchor
    sections = []
    for s in orig['sections']:
        lo = s['addr'] * 2
        hi = lo + len(s['data'])
        cuts = sorted(a for a in anchors if lo < a < hi)
        start = lo
        data = s['data']
        pieces = []
        prev = 0
        for a in cuts:
            pieces.append((start, data[prev:prev + (a - start)]))
            prev += (a - start)
            start = a
        pieces.append((start, data[prev:]))
        for addr, d in pieces:
            if d:
                sections.append({'addr': addr // 2, 'data': d})

    # add the gap content, split at every anchor that falls inside the gap
    gap_anchors = sorted(a for a in anchors if GAP_START <= a <= GAP_END)
    for i in range(len(gap_anchors) - 1):
        lo, hi = gap_anchors[i], gap_anchors[i + 1]
        chunk = overlay_src[lo + OFFSET_CONST: hi + OFFSET_CONST]
        if chunk:
            sections.append({'addr': lo // 2, 'data': chunk})

    out = bootimg.build(orig['entry'], orig['regs'], sections, trailer=orig['trailer'])
    open(out_path, 'wb').write(out)
    print(f'{out_path}: {len(sections)} sections, {len(out)} bytes, {len(anchors)} anchors')


if __name__ == '__main__':
    main()
