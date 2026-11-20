/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2026  Joris van Zwieten <jevanzwieten@gmail.com>
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 */

#ifndef REPLICATE_H
#define REPLICATE_H

#include <functional>
#include "nextpnr.h"

NEXTPNR_NAMESPACE_BEGIN

// Post-placement, timing-driven driver replication.
//
// A high-fanout net whose sinks are spread over the chip is placed by a wirelength-driven placer with its driver
// near the centroid of the sinks. That is the right answer for wirelength and the wrong one for delay: every
// critical sink pays a long hop from a driver that may also be far from its own inputs. This pass finds nets whose
// critical sinks lie far from the driver, duplicates the driver cell once per geographical group of critical sinks,
// places each copy on a free legal bel next to its group, and moves the group's sinks to the copy. The original
// driver keeps the non-critical sinks. The result is what Vivado's physical optimisation calls "fanout
// replication". It is netlist-neutral: copies compute the same function from the same inputs.
//
// Which cells may be duplicated, and how the architecture is told that cells were added, is decided by the
// architecture through the callbacks below; the pass itself is architecture independent.
struct ReplicateCfg
{
    ReplicateCfg(Context *ctx);

    // Number of analyse-replicate rounds. A copy's inputs become high-fanout spread nets one level upstream, so a
    // second round can replicate those too if they turn out critical.
    int iterations = 2;
    // A sink is critical if its criticality (per domain pair, 1.0 = worst path) is at least this.
    float crit_threshold = 0.85f;
    // Nets with fewer sinks than this are not considered: replication only helps when the driver's position is a
    // compromise between many sinks.
    int min_fanout = 6;
    // Critical sinks within this Manhattan distance (tiles) of a group's seed sink form one group.
    int group_radius = 12;
    // A copy is placed on the best legal free bel within this Manhattan distance of its group's centroid.
    int search_radius = 6;
    // Maximum number of copies made for one net in one round.
    int max_copies_per_net = 16;
    // A copy is kept only if the estimated two-hop delay (worst input arc + worst sink arc) through it is at least
    // this much shorter than through the original driver.
    delay_t min_gain = 300;

    // Returns true if `cell`, driving a net from output port `port`, may be duplicated. Default: nothing.
    std::function<bool(const CellInfo *cell, IdString port)> can_replicate = [](const CellInfo *, IdString) {
        return false;
    };
    // Called after cells or nets were added, removed or reconnected and before any of them is bound to a bel, so
    // the architecture can refresh per-cell data (himbaechel: assignArchInfo and uarch cell tags).
    std::function<void()> netlist_changed = []() {};
};

// Returns the number of driver copies created.
extern int replicate_drivers(Context *ctx, const ReplicateCfg &cfg);

NEXTPNR_NAMESPACE_END

#endif
