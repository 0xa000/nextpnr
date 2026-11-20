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

#include "replicate.h"

#include <algorithm>
#include <cstdlib>
#include <limits>

#include "log.h"
#include "timing.h"

NEXTPNR_NAMESPACE_BEGIN

ReplicateCfg::ReplicateCfg(Context *)
{
    // Experiment knobs; the defaults above are used when unset.
    if (const char *e = getenv("NPNR_REPLICATE_ITERS"))
        iterations = atoi(e);
    if (const char *e = getenv("NPNR_REPLICATE_CRIT"))
        crit_threshold = atof(e);
    if (const char *e = getenv("NPNR_REPLICATE_FANOUT"))
        min_fanout = atoi(e);
    if (const char *e = getenv("NPNR_REPLICATE_RADIUS"))
        group_radius = atoi(e);
    if (const char *e = getenv("NPNR_REPLICATE_SEARCH"))
        search_radius = atoi(e);
    if (const char *e = getenv("NPNR_REPLICATE_MAXCOPIES"))
        max_copies_per_net = atoi(e);
    if (const char *e = getenv("NPNR_REPLICATE_GAIN"))
        min_gain = atoi(e);
}

namespace {

struct Sink
{
    CellInfo *cell;
    IdString port;
    Loc loc;
    float crit;
    delay_t slack;
    delay_t arc; // predicted delay from the current driver
    bool critical;
    int group = -1;
};

struct Replicator
{
    Replicator(Context *ctx, const ReplicateCfg &cfg) : ctx(ctx), cfg(cfg) {}

    Context *ctx;
    const ReplicateCfg &cfg;
    int copy_serial = 0;
    const bool debug = getenv("NPNR_REPLICATE_DEBUG") != nullptr;
    // per-round statistics
    int stat_nets = 0, stat_groups = 0, stat_copies = 0, stat_no_bel = 0, stat_no_gain = 0, stat_invalid = 0,
        stat_src_invalid = 0;

    static int manhattan(Loc a, Loc b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

    // Re-bind a cell to its own bel so the architecture refreshes any per-tile state that depends on the cell's
    // connectivity (an input net changed when the sink moved to a copy).
    void rebind(CellInfo *ci)
    {
        BelId bel = ci->bel;
        PlaceStrength strength = ci->belStrength;
        ctx->unbindBel(bel);
        ctx->bindBel(bel, ci, strength);
    }

    void move_sink(Sink &s, NetInfo *to)
    {
        s.cell->disconnectPort(s.port);
        s.cell->connectPort(s.port, to);
    }

    // Worst predicted arc from any input of `cell` to `cell`; the delay a path pays to reach the driver.
    delay_t worst_input_arc(CellInfo *cell)
    {
        delay_t worst = 0;
        for (auto &port : cell->ports) {
            if (port.second.type != PORT_IN || port.second.net == nullptr)
                continue;
            PortRef pr;
            pr.cell = cell;
            pr.port = port.first;
            worst = std::max(worst, ctx->predictArcDelay(port.second.net, pr));
        }
        return worst;
    }

    delay_t worst_output_arc(NetInfo *net)
    {
        delay_t worst = 0;
        for (auto &usr : net->users)
            worst = std::max(worst, ctx->predictArcDelay(net, usr));
        return worst;
    }

    CellInfo *make_copy(CellInfo *drv, IdString out_port, NetInfo *orig_net, NetInfo *&new_net)
    {
        int serial = copy_serial++;
        CellInfo *copy = ctx->createCell(ctx->idf("%s$rep%d", drv->name.c_str(ctx), serial), drv->type);
        copy->params = drv->params;
        copy->attrs = drv->attrs;
        copy->attrs.erase(ctx->id("BEL")); // a placement constraint on the original does not apply to the copy
        copy->hierpath = drv->hierpath;
        copy->region = drv->region;
        for (auto &port : drv->ports) {
            if (port.second.type == PORT_IN) {
                copy->addInput(port.first);
                copy->connectPort(port.first, port.second.net);
            } else {
                copy->addOutput(port.first);
            }
        }
        new_net = ctx->createNet(ctx->idf("%s$rep%d", orig_net->name.c_str(ctx), serial));
        copy->connectPort(out_port, new_net);
        return copy;
    }

    void destroy_copy(CellInfo *copy, NetInfo *new_net)
    {
        if (copy->bel != BelId())
            ctx->unbindBel(copy->bel);
        for (auto &port : copy->ports)
            if (port.second.net != nullptr)
                copy->disconnectPort(port.first);
        NPNR_ASSERT(new_net->users.empty() && new_net->driver.cell == nullptr);
        ctx->nets.erase(new_net->name);
        ctx->cells.erase(copy->name);
    }

    // Find the free legal bel within cfg.search_radius of `centre` that minimises the two-hop estimate through the
    // copy. The copy is left unbound; returns BelId() if there is none.
    BelId find_bel(CellInfo *copy, NetInfo *new_net, Loc centre, delay_t &best_score)
    {
        BelId best;
        best_score = std::numeric_limits<delay_t>::max();
        int W = ctx->getGridDimX(), H = ctx->getGridDimY();
        for (int d = 0; d <= cfg.search_radius; d++) {
            for (int dx = -d; dx <= d; dx++) {
                int rem = d - std::abs(dx);
                for (int dy = -rem; dy <= rem; dy += (rem == 0 ? 1 : 2 * rem)) {
                    int x = centre.x + dx, y = centre.y + dy;
                    if (x < 0 || y < 0 || x >= W || y >= H)
                        continue;
                    for (BelId bel : ctx->getBelsByTile(x, y)) {
                        if (!ctx->isValidBelForCellType(copy->type, bel) || !ctx->checkBelAvail(bel) ||
                            !copy->testRegion(bel))
                            continue;
                        ctx->bindBel(bel, copy, STRENGTH_WEAK);
                        if (ctx->isBelLocationValid(bel)) {
                            delay_t score = worst_input_arc(copy) + worst_output_arc(new_net);
                            if (score < best_score) {
                                best_score = score;
                                best = bel;
                            }
                        }
                        ctx->unbindBel(bel);
                    }
                }
            }
        }
        return best;
    }

    // Returns the number of copies made for this net.
    int process_net(NetInfo *ni, TimingAnalyser &tmg)
    {
        CellInfo *drv = ni->driver.cell;
        if (drv == nullptr || drv->bel == BelId() || drv->isPseudo())
            return 0;
        if (int(ni->users.entries()) < cfg.min_fanout)
            return 0;
        if (!cfg.can_replicate(drv, ni->driver.port))
            return 0;
        for (auto &port : drv->ports)
            if (port.second.type == PORT_INOUT)
                return 0;

        std::vector<Sink> sinks;
        int n_crit = 0;
        for (auto &usr : ni->users) {
            if (usr.cell->bel == BelId() || usr.cell == drv || usr.cell->isPseudo())
                return 0;
            Sink s;
            s.cell = usr.cell;
            s.port = usr.port;
            s.loc = ctx->getBelLocation(usr.cell->bel);
            // A copy made earlier this round is unknown to the analyser; treat it as non-critical.
            bool known = tmg.has_port(CellPortKey(usr));
            s.crit = known ? tmg.get_criticality(CellPortKey(usr)) : 0.0f;
            s.slack = known ? tmg.get_setup_slack(CellPortKey(usr)) : 0;
            s.arc = ctx->predictArcDelay(ni, usr);
            s.critical = s.crit >= cfg.crit_threshold;
            n_crit += s.critical;
            sinks.push_back(s);
        }
        if (n_crit == 0)
            return 0;
        stat_nets++;

        // Group the critical sinks: seed with the worst slack, take everything within group_radius, then add the
        // non-critical sinks sharing a tile with a member, so per-tile sharing rules (LUT inputs, control sets)
        // keep holding after the move.
        std::vector<int> order;
        for (int i = 0; i < int(sinks.size()); i++)
            if (sinks[i].critical)
                order.push_back(i);
        std::sort(order.begin(), order.end(), [&](int a, int b) { return sinks[a].slack < sinks[b].slack; });
        std::vector<std::vector<int>> groups;
        for (int seed : order) {
            if (sinks[seed].group != -1)
                continue;
            int g = groups.size();
            groups.emplace_back();
            for (int j : order)
                if (sinks[j].group == -1 && manhattan(sinks[seed].loc, sinks[j].loc) <= cfg.group_radius) {
                    sinks[j].group = g;
                    groups[g].push_back(j);
                }
            for (int k = 0; k < int(sinks.size()); k++) {
                if (sinks[k].group != -1)
                    continue;
                for (int j : groups[g])
                    if (sinks[j].loc.x == sinks[k].loc.x && sinks[j].loc.y == sinks[k].loc.y) {
                        sinks[k].group = g;
                        groups[g].push_back(k);
                        break;
                    }
            }
        }
        // Groups are already ordered by their seed's slack, worst first.
        if (int(groups.size()) > cfg.max_copies_per_net)
            groups.resize(cfg.max_copies_per_net);

        Loc drv_loc = ctx->getBelLocation(drv->bel);
        delay_t drv_in = worst_input_arc(drv);
        int made = 0;
        for (auto &group : groups) {
            stat_groups++;
            // Median of the critical members' coordinates as the search centre
            std::vector<int> xs, ys;
            delay_t old_out = 0;
            for (int j : group) {
                old_out = std::max(old_out, sinks[j].arc);
                if (sinks[j].critical) {
                    xs.push_back(sinks[j].loc.x);
                    ys.push_back(sinks[j].loc.y);
                }
            }
            std::sort(xs.begin(), xs.end());
            std::sort(ys.begin(), ys.end());
            Loc centre(xs[xs.size() / 2], ys[ys.size() / 2], 0);

            NetInfo *new_net = nullptr;
            CellInfo *copy = make_copy(drv, ni->driver.port, ni, new_net);
            // The copy adds a user to each of its input nets, which can change what their drivers' tiles need
            // (an O5 output that now has to leave the slice, a LUT no longer feeding only its carry): those tiles
            // must be re-validated too, so they are re-bound along with the moved sinks.
            std::vector<CellInfo *> src_cells;
            for (auto &port : copy->ports)
                if (port.second.type == PORT_IN && port.second.net != nullptr &&
                    port.second.net->driver.cell != nullptr && port.second.net->driver.cell->bel != BelId() &&
                    std::find(src_cells.begin(), src_cells.end(), port.second.net->driver.cell) == src_cells.end())
                    src_cells.push_back(port.second.net->driver.cell);
            auto refresh = [&]() {
                cfg.netlist_changed();
                for (int j : group)
                    rebind(sinks[j].cell);
                for (CellInfo *sc : src_cells)
                    rebind(sc);
            };
            for (int j : group)
                move_sink(sinks[j], new_net);
            refresh();

            bool ok = true;
            const char *why = "";
            for (int j : group)
                if (!ctx->isBelLocationValid(sinks[j].cell->bel)) {
                    ok = false;
                    why = "sink tile invalid";
                    stat_invalid++;
                    break;
                }
            if (ok)
                for (CellInfo *sc : src_cells)
                    if (!ctx->isBelLocationValid(sc->bel)) {
                        ok = false;
                        why = "source tile invalid";
                        stat_src_invalid++;
                        break;
                    }
            delay_t score = 0;
            BelId bel;
            if (ok) {
                bel = find_bel(copy, new_net, centre, score);
                if (bel == BelId()) {
                    ok = false;
                    why = "no free legal bel";
                    stat_no_bel++;
                }
            }
            if (ok && (drv_in + old_out) - score < cfg.min_gain) {
                ok = false;
                why = "no gain";
                stat_no_gain++;
            }
            if (!ok) {
                if (debug)
                    log_info("    net %s: group of %d sinks around (%d,%d) rejected: %s (two-hop %.2f -> %.2f ns)\n",
                             ctx->nameOf(ni), int(group.size()), centre.x, centre.y, why,
                             ctx->getDelayNS(drv_in + old_out), bel == BelId() ? 0.0 : ctx->getDelayNS(score));
                for (int j : group)
                    move_sink(sinks[j], ni);
                destroy_copy(copy, new_net);
                refresh();
                continue;
            }
            ctx->bindBel(bel, copy, STRENGTH_WEAK);
            Loc cl = ctx->getBelLocation(bel);
            if (made == 0)
                log_info("    net %s (fanout %d, %d critical) driver %s at (%d,%d):\n", ctx->nameOf(ni),
                         int(sinks.size()), n_crit, ctx->nameOf(drv), drv_loc.x, drv_loc.y);
            log_info("      copy %d for %d sinks at (%d,%d), two-hop estimate %.2f -> %.2f ns\n", made,
                     int(group.size()), cl.x, cl.y, ctx->getDelayNS(drv_in + old_out), ctx->getDelayNS(score));
            made++;
            stat_copies++;
        }
        return made;
    }

    int run()
    {
        int total = 0;
        for (int iter = 0; iter < cfg.iterations; iter++) {
            TimingAnalyser tmg(ctx);
            tmg.setup();
            // Candidate nets, worst critical sink first
            std::vector<std::pair<delay_t, NetInfo *>> cands;
            for (auto &net : ctx->nets) {
                NetInfo *ni = net.second.get();
                if (ni->driver.cell == nullptr || int(ni->users.entries()) < cfg.min_fanout)
                    continue;
                if (!cfg.can_replicate(ni->driver.cell, ni->driver.port))
                    continue;
                delay_t worst = std::numeric_limits<delay_t>::max();
                bool any = false;
                for (auto &usr : ni->users) {
                    CellPortKey key(usr);
                    if (tmg.get_criticality(key) >= cfg.crit_threshold) {
                        any = true;
                        worst = std::min(worst, delay_t(tmg.get_setup_slack(key)));
                    }
                }
                if (any)
                    cands.emplace_back(worst, ni);
            }
            std::sort(cands.begin(), cands.end(),
                      [](const auto &a, const auto &b) { return a.first < b.first; });
            stat_nets = stat_groups = stat_copies = stat_no_bel = stat_no_gain = stat_invalid = stat_src_invalid = 0;
            log_info("Replication round %d: %d candidate nets\n", iter + 1, int(cands.size()));
            for (auto &c : cands)
                process_net(c.second, tmg);
            log_info("  %d nets had critical sinks, %d groups, %d copies made (%d no bel, %d no gain, %d sink tile "
                     "invalid, %d source tile invalid)\n",
                     stat_nets, stat_groups, stat_copies, stat_no_bel, stat_no_gain, stat_invalid, stat_src_invalid);
            total += stat_copies;
            if (stat_copies == 0)
                break;
        }
        return total;
    }
};

} // namespace

int replicate_drivers(Context *ctx, const ReplicateCfg &cfg)
{
    log_info("Replicating critical high-fanout drivers...\n");
    Replicator r(ctx, cfg);
    int n = r.run();
    log_info("Replication done: %d driver copies created\n", n);
    return n;
}

NEXTPNR_NAMESPACE_END
