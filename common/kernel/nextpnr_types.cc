/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2018  Claire Xenia Wolf <claire@yosyshq.com>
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

#include "nextpnr_types.h"
#include "context.h"
#include "log.h"

#include "nextpnr_namespaces.h"

#include <type_traits>

NEXTPNR_NAMESPACE_BEGIN

// Invariant: architecture ID types must all be trivially copyable
static_assert(std::is_trivially_copyable<BelId>::value == true);
static_assert(std::is_trivially_copyable<WireId>::value == true);
static_assert(std::is_trivially_copyable<PipId>::value == true);

void CellInfo::addInput(IdString name)
{
    ports[name].name = name;
    ports[name].type = PORT_IN;
}
void CellInfo::addOutput(IdString name)
{
    ports[name].name = name;
    ports[name].type = PORT_OUT;
}
void CellInfo::addInout(IdString name)
{
    ports[name].name = name;
    ports[name].type = PORT_INOUT;
}

void CellInfo::setParam(IdString name, Property value) { params[name] = value; }
void CellInfo::unsetParam(IdString name) { params.erase(name); }
void CellInfo::setAttr(IdString name, Property value) { attrs[name] = value; }
void CellInfo::unsetAttr(IdString name) { attrs.erase(name); }

bool CellInfo::testRegion(BelId bel) const
{
    return region == nullptr || !region->constr_bels || region->bels.count(bel);
}

void CellInfo::connectPort(IdString port_name, NetInfo *net)
{
    if (net == nullptr)
        return;
    PortInfo &port = ports.at(port_name);
    NPNR_ASSERT(port.net == nullptr);
    port.net = net;
    if (port.type == PORT_OUT) {
        NPNR_ASSERT(net->driver.cell == nullptr);
        net->driver.cell = this;
        net->driver.port = port_name;
    } else if (port.type == PORT_IN || port.type == PORT_INOUT) {
        PortRef user;
        user.cell = this;
        user.port = port_name;
        port.user_idx = net->users.add(user);
    } else {
        NPNR_ASSERT_FALSE("invalid port type for connectPort");
    }
}

void CellInfo::disconnectPort(IdString port_name)
{
    if (!ports.count(port_name))
        return;
    PortInfo &port = ports.at(port_name);
    if (port.net != nullptr) {
        if (port.user_idx)
            port.net->users.remove(port.user_idx);
        if (port.net->driver.cell == this && port.net->driver.port == port_name)
            port.net->driver.cell = nullptr;
        port.net = nullptr;
    }
}

void CellInfo::connectPorts(IdString port, CellInfo *other, IdString other_port)
{
    PortInfo &port1 = ports.at(port);
    if (port1.net == nullptr) {
        // No net on port1; need to create one
        NetInfo *p1net = ctx->createNet(ctx->id(name.str(ctx) + "$conn$" + port.str(ctx)));
        connectPort(port, p1net);
    }
    other->connectPort(other_port, port1.net);
}

void CellInfo::movePortTo(IdString port, CellInfo *other, IdString other_port)
{
    if (!ports.count(port))
        return;
    PortInfo &old = ports.at(port);

    // Create port on the replacement cell if it doesn't already exist
    if (!other->ports.count(other_port)) {
        other->ports[other_port].name = other_port;
        other->ports[other_port].type = old.type;
    }

    PortInfo &rep = other->ports.at(other_port);
    NPNR_ASSERT(old.type == rep.type);

    rep.net = old.net;
    rep.user_idx = old.user_idx;
    old.net = nullptr;
    old.user_idx = store_index<PortRef>{};
    if (rep.type == PORT_OUT) {
        if (rep.net != nullptr) {
            rep.net->driver.cell = other;
            rep.net->driver.port = other_port;
        }
    } else if (rep.type == PORT_IN) {
        if (rep.net != nullptr) {
            auto &load = rep.net->users.at(rep.user_idx);
            load.cell = other;
            load.port = other_port;
        }
    } else {
        NPNR_ASSERT(false);
    }
}

void CellInfo::renamePort(IdString old_name, IdString new_name)
{
    if (!ports.count(old_name))
        return;
    PortInfo pi = ports.at(old_name);
    if (pi.net != nullptr) {
        if (pi.net->driver.cell == this && pi.net->driver.port == old_name)
            pi.net->driver.port = new_name;
        if (pi.user_idx)
            pi.net->users.at(pi.user_idx).port = new_name;
    }
    ports.erase(old_name);
    pi.name = new_name;
    ports[new_name] = pi;
}

void CellInfo::movePortBusTo(IdString old_name, int old_offset, bool old_brackets, CellInfo *new_cell,
                             IdString new_name, int new_offset, bool new_brackets, int width)
{
    for (int i = 0; i < width; i++) {
        IdString old_port = ctx->idf(old_brackets ? "%s[%d]" : "%s%d", old_name.c_str(ctx), i + old_offset);
        IdString new_port = ctx->idf(new_brackets ? "%s[%d]" : "%s%d", new_name.c_str(ctx), i + new_offset);
        movePortTo(old_port, new_cell, new_port);
    }
}

void CellInfo::copyPortTo(IdString port, CellInfo *other, IdString other_port)
{
    if (!ports.count(port))
        return;
    other->ports[other_port].name = other_port;
    other->ports[other_port].type = ports.at(port).type;
    other->connectPort(other_port, ports.at(port).net);
}

void CellInfo::copyPortBusTo(IdString old_name, int old_offset, bool old_brackets, CellInfo *new_cell,
                             IdString new_name, int new_offset, bool new_brackets, int width)
{
    for (int i = 0; i < width; i++) {
        IdString old_port = ctx->idf(old_brackets ? "%s[%d]" : "%s%d", old_name.c_str(ctx), i + old_offset);
        IdString new_port = ctx->idf(new_brackets ? "%s[%d]" : "%s%d", new_name.c_str(ctx), i + new_offset);
        copyPortTo(old_port, new_cell, new_port);
    }
}

Loc CellInfo::getLocation() const
{
    if (pseudo_cell) {
        return pseudo_cell->getLocation();
    } else {
        NPNR_ASSERT(bel != BelId());
        return ctx->getBelLocation(bel);
    }
}


static int64_t clock_ratio_gcd(int64_t a, int64_t b)
{
    a = a < 0 ? -a : a;
    b = b < 0 ? -b : b;
    while (b != 0) {
        int64_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

// Denominators beyond this mean the relation is not usefully representable
// (e.g. an irrational-looking cascade); treat the result as invalid.
static constexpr int64_t clock_ratio_max_den = int64_t(1) << 40;

ClockRatio::ClockRatio(int64_t n, int64_t d)
{
    if (d == 0) {
        num = 0;
        den = 0; // invalid
        return;
    }
    if (d < 0) {
        n = -n;
        d = -d;
    }
    int64_t g = clock_ratio_gcd(n, d);
    if (g == 0)
        g = 1;
    num = n / g;
    den = d / g;
    if (den > clock_ratio_max_den)
        den = 0;
}

ClockRatio ClockRatio::operator+(const ClockRatio &o) const
{
    if (!valid() || !o.valid())
        return ClockRatio(0, 0);
    int64_t g = clock_ratio_gcd(den, o.den);
    return ClockRatio(num * (o.den / g) + o.num * (den / g), (den / g) * o.den);
}

ClockRatio ClockRatio::operator-(const ClockRatio &o) const { return *this + ClockRatio(-o.num, o.den); }

ClockRatio ClockRatio::operator*(const ClockRatio &o) const
{
    if (!valid() || !o.valid())
        return ClockRatio(0, 0);
    int64_t g1 = clock_ratio_gcd(num, o.den), g2 = clock_ratio_gcd(o.num, den);
    g1 = g1 ? g1 : 1;
    g2 = g2 ? g2 : 1;
    return ClockRatio((num / g1) * (o.num / g2), (den / g2) * (o.den / g1));
}

ClockRatio ClockRatio::operator/(const ClockRatio &o) const
{
    if (!valid() || !o.valid() || o.num == 0)
        return ClockRatio(0, 0);
    return *this * ClockRatio(o.den, o.num);
}

ClockRatio ClockRatio::mod(const ClockRatio &m) const
{
    if (!valid() || !m.valid() || m.num <= 0)
        return ClockRatio(0, 0);
    // bring both to a common denominator, then integer modulo
    int64_t g = clock_ratio_gcd(den, m.den);
    int64_t d = (den / g) * m.den;
    int64_t a = num * (d / den), b = m.num * (d / m.den);
    int64_t r = a % b;
    if (r < 0)
        r += b;
    return ClockRatio(r, d);
}

ClockRatio ClockRatio::gcd(const ClockRatio &a, const ClockRatio &b)
{
    if (!a.valid() || !b.valid())
        return ClockRatio(0, 0);
    // gcd(a/b, c/d) = gcd(a*d, c*b) / (b*d), reduced via the common denominator
    int64_t g = clock_ratio_gcd(a.den, b.den);
    int64_t d = (a.den / g) * b.den;
    return ClockRatio(clock_ratio_gcd(a.num * (d / a.den), b.num * (d / b.den)), d);
}

ClockRatio ClockRatio::from_double(double v, int64_t d)
{
    double scaled = v * double(d);
    return ClockRatio(int64_t(scaled < 0 ? scaled - 0.5 : scaled + 0.5), d);
}

bool get_clock_requirement(const ClockConstraint &launch, bool launch_falling, const ClockConstraint &capture,
                           bool capture_falling, delay_t &setup, delay_t &hold)
{
    const ClockRelation &l = launch.relation, &c = capture.relation;
    if (!l.valid() || !c.valid() || l.root != c.root)
        return false;
    ClockRatio lo = l.offset, co = c.offset;
    if (launch_falling)
        lo = lo + l.period * ClockRatio(1, 2);
    if (capture_falling)
        co = co + c.period * ClockRatio(1, 2);
    // Edge times are lo + i*Pl and co + j*Pc; their differences are exactly
    // (co - lo) + k*gcd(Pl, Pc) for all integers k.
    ClockRatio g = ClockRatio::gcd(l.period, c.period);
    ClockRatio s = (co - lo).mod(g);
    if (!g.valid() || !s.valid())
        return false;
    if (s.num == 0)
        s = g;
    ClockRatio h = s - g; // latest capture edge at or before the launch edge
    setup = delay_t(s.value() * double(l.root_period) + 0.5);
    hold = delay_t(h.value() * double(l.root_period) - 0.5);
    if (h.num == 0)
        hold = 0;
    return true;
}

NEXTPNR_NAMESPACE_END
