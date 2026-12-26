#include "md_runtime.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

extern bool md_execute(Cpu&);

static inline uint32_t mask_for(Size sz) {
    return sz == Size::B ? 0xffu : (sz == Size::W ? 0xffffu : 0xffffffffu);
}
static inline uint32_t signbit_for(Size sz) {
    return sz == Size::B ? 0x80u : (sz == Size::W ? 0x8000u : 0x80000000u);
}
static inline uint32_t signext(uint32_t v, Size sz) {
    if (sz == Size::B) return (uint32_t)(int32_t)(int8_t)(v & 0xff);
    if (sz == Size::W) return (uint32_t)(int32_t)(int16_t)(v & 0xffff);
    return v;
}
static inline uint32_t delta_for(int reg, Size sz) {
    if (reg == 7 && sz == Size::B) return 2;
    return sz == Size::B ? 1u : (sz == Size::W ? 2u : 4u);
}
static inline uint32_t index_value(const Cpu& cpu, const EA& ea) {
    uint32_t v = (ea.idx < 8) ? cpu.d[ea.idx] : cpu.a[ea.idx - 8];
    return ea.idx_long ? v : (uint32_t)(int32_t)(int16_t)(v & 0xffff);
}
static uint32_t compute_ea_addr(const Cpu& cpu, const EA& ea) {
    switch (ea.kind) {
        case EA::AN: return cpu.a[ea.reg];
        case EA::IND: return cpu.a[ea.reg];
        case EA::DISP: return (uint32_t)((int32_t)cpu.a[ea.reg] + (int32_t)ea.disp);
        case EA::INDEX: return (uint32_t)((int32_t)cpu.a[ea.reg] + (int32_t)ea.disp + (int32_t)index_value(cpu, ea));
        case EA::PCI: return (uint32_t)((int32_t)ea.val + (int32_t)index_value(cpu, ea));
        case EA::ABS: return ea.val;
        case EA::POSTINC: return cpu.a[ea.reg];
        case EA::PREDEC: return cpu.a[ea.reg];
        default: return 0;
    }
}
static inline uint32_t read_mem(Cpu& cpu, uint32_t addr, Size sz) {
    if (sz == Size::B) return cpu.bus->read8(addr);
    if (sz == Size::W) return cpu.bus->read16(addr);
    return cpu.bus->read32(addr);
}
static inline void write_mem(Cpu& cpu, uint32_t addr, Size sz, uint32_t v) {
    if (sz == Size::B) cpu.bus->write8(addr, (uint8_t)v);
    else if (sz == Size::W) cpu.bus->write16(addr, (uint16_t)v);
    else cpu.bus->write32(addr, v);
}

uint32_t Cpu::read_ea(EA ea, Size sz) {
    uint32_t m = mask_for(sz);
    switch (ea.kind) {
        case EA::DN: return d[ea.reg] & m;
        case EA::AN: return a[ea.reg] & m;
        case EA::IMM: return ea.val & m;
        case EA::SR: return sr & m;
        case EA::CCR: return (sr & 0xffu) & m;
        case EA::POSTINC: {
            uint32_t addr = a[ea.reg] & 0xffffffu;
            uint32_t v = read_mem(*this, addr, sz);
            a[ea.reg] += delta_for(ea.reg, sz);
            return v & m;
        }
        case EA::PREDEC: {
            a[ea.reg] -= delta_for(ea.reg, sz);
            uint32_t addr = a[ea.reg] & 0xffffffu;
            return read_mem(*this, addr, sz) & m;
        }
        default: {
            uint32_t addr = compute_ea_addr(*this, ea) & 0xffffffu;
            return read_mem(*this, addr, sz) & m;
        }
    }
}

void Cpu::write_ea(EA ea, Size sz, uint32_t val) {
    uint32_t m = mask_for(sz);
    switch (ea.kind) {
        case EA::DN: {
            uint32_t old = d[ea.reg];
            d[ea.reg] = (old & ~m) | (val & m);
            return;
        }
        case EA::AN: {
            if (sz == Size::W) a[ea.reg] = (uint32_t)(int32_t)(int16_t)(val & 0xffff);
            else if (sz == Size::L) a[ea.reg] = val;
            else a[ea.reg] = (a[ea.reg] & 0xffffff00u) | (val & 0xffu);
            return;
        }
        case EA::SR: sr = (uint16_t)(val & 0xffff); return;
        case EA::CCR: sr = (uint16_t)((sr & 0xff00u) | (val & 0xffu)); return;
        case EA::PREDEC: {
            a[ea.reg] -= delta_for(ea.reg, sz);
            uint32_t addr = a[ea.reg] & 0xffffffu;
            write_mem(*this, addr, sz, val & m);
            return;
        }
        case EA::POSTINC: {
            uint32_t addr = a[ea.reg] & 0xffffffu;
            write_mem(*this, addr, sz, val & m);
            a[ea.reg] += delta_for(ea.reg, sz);
            return;
        }
        default: {
            // NOTE: writing to an absolute/immediate/disp disps re-evaluates address
            uint32_t addr = compute_ea_addr(*this, ea) & 0xffffffu;
            write_mem(*this, addr, sz, val & m);
            return;
        }
    }
}

uint32_t Cpu::ea_addr(EA ea) {
    switch (ea.kind) {
        case EA::DN: return d[ea.reg];
        case EA::AN: return a[ea.reg];
        default: return compute_ea_addr(*this, ea);
    }
}

void Cpu::push32(uint32_t v) { a[7] -= 4; bus->write32(a[7], v); }
uint32_t Cpu::pop32() { uint32_t v = bus->read32(a[7]); a[7] += 4; return v; }
void Cpu::push16(uint16_t v) { a[7] -= 2; bus->write16(a[7], v); }
uint16_t Cpu::pop16() { uint16_t v = bus->read16(a[7]); a[7] += 2; return v; }

template<class F>
static void rmw_op(Cpu& cpu, EA dst, Size sz, F fn) {
    uint32_t m = mask_for(sz);
    if (dst.kind == EA::DN) {
        uint32_t old = cpu.d[dst.reg] & m;
        uint32_t nv = fn(old) & m;
        cpu.d[dst.reg] = (cpu.d[dst.reg] & ~m) | nv;
        return;
    }
    if (dst.kind == EA::SR) { uint32_t nv = fn(cpu.sr & 0xffff) & 0xffff; cpu.sr = (uint16_t)nv; return; }
    if (dst.kind == EA::CCR) { uint32_t nv = fn(cpu.sr & 0xff) & 0xff; cpu.sr = (uint16_t)((cpu.sr & 0xff00) | nv); return; }
    uint32_t addr = 0;
    bool post = false; int preg = 0; uint32_t pdel = 0;
    if (dst.kind == EA::PREDEC) {
        pdel = delta_for(dst.reg, sz);
        cpu.a[dst.reg] -= pdel;
        addr = cpu.a[dst.reg] & 0xffffffu;
    } else if (dst.kind == EA::POSTINC) {
        addr = cpu.a[dst.reg] & 0xffffffu;
        post = true; preg = dst.reg; pdel = delta_for(dst.reg, sz);
    } else {
        addr = compute_ea_addr(cpu, dst) & 0xffffffu;
    }
    uint32_t old = read_mem(cpu, addr, sz) & m;
    uint32_t nv = fn(old) & m;
    write_mem(cpu, addr, sz, nv);
    if (post) cpu.a[preg] += pdel;
}

static void set_nz(Cpu& cpu, uint32_t res, Size sz) {
    uint32_t m = mask_for(sz);
    res &= m;
    cpu.sr &= (uint16_t)~(Cpu::FLAG_N | Cpu::FLAG_Z);
    if (res == 0) cpu.sr |= Cpu::FLAG_Z;
    if (res & signbit_for(sz)) cpu.sr |= Cpu::FLAG_N;
}
static void flags_add(Cpu& cpu, uint32_t dst, uint32_t src, Size sz, bool carry_in, bool sticky_z, bool update_x) {
    uint32_t m = mask_for(sz);
    uint32_t sb = signbit_for(sz);
    uint32_t da = dst & m, sa = src & m;
    uint64_t sum = (uint64_t)da + (uint64_t)sa + (carry_in ? 1u : 0u);
    uint32_t res = (uint32_t)sum & m;
    bool c = sum > (uint64_t)m;
    bool v = (((~(da ^ sa)) & (da ^ res) & sb) != 0);
    bool oldz = (cpu.sr & Cpu::FLAG_Z) != 0;
    cpu.sr &= (uint16_t)~(Cpu::FLAG_N | Cpu::FLAG_Z | Cpu::FLAG_V | Cpu::FLAG_C);
    if (res & sb) cpu.sr |= Cpu::FLAG_N;
    bool z = (res == 0);
    if (sticky_z) z = oldz && z;
    if (z) cpu.sr |= Cpu::FLAG_Z;
    if (v) cpu.sr |= Cpu::FLAG_V;
    if (c) cpu.sr |= Cpu::FLAG_C;
    if (update_x) { if (c) cpu.sr |= Cpu::FLAG_X; else cpu.sr &= (uint16_t)~Cpu::FLAG_X; }
}
static void flags_sub(Cpu& cpu, uint32_t dst, uint32_t src, Size sz, bool borrow_in, bool sticky_z, bool update_x) {
    uint32_t m = mask_for(sz);
    uint32_t sb = signbit_for(sz);
    uint32_t da = dst & m, sa = src & m;
    uint64_t subtrahend = (uint64_t)sa + (borrow_in ? 1u : 0u);
    uint32_t res = (uint32_t)((uint64_t)da - subtrahend) & m;
    bool b = (uint64_t)da < subtrahend;
    bool v = (((da ^ sa) & (da ^ res) & sb) != 0);
    bool oldz = (cpu.sr & Cpu::FLAG_Z) != 0;
    cpu.sr &= (uint16_t)~(Cpu::FLAG_N | Cpu::FLAG_Z | Cpu::FLAG_V | Cpu::FLAG_C);
    if (res & sb) cpu.sr |= Cpu::FLAG_N;
    bool z = (res == 0);
    if (sticky_z) z = oldz && z;
    if (z) cpu.sr |= Cpu::FLAG_Z;
    if (v) cpu.sr |= Cpu::FLAG_V;
    if (b) cpu.sr |= Cpu::FLAG_C;
    if (update_x) { if (b) cpu.sr |= Cpu::FLAG_X; else cpu.sr &= (uint16_t)~Cpu::FLAG_X; }
}

void Cpu::reset() {
    std::memset(d, 0, sizeof(d));
    std::memset(a, 0, sizeof(a));
    sr = 0x2700;
    a[7] = bus->read32(0);
    pc = bus->read32(4);
    stopped = false; fault = false;
    instructions = 0; frame_count = 0;
}

bool Cpu::execute_one() { return md_execute(*this); }

void Cpu::move(Size sz, EA src, EA dst) {
    uint32_t v = read_ea(src, sz);
    if (dst.kind == EA::AN) { write_ea(dst, sz, v); return; }
    if (dst.kind == EA::SR) { sr = (uint16_t)(v & 0xffff); return; }
    if (dst.kind == EA::CCR) { sr = (uint16_t)((sr & 0xff00) | (v & 0xff)); return; }
    write_ea(dst, sz, v);
    set_nz(*this, v, sz);
    sr &= (uint16_t)~(FLAG_V | FLAG_C);
}
void Cpu::movea(Size sz, EA src, int an) {
    uint32_t v = read_ea(src, sz);
    if (sz == Size::W) a[an] = (uint32_t)(int32_t)(int16_t)(v & 0xffff);
    else a[an] = v;
}
void Cpu::moveq(uint32_t imm8, int dn) {
    uint32_t v = (uint32_t)(int32_t)(int8_t)(imm8 & 0xff);
    d[dn] = v;
    sr &= (uint16_t)~(FLAG_N | FLAG_Z | FLAG_V | FLAG_C);
    if (v == 0) sr |= FLAG_Z;
    if (v & 0x80000000u) sr |= FLAG_N;
}
void Cpu::lea(EA ea, int an) {
    a[an] = ea_addr(ea);
}

void Cpu::add(Size sz, EA src, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t sv = read_ea(src, sz);
        if (sz == Size::W) sv = (uint32_t)(int32_t)(int16_t)sv;
        a[dst.reg] += sv;
        return;
    }
    uint32_t sv = read_ea(src, sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_add(*this, old, sv, sz, false, false, true);
        return (old + sv) & mask_for(sz);
    });
}
void Cpu::sub(Size sz, EA src, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t sv = read_ea(src, sz);
        if (sz == Size::W) sv = (uint32_t)(int32_t)(int16_t)sv;
        a[dst.reg] -= sv;
        return;
    }
    uint32_t sv = read_ea(src, sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, old, sv, sz, false, false, true);
        return (old - sv) & mask_for(sz);
    });
}
void Cpu::adda(Size sz, EA src, int an) {
    uint32_t v = read_ea(src, sz);
    if (sz == Size::W) v = (uint32_t)(int32_t)(int16_t)v;
    a[an] += v;
}
void Cpu::suba(Size sz, EA src, int an) {
    uint32_t v = read_ea(src, sz);
    if (sz == Size::W) v = (uint32_t)(int32_t)(int16_t)v;
    a[an] -= v;
}
void Cpu::cmp(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    uint32_t dv = read_ea(dst, sz);
    flags_sub(*this, dv, sv, sz, false, false, false);
}
void Cpu::cmpa(Size sz, EA src, int an) {
    uint32_t sv = read_ea(src, sz);
    if (sz == Size::W) sv = (uint32_t)(int32_t)(int16_t)sv;
    flags_sub(*this, a[an], sv, Size::L, false, false, false);
}
void Cpu::addi(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t v = imm & mask_for(sz);
        if (sz == Size::W) v = (uint32_t)(int32_t)(int16_t)v;
        a[dst.reg] += v;
        return;
    }
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_add(*this, old, imm, sz, false, false, true);
        return (old + imm) & mask_for(sz);
    });
}
void Cpu::subi(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t v = imm & mask_for(sz);
        if (sz == Size::W) v = (uint32_t)(int32_t)(int16_t)v;
        a[dst.reg] -= v;
        return;
    }
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, old, imm, sz, false, false, true);
        return (old - imm) & mask_for(sz);
    });
}
void Cpu::cmpi(Size sz, uint32_t imm, EA dst) {
    uint32_t dv = read_ea(dst, sz);
    flags_sub(*this, dv, imm, sz, false, false, false);
}
void Cpu::andi(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::CCR) { sr = (uint16_t)((sr & 0xff00) | ((sr & 0xff) & (imm & 0xff))); return; }
    if (dst.kind == EA::SR) { sr = (uint16_t)(sr & imm); return; }
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old & imm) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::ori(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::CCR) { sr = (uint16_t)((sr & 0xff00) | ((sr & 0xff) | (imm & 0xff))); return; }
    if (dst.kind == EA::SR) { sr = (uint16_t)(sr | imm); return; }
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old | imm) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::eori(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::CCR) { sr = (uint16_t)((sr & 0xff00) | ((sr & 0xff) ^ (imm & 0xff))); return; }
    if (dst.kind == EA::SR) { sr = (uint16_t)(sr ^ imm); return; }
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old ^ imm) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::addq(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t v = imm & 7u; if (v == 0) v = 8;
        if (sz == Size::W) { /* addq.w to An acts as full 32-bit with signextended small imm */ }
        a[dst.reg] += v;
        return;
    }
    uint32_t sv = imm & mask_for(sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_add(*this, old, sv, sz, false, false, true);
        return (old + sv) & mask_for(sz);
    });
}
void Cpu::subq(Size sz, uint32_t imm, EA dst) {
    if (dst.kind == EA::AN) {
        uint32_t v = imm & 7u; if (v == 0) v = 8;
        a[dst.reg] -= v;
        return;
    }
    uint32_t sv = imm & mask_for(sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, old, sv, sz, false, false, true);
        return (old - sv) & mask_for(sz);
    });
}
void Cpu::addx(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    bool cin = (sr & FLAG_X) != 0;
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_add(*this, old, sv, sz, cin, true, true);
        return (old + sv + (cin ? 1u : 0u)) & mask_for(sz);
    });
}
void Cpu::subx(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    bool cin = (sr & FLAG_X) != 0;
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, old, sv, sz, cin, true, true);
        return (old - sv - (cin ? 1u : 0u)) & mask_for(sz);
    });
}
void Cpu::and_(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old & sv) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::or_(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old | sv) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::eor(Size sz, EA src, EA dst) {
    uint32_t sv = read_ea(src, sz);
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (old ^ sv) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::clr(Size sz, EA dst) {
    rmw_op(*this, dst, sz, [&](uint32_t) { return 0u; });
    sr &= (uint16_t)~(FLAG_N | FLAG_V | FLAG_C);
    sr |= FLAG_Z;
}
void Cpu::neg(Size sz, EA dst) {
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, 0, old, sz, false, false, true);
        return (0u - old) & mask_for(sz);
    });
}
void Cpu::negx(Size sz, EA dst) {
    bool cin = (sr & FLAG_X) != 0;
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        flags_sub(*this, 0, old, sz, cin, true, true);
        return (0u - old - (cin ? 1u : 0u)) & mask_for(sz);
    });
}
void Cpu::not_(Size sz, EA dst) {
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (~old) & mask_for(sz);
        set_nz(*this, nv, sz);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return nv;
    });
}
void Cpu::tst(Size sz, EA dst) {
    uint32_t v = read_ea(dst, sz);
    set_nz(*this, v, sz);
    sr &= (uint16_t)~(FLAG_V | FLAG_C);
}
void Cpu::tas(Size sz, EA dst) {
    (void)sz;
    rmw_op(*this, dst, Size::B, [&](uint32_t old) {
        uint32_t v = old & 0xff;
        set_nz(*this, v, Size::B);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
        return v | 0x80u;
    });
}
void Cpu::nbcd(Size sz, EA dst) {
    // BCD negate (rarely used); keep a conservative implementation
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        uint32_t nv = (0u - old) & mask_for(sz);
        set_nz(*this, nv, sz);
        return nv;
    });
}
void Cpu::swap(int dn) {
    uint32_t v = d[dn];
    v = (v << 16) | (v >> 16);
    d[dn] = v;
    set_nz(*this, v, Size::L);
    sr &= (uint16_t)~(FLAG_V | FLAG_C);
}
void Cpu::ext(Size sz, int dn) {
    if (sz == Size::W) {
        uint16_t w = (uint16_t)((int16_t)(int8_t)(d[dn] & 0xff));
        d[dn] = (d[dn] & 0xffff0000u) | w;
        set_nz(*this, w, Size::W);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
    } else {
        uint32_t v = (uint32_t)(int32_t)(int16_t)(d[dn] & 0xffff);
        d[dn] = v;
        set_nz(*this, v, Size::L);
        sr &= (uint16_t)~(FLAG_V | FLAG_C);
    }
}
void Cpu::exg(int mode, int rx, int ry) {
    (void)mode;
    // rx, ry are encoded: 0..7 Dn, 8..15 An
    auto getref = [&](int r) -> uint32_t* { return (r < 8) ? &d[r] : &a[r - 8]; };
    uint32_t* p = getref(rx); uint32_t* q = getref(ry);
    std::swap(*p, *q);
}
void Cpu::muls(EA src, int dn) {
    uint32_t sv = read_ea(src, Size::W);
    int32_t s = (int32_t)(int16_t)(sv & 0xffff);
    int32_t dv = (int32_t)(int16_t)(d[dn] & 0xffff);
    uint32_t res = (uint32_t)(s * dv);
    d[dn] = res;
    set_nz(*this, res, Size::L);
    sr &= (uint16_t)~(FLAG_V | FLAG_C);
}
void Cpu::mulu(EA src, int dn) {
    uint32_t sv = read_ea(src, Size::W) & 0xffff;
    uint32_t dv = d[dn] & 0xffff;
    uint32_t res = sv * dv;
    d[dn] = res;
    set_nz(*this, res, Size::L);
    sr &= (uint16_t)~(FLAG_V | FLAG_C);
}
void Cpu::divu(EA src, int dn) {
    uint32_t sv = read_ea(src, Size::W) & 0xffff;
    uint32_t dv = d[dn];
    sr &= (uint16_t)~(FLAG_N | FLAG_Z | FLAG_V | FLAG_C);
    if (sv == 0) { sr |= FLAG_V; return; }
    uint32_t q = dv / sv, r = dv % sv;
    if (q > 0xffffu) { sr |= FLAG_V; return; }
    d[dn] = ((r & 0xffffu) << 16) | (q & 0xffffu);
    if (q == 0) sr |= FLAG_Z;
    if (q & 0x8000u) sr |= FLAG_N;
}
void Cpu::divs(EA src, int dn) {
    int32_t sv = (int32_t)(int16_t)(read_ea(src, Size::W) & 0xffff);
    int32_t dv = (int32_t)d[dn];
    sr &= (uint16_t)~(FLAG_N | FLAG_Z | FLAG_V | FLAG_C);
    if (sv == 0) { sr |= FLAG_V; return; }
    int32_t q = dv / sv, r = dv % sv;
    if (q < -32768 || q > 32767) { sr |= FLAG_V; return; }
    d[dn] = (((uint32_t)(uint16_t)(uint16_t)r) << 16) | ((uint32_t)(uint16_t)q & 0xffffu);
    if (q == 0) sr |= FLAG_Z;
    if (q & 0x8000) sr |= FLAG_N;
}

static uint32_t do_shift(Cpu& cpu, int kind, Size sz, uint32_t count, uint32_t val) {
    uint32_t bits = (sz == Size::B) ? 8u : (sz == Size::W ? 16u : 32u);
    uint32_t m = mask_for(sz), sb = signbit_for(sz);
    val &= m;
    bool x = (cpu.sr & Cpu::FLAG_X) != 0;
    bool c = false, v = false;
    if (count == 0) {
        cpu.sr &= (uint16_t)~Cpu::FLAG_C;
        set_nz(cpu, val, sz);
        cpu.sr &= (uint16_t)~Cpu::FLAG_V;
        return val;
    }
    for (uint32_t i = 0; i < count; ++i) {
        switch (kind) {
            case 0: { // LSL
                bool out = (val & sb) != 0;
                val = (val << 1) & m;
                c = out; x = out;
                break;
            }
            case 1: { // LSR
                bool out = (val & 1u) != 0;
                val = (val >> 1) & m;
                c = out; x = out;
                break;
            }
            case 2: { // ASL
                bool out = (val & sb) != 0;
                uint32_t nv = (val << 1) & m;
                if (((nv ^ val) & sb) != 0) v = true;
                val = nv; c = out; x = out;
                break;
            }
            case 3: { // ASR
                bool out = (val & 1u) != 0;
                val = ((val >> 1) | (val & sb)) & m;
                c = out; x = out;
                break;
            }
            case 4: { // ROL
                bool out = (val & sb) != 0;
                val = ((val << 1) | (out ? 1u : 0u)) & m;
                c = out;
                break;
            }
            case 5: { // ROR
                bool out = (val & 1u) != 0;
                val = ((val >> 1) | (out ? sb : 0u)) & m;
                c = out;
                break;
            }
            case 6: { // ROXL
                bool out = (val & sb) != 0;
                bool in = x;
                val = ((val << 1) | (in ? 1u : 0u)) & m;
                x = out; c = out;
                break;
            }
            default: { // ROXR
                bool out = (val & 1u) != 0;
                bool in = x;
                val = ((val >> 1) | (in ? sb : 0u)) & m;
                x = out; c = out;
                break;
            }
        }
    }
    cpu.sr &= (uint16_t)~(Cpu::FLAG_N | Cpu::FLAG_Z | Cpu::FLAG_V | Cpu::FLAG_C);
    if (val == 0) cpu.sr |= Cpu::FLAG_Z;
    if (val & sb) cpu.sr |= Cpu::FLAG_N;
    if (v) cpu.sr |= Cpu::FLAG_V;
    if (c) cpu.sr |= Cpu::FLAG_C;
    if (kind != 4 && kind != 5) {
        if (x) cpu.sr |= Cpu::FLAG_X; else cpu.sr &= (uint16_t)~Cpu::FLAG_X;
    }
    (void)bits;
    return val;
}
void Cpu::shift_reg(int kind, Size sz, uint32_t count, bool count_from_dn, int dn) {
    uint32_t cnt = count_from_dn ? (d[count] & 63u) : (count & 63u);
    if (cnt == 0) cnt = 0;
    uint32_t old = d[dn] & mask_for(sz);
    uint32_t nv = do_shift(*this, kind, sz, cnt, old);
    uint32_t m = mask_for(sz);
    d[dn] = (d[dn] & ~m) | (nv & m);
}
void Cpu::shift_mem(int kind, Size sz, EA dst) {
    rmw_op(*this, dst, sz, [&](uint32_t old) {
        return do_shift(*this, kind, sz, 1, old);
    });
}

void Cpu::bitop(int kind, bool bit_from_dn, uint32_t bitval, EA dst) {
    uint32_t bitnum = bit_from_dn ? d[bitval] : bitval;
    if (dst.kind == EA::DN) {
        uint32_t bit = bitnum & 31u;
        uint32_t old = d[dst.reg];
        bool was = ((old >> bit) & 1u) != 0;
        if (was) sr &= (uint16_t)~FLAG_Z; else sr |= FLAG_Z;
        if (kind != 0) {
            uint32_t nv = old;
            if (kind == 1) nv |= (1u << bit);
            else if (kind == 2) nv &= ~(1u << bit);
            else nv ^= (1u << bit);
            d[dst.reg] = nv;
        }
        return;
    }
    // memory bit operations always operate on one byte
    if (kind == 0) {
        uint32_t old = read_ea(dst, Size::B) & 0xffu;
        uint32_t bit = bitnum & 7u;
        bool was = ((old >> bit) & 1u) != 0;
        if (was) sr &= (uint16_t)~FLAG_Z; else sr |= FLAG_Z;
    } else {
        uint32_t bit = bitnum & 7u;
        rmw_op(*this, dst, Size::B, [&](uint32_t old) {
            old &= 0xffu;
            bool was = ((old >> bit) & 1u) != 0;
            if (was) sr &= (uint16_t)~FLAG_Z; else sr |= FLAG_Z;
            if (kind == 1) return old | (1u << bit);
            if (kind == 2) return old & ~(1u << bit);
            return old ^ (1u << bit);
        });
    }
}

bool Cpu::condition(int cc) const {
    bool C = (sr & FLAG_C) != 0, V = (sr & FLAG_V) != 0;
    bool Z = (sr & FLAG_Z) != 0, N = (sr & FLAG_N) != 0;
    switch (cc) {
        case 0: return true;
        case 1: return false;
        case 2: return !C && !Z;
        case 3: return C || Z;
        case 4: return !C;
        case 5: return C;
        case 6: return !Z;
        case 7: return Z;
        case 8: return !V;
        case 9: return V;
        case 10: return !N;
        case 11: return N;
        case 12: return !(N ^ V);
        case 13: return (N ^ V);
        case 14: return !Z && !(N ^ V);
        case 15: return Z || (N ^ V);
        default: return false;
    }
}
void Cpu::bcc(int cc, uint32_t target, uint32_t next) {
    pc = condition(cc) ? (target & 0xffffffu) : (next & 0xffffffu);
}
void Cpu::bsr(uint32_t target, uint32_t next) {
    push32(next);
    pc = target & 0xffffffu;
}
void Cpu::dbcc(int cc, int dn, uint32_t target, uint32_t next) {
    if (condition(cc)) { pc = next & 0xffffffu; return; }
    uint16_t w = (uint16_t)((d[dn] & 0xffffu) - 1u);
    d[dn] = (d[dn] & 0xffff0000u) | w;
    pc = (w != 0xffffu) ? (target & 0xffffffu) : (next & 0xffffffu);
}
void Cpu::jmp(EA target, uint32_t next) {
    (void)next;
    pc = ea_addr(target) & 0xffffffu;
}
void Cpu::jsr(EA target, uint32_t next) {
    uint32_t t = ea_addr(target) & 0xffffffu;
    push32(next);
    pc = t;
}
void Cpu::rts() {
    pc = pop32() & 0xffffffu;
}
void Cpu::rte() {
    uint16_t s = pop16();
    sr = s;
    pc = pop32() & 0xffffffu;
}
void Cpu::rtr() {
    uint16_t c = pop16();
    sr = (uint16_t)((sr & 0xff00) | (c & 0xff));
    pc = pop32() & 0xffffffu;
}
void Cpu::movem(Size sz, EA mem, uint16_t mask, bool regs_to_mem) {
    uint32_t bytes = (sz == Size::W) ? 2u : 4u;
    auto getreg = [&](int r, uint32_t& out) -> bool {
        if (!(mask & (1u << r))) return false;
        if (sz == Size::W) {
            if (r < 8) out = d[r] & 0xffffu; else out = a[r - 8] & 0xffffu;
        } else {
            if (r < 8) out = d[r]; else out = a[r - 8];
        }
        return true;
    };
    auto setreg = [&](int r, uint32_t v) {
        if (sz == Size::W) {
            if (r < 8) d[r] = (d[r] & 0xffff0000u) | (v & 0xffffu);
            else a[r - 8] = (uint32_t)(int32_t)(int16_t)(v & 0xffff);
        } else {
            if (r < 8) d[r] = v; else a[r - 8] = v;
        }
    };
    if (regs_to_mem) {
        if (mem.kind == EA::PREDEC) {
            int ar = mem.reg;
            for (int r = 15; r >= 0; --r) {
                if (!(mask & (1u << r))) continue;
                a[ar] -= bytes;
                uint32_t v = 0; getreg(r, v);
                write_mem(*this, a[ar] & 0xffffffu, sz, v);
            }
        } else {
            uint32_t addr = compute_ea_addr(*this, mem) & 0xffffffu;
            for (int r = 0; r < 16; ++r) {
                if (!(mask & (1u << r))) continue;
                uint32_t v = 0; getreg(r, v);
                write_mem(*this, addr, sz, v);
                addr += bytes;
            }
        }
    } else {
        if (mem.kind == EA::POSTINC) {
            int ar = mem.reg;
            uint32_t addr = a[ar];
            for (int r = 0; r < 16; ++r) {
                if (!(mask & (1u << r))) continue;
                uint32_t v = read_mem(*this, addr & 0xffffffu, sz);
                setreg(r, v);
                addr += bytes;
            }
            a[ar] = addr;
        } else {
            uint32_t addr = compute_ea_addr(*this, mem) & 0xffffffu;
            for (int r = 0; r < 16; ++r) {
                if (!(mask & (1u << r))) continue;
                uint32_t v = read_mem(*this, addr, sz);
                setreg(r, v);
                addr += bytes;
            }
        }
    }
}
void Cpu::nop() {}

void Cpu::handle_interrupt(uint32_t target) {
    a[7] -= 4;
    bus->write32(a[7], pc);
    a[7] -= 2;
    bus->write16(a[7], sr);
    // Enter supervisor mode with interrupt mask raised; condition codes are
    // architecturally preserved in the saved SR frame.
    sr = (uint16_t)(0x2700u | (sr & 0x001fu));
    pc = target & 0xffffffu;
}
