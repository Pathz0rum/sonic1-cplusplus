#include "md_runtime.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>

namespace {
inline uint32_t mask_for(Size sz) {
    switch (sz) { case Size::B: return 0xffu; case Size::W: return 0xffffu; default: return 0xffffffffu; }
}
inline uint32_t signbit_for(Size sz) {
    switch (sz) { case Size::B: return 0x80u; case Size::W: return 0x8000u; default: return 0x80000000u; }
}
inline uint32_t signext(uint32_t v, Size sz) {
    if (sz == Size::B) return (uint32_t)(int32_t)(int8_t)(v & 0xff);
    if (sz == Size::W) return (uint32_t)(int32_t)(int16_t)(v & 0xffff);
    return v;
}
inline uint32_t delta_for(int reg, Size sz) {
    if (reg == 7 && sz == Size::B) return 2;
    if (sz == Size::B) return 1;
    if (sz == Size::W) return 2;
    return 4;
}
}

// -------------------- Bus --------------------

Bus::Bus() { vdp = std::make_unique<Vdp>(this); }

bool Bus::load_assets(const std::string& dir) {
    auto read_file = [&](const std::string& name, std::vector<uint8_t>& out) -> bool {
        std::ifstream f(dir + "/" + name, std::ios::binary);
        if (!f) return false;
        f.seekg(0, std::ios::end);
        std::streamoff n = f.tellg();
        f.seekg(0, std::ios::beg);
        out.resize((size_t)std::max<std::streamoff>(0, n));
        if (n > 0) f.read((char*)out.data(), n);
        return true;
    };
    if (!read_file("game_rom.bin", rom)) return false;
    if (rom.size() < 0x80000) rom.resize(0x80000, 0);
    if (!read_file("sound_bank.bin", sound_bank)) sound_bank.clear();
    if (!read_file("sound_vdp.bin", sound_vdp)) sound_vdp.clear();
    return true;
}

uint8_t Bus::read8(uint32_t addr) {
    addr &= 0xffffffu;
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        uint32_t off = addr & 0x1fu;
        if (off == 0) {
            uint16_t w = vdp->read_data16();
            return (addr & 1u) ? (uint8_t)(w & 0xff) : (uint8_t)(w >> 8);
        }
        if (off == 4 || off == 8) {
            uint16_t w = (off == 4) ? vdp->read_status() : vdp->read_status();
            return (addr & 1u) ? (uint8_t)(w & 0xff) : (uint8_t)(w >> 8);
        }
        return 0;
    }
    if (addr == 0xa10001u) return version_reg;
    if (addr == 0xa10003u || addr == 0xa10005u || addr == 0xa10007u) {
        int pi = (addr == 0xa10003u) ? 0 : (addr == 0xa10005u ? 1 : 2);
        bool th_high = controllers_th[pi] != 0;
        auto line = [&](int b) -> uint8_t { return buttons[b] ? 0 : 1; };
        if (th_high) {
            uint8_t v = 0;
            v |= line(0) << 0; // up
            v |= line(1) << 1; // down
            v |= line(2) << 2; // left
            v |= line(3) << 3; // right
            v |= line(5) << 4; // B
            v |= line(6) << 5; // C
            return v;
        } else {
            uint8_t v = 0;
            v |= line(4) << 4; // A
            v |= line(7) << 5; // Start
            return v;
        }
    }
    if (addr >= 0xa00000u && addr < 0xa02000u) return z80ram[addr - 0xa00000u];
    if (addr >= 0xff0000u) return ram[addr & 0xffffu];
    if (addr >= 0x71990u && addr < 0x79688u) {
        size_t off = addr - 0x71990u;
        return off < sound_bank.size() ? sound_bank[off] : 0;
    }
    if (addr >= 0x79688u && addr < 0x80000u) {
        size_t off = addr - 0x79688u;
        return off < sound_vdp.size() ? sound_vdp[off] : 0;
    }
    if (addr < rom.size()) return rom[addr];
    if (addr == 0xa11100u || addr == 0xa11200u || addr == 0xa14000u) return 0;
    return 0;
}

uint16_t Bus::read16(uint32_t addr) {
    addr &= 0xffffffu;
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        uint32_t off = addr & 0x1fu;
        if (off == 0) return vdp->read_data16();
        if (off == 4 || off == 8) return vdp->read_status();
        return 0;
    }
    return (uint16_t)(((uint16_t)read8(addr) << 8) | read8(addr + 1));
}

uint32_t Bus::read32(uint32_t addr) {
    addr &= 0xffffffu;
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        uint16_t hi = read16(addr);
        uint16_t lo = read16(addr);
        return ((uint32_t)hi << 16) | lo;
    }
    return ((uint32_t)read16(addr) << 16) | read16(addr + 2);
}

void Bus::write8(uint32_t addr, uint8_t v) {
    addr &= 0xffffffu;
    if (addr >= 0xff0000u) { ram[addr & 0xffffu] = v; return; }
    if (addr >= 0xa00000u && addr < 0xa02000u) { z80ram[addr - 0xa00000u] = v; return; }
    if (addr == 0xa10003u || addr == 0xa10005u || addr == 0xa10007u) {
        int pi = (addr == 0xa10003u) ? 0 : (addr == 0xa10005u ? 1 : 2);
        controllers_th[pi] = (v & 0x40u) ? 1 : 0;
        return;
    }
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        uint32_t off = addr & 0x1fu;
        if (off == 0) { vdp->write_data16((uint16_t)((v << 8) | v)); }
        else if (off == 4) { vdp->write_control16((uint16_t)((v << 8) | v)); }
        return;
    }
    // ROM / sound / peripherals writes ignored
}

void Bus::write16(uint32_t addr, uint16_t v) {
    addr &= 0xffffffu;
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        uint32_t off = addr & 0x1fu;
        if (off == 0) vdp->write_data16(v);
        else if (off == 4) vdp->write_control16(v);
        return;
    }
    if (addr >= 0xff0000u) {
        ram[addr & 0xffffu] = (uint8_t)(v >> 8);
        ram[(addr + 1) & 0xffffu] = (uint8_t)(v & 0xff);
        return;
    }
    if (addr >= 0xa00000u && addr < 0xa02000u) {
        z80ram[addr - 0xa00000u] = (uint8_t)(v >> 8);
        if (addr + 1 < 0xa02000u) z80ram[addr - 0xa00000u + 1] = (uint8_t)v;
        return;
    }
    write8(addr, (uint8_t)(v >> 8));
    write8(addr + 1, (uint8_t)v);
}

void Bus::write32(uint32_t addr, uint32_t v) {
    addr &= 0xffffffu;
    if (addr >= 0xc00000u && addr < 0xc00020u) {
        write16(addr, (uint16_t)(v >> 16));
        write16(addr, (uint16_t)(v & 0xffff));
        return;
    }
    write8(addr, (uint8_t)(v >> 24));
    write8(addr + 1, (uint8_t)(v >> 16));
    write8(addr + 2, (uint8_t)(v >> 8));
    write8(addr + 3, (uint8_t)v);
}

// -------------------- VDP --------------------

void Vdp::reset() {
    std::memset(vram, 0, sizeof(vram));
    std::memset(cram, 0, sizeof(cram));
    std::memset(vsram, 0, sizeof(vsram));
    std::memset(reg, 0, sizeof(reg));
    status = 0; address = 0; code = 0; cmd_pending = false; cmd_hi = 0;
    dma_fill_pending = false; read_buffer = 0; read_latch = 0;
}

static inline uint16_t vram_word(const uint8_t* vram, uint32_t addr) {
    uint32_t a = addr & 0xffffu;
    return (uint16_t)(((uint16_t)vram[a] << 8) | vram[(a + 1) & 0xffffu]);
}

void Vdp::write_control16(uint16_t v) {
    if (cmd_pending) {
        cmd_pending = false;
        uint16_t hi = cmd_hi, lo = v;
        uint8_t cd = (hi >> 14) & 3;
        uint32_t lowaddr = hi & 0x3fffu;
        uint32_t hiaddr = (lo & 3u) << 14;
        bool dma = (lo & 0x80u) != 0;
        if (cd == 3) { // CRAM command
            address = (uint16_t)(lowaddr & 0x7fu);
            code = 1;
            if (dma) {
                uint32_t len = ((uint32_t)reg[20] << 8) | reg[19];
                uint32_t src = ((uint32_t)(reg[21]) << 1) | ((uint32_t)reg[22] << 9) | (((uint32_t)reg[23] & 0x7fu) << 17);
                uint32_t count = len;
                for (uint32_t i = 0; i < count; ++i) {
                    uint16_t w = bus->read16(src + i * 2);
                    cram[((address >> 1) + i) & 63] = w & 0x0eeeu;
                }
            }
        } else if (cd == 1) {
            if (lo & 0x10u) { // VSRAM write
                address = (uint16_t)(lowaddr & 0x7fu);
                code = 3;
            } else {
                address = (uint16_t)((hiaddr | lowaddr) & 0xffffu);
                code = 0;
                if (dma) {
                    uint32_t len = ((uint32_t)reg[20] << 8) | reg[19];
                    if ((lo & 0x40u) != 0) {
                        // VRAM copy DMA: source is stored in reg21/reg22 as a 16-bit address.
                        uint32_t src = ((uint32_t)reg[21] | ((uint32_t)reg[22] << 8)) & 0xffffu;
                        dma_copy(src, address, len);
                    } else if ((reg[23] & 0x80u) != 0) {
                        dma_fill_pending = true;
                    } else {
                        uint32_t src = ((uint32_t)(reg[21]) << 1) | ((uint32_t)reg[22] << 9) | (((uint32_t)reg[23] & 0x7fu) << 17);
                        dma_68k(src, len, address);
                    }
                }
            }
        } else if (cd == 0) { // VRAM read
            address = (uint16_t)((hiaddr | lowaddr) & 0xffffu);
            code = 2;
            read_buffer = vram_word(vram, address);
        } else { // cd == 2, CRAM read (unused in this game)
            address = (uint16_t)(lowaddr & 0x7fu);
            code = 4;
        }
        return;
    }
    if ((v & 0xc000u) == 0x8000u) {
        int r = (v >> 8) & 0x1f;
        if (r < 24) reg[r] = (uint8_t)(v & 0xff);
        cmd_pending = false;
        if (r == 0) status &= (uint16_t)~0x0008u; // rough approximation
    } else {
        cmd_pending = true;
        cmd_hi = v;
    }
}

void Vdp::write_data16(uint16_t v) {
    if (dma_fill_pending) {
        dma_fill_pending = false;
        uint32_t len = (((uint32_t)reg[20] << 8) | reg[19]) + 1;
        // VDP fill repeats a byte value at the destination address
        uint8_t fillb = (uint8_t)(v & 0xff);
        for (uint32_t i = 0; i < len; ++i) {
            if (code == 1) {
                uint32_t a = (address + i) & 0x7f;
                if ((a & 1) == 0) cram[(a >> 1) & 63] = (uint16_t)((fillb << 8) | fillb);
            } else {
                vram[(address + i) & 0xffffu] = fillb;
            }
        }
        address = (address + len) & 0xffffu;
        return;
    }
    uint32_t inc = (uint32_t)(reg[15] ? reg[15] : 2);
    if (code == 0) {
        uint32_t a = address & 0xffffu;
        vram[a] = (uint8_t)(v >> 8);
        vram[(a + 1) & 0xffffu] = (uint8_t)v;
        address = (uint16_t)((address + inc) & 0xffffu);
    } else if (code == 1) {
        uint32_t idx = (address >> 1) & 63;
        cram[idx] = v & 0x0eeeu;
        address = (uint16_t)((address + inc) & 0xffffu);
    } else if (code == 3) {
        uint32_t idx = (address >> 1) & 63;
        if (idx < 40) vsram[idx] = v;
        address = (uint16_t)((address + inc) & 0xffffu);
    }
}

uint16_t Vdp::read_data16() {
    if (code == 0 || code == 2) {
        uint32_t a = address & 0xffffu;
        uint16_t old = read_buffer;
        read_buffer = vram_word(vram, a);
        uint32_t inc = (uint32_t)(reg[15] ? reg[15] : 2);
        address = (uint16_t)((address + inc) & 0xffffu);
        return old;
    } else if (code == 1) {
        return cram[(address >> 1) & 63];
    } else if (code == 3) {
        return vsram[(address >> 1) & 63];
    }
    return 0;
}

uint16_t Vdp::read_status() {
    uint16_t s = status;
    status &= (uint16_t)~0x0080u;
    return s;
}

void Vdp::dma_68k(uint32_t src, uint32_t length, uint32_t dst) {
    for (uint32_t i = 0; i < length; ++i) {
        uint16_t w = bus->read16(src + i * 2);
        uint32_t a = (dst + i * 2) & 0xffffu;
        vram[a] = (uint8_t)(w >> 8);
        vram[(a + 1) & 0xffffu] = (uint8_t)w;
    }
    address = (uint16_t)dst;
}

void Vdp::dma_fill(uint32_t dst, uint32_t length, uint16_t data) {
    uint8_t b = (uint8_t)(data & 0xff);
    for (uint32_t i = 0; i < length; ++i) vram[(dst + i) & 0xffffu] = b;
}

void Vdp::dma_copy(uint32_t src, uint32_t dst, uint32_t length) {
    // length is in words according to this driver's macros
    for (uint32_t i = 0; i < length; ++i) {
        uint16_t w = vram_word(vram, src + i * 2);
        uint32_t a = (dst + i * 2) & 0xffffu;
        vram[a] = (uint8_t)(w >> 8);
        vram[(a + 1) & 0xffffu] = (uint8_t)w;
    }
}

static inline uint32_t cram_to_rgb(uint16_t c) {
    uint32_t r = (c >> 1) & 7u;
    uint32_t g = (c >> 5) & 7u;
    uint32_t b = (c >> 9) & 7u;
    r = (r << 5) | (r << 2) | (r >> 1);
    g = (g << 5) | (g << 2) | (g >> 1);
    b = (b << 5) | (b << 2) | (b >> 1);
    return 0xff000000u | (r << 16) | (g << 8) | b;
}

static inline int tile_pixel(const uint8_t* vram, uint32_t base, uint32_t tile, int px, int py,
                             bool hflip, bool vflip) {
    if (hflip) px = 7 - px;
    if (vflip) py = 7 - py;
    uint32_t addr = base + (tile & 0x7ffu) * 32u + (uint32_t)py * 4u + (uint32_t)(px >> 1);
    uint8_t b = vram[addr & 0xffffu];
    return (px & 1) ? (b & 0x0f) : (b >> 4);
}

void Vdp::render(uint32_t* fb, int width, int height) {
    uint32_t backdrop = cram_to_rgb(cram[(reg[7] & 0x3fu)]);
    for (int i = 0; i < width * height; ++i) fb[i] = backdrop;
    if (!(reg[1] & 0x40u)) return;

    int plane_w_cells = (reg[16] & 0x01u) ? 64 : 32;
    int plane_h_cells = (reg[16] & 0x02u) ? 64 : 32;
    int plane_w_px = plane_w_cells * 8;
    int plane_h_px = plane_h_cells * 8;

    uint32_t baseA = ((uint32_t)reg[2] << 10) & 0xffffu;
    uint32_t baseB = ((uint32_t)reg[4] << 13) & 0xffffu;
    uint32_t hscroll_base = ((uint32_t)reg[13] << 10) & 0xffffu;
    uint32_t sat_base = ((uint32_t)reg[5] << 9) & 0xffffu;
    uint32_t tile_base = 0;

    auto draw_plane_pixel = [&](uint32_t base, int sx, int sy, uint32_t hscroll, uint32_t vscroll, int want_prio) {
        // VDP scroll values are subtracted from screen coordinates (source stores
        // horizontal offsets negated); wrap around the nametable dimensions.
        int hx = (int)(int16_t)(hscroll & 0xffffu);
        int vy = (int)(int16_t)(vscroll & 0xffffu);
        int px = (sx - hx) % plane_w_px;
        int py = (sy - vy) % plane_h_px;
        if (px < 0) px += plane_w_px;
        if (py < 0) py += plane_h_px;
        int cx = px >> 3, cy = py >> 3;
        int cell_index = cy * plane_w_cells + cx;
        uint16_t ent = vram_word(vram, base + (uint32_t)cell_index * 2u);
        int tile = ent & 0x7ff;
        bool hflip = (ent & 0x0800) != 0;
        bool vflip = (ent & 0x1000) != 0;
        int pal = (ent >> 13) & 3;
        int prio = (ent >> 15) & 1;
        if (prio != want_prio) return false;
        int pix = tile_pixel(vram, tile_base, (uint32_t)tile, px & 7, py & 7, hflip, vflip);
        if (pix == 0) return false;
        uint16_t col = cram[(pal * 16 + pix) & 63];
        fb[sy * width + sx] = cram_to_rgb(col);
        return true;
    };

    // Render sprites in two priority passes
    struct SpriteDraw { int x, y, w, h, base, pal, prio; bool hflip, vflip; };
    std::vector<SpriteDraw> sprites;
    {
        int idx = 0;
        for (int count = 0; count < 80; ++count) {
            uint32_t e = sat_base + (uint32_t)(idx * 8);
            uint16_t w0 = vram_word(vram, e + 0);
            uint16_t w1 = vram_word(vram, e + 2);
            uint16_t w2 = vram_word(vram, e + 4);
            uint16_t w3 = vram_word(vram, e + 6);
            int y = (int)(w0 & 0x3ffu) - 0x80;
            int x = (int)(w3 & 0x1ffu) - 0x80;
            int wts = ((w1 >> 10) & 3) + 1;
            int hts = ((w1 >> 8) & 3) + 1;
            int prio = (w2 >> 15) & 1;
            int pal = (w2 >> 13) & 3;
            int base = w2 & 0x7ff;
            bool hf = (w2 & 0x0800) != 0;
            bool vf = (w2 & 0x1000) != 0;
            if (y > -64 && y < height + 64 && x > -64 && x < width + 64)
                sprites.push_back({x, y, wts, hts, base, pal, prio, hf, vf});
            int link = w1 & 0x7f;
            if (link == 0) break;
            idx = link;
        }
    }

    for (int sy = 0; sy < height; ++sy) {
        // horizontal scroll table: 2 words per line
        uint16_t hsa = vram_word(vram, hscroll_base + (uint32_t)sy * 4u);
        uint16_t hsb = vram_word(vram, hscroll_base + (uint32_t)sy * 4u + 2u);
        uint16_t vsa = vsram[0], vsb = vsram[1];
        uint32_t scrollA_h = (uint32_t)hsa;
        uint32_t scrollB_h = (uint32_t)hsb;
        uint32_t scrollA_v = (uint32_t)vsa;
        uint32_t scrollB_v = (uint32_t)vsb;

        auto draw_sprites_line = [&](int sx, int want_prio) -> bool {
            // Sprites are evaluated in SAT order; earlier entries have priority.
            for (const auto& sp : sprites) {
                if (sp.prio != want_prio) continue;
                int lx = sx - sp.x;
                int ly = sy - sp.y;
                int sw = sp.w * 8, sh = sp.h * 8;
                if (lx < 0 || ly < 0 || lx >= sw || ly >= sh) continue;
                int px = lx, py = ly;
                if (sp.hflip) px = sw - 1 - px;
                if (sp.vflip) py = sh - 1 - py;
                int col = px >> 3, row = py >> 3;
                int tile = sp.base + col * sp.h + row;
                int pix = tile_pixel(vram, tile_base, (uint32_t)tile, px & 7, py & 7, false, false);
                if (pix == 0) continue;
                fb[sy * width + sx] = cram_to_rgb(cram[(sp.pal * 16 + pix) & 63]);
                return true;
            }
            return false;
        };

        for (int sx = 0; sx < width; ++sx) {
            // Front-to-back Genesis priority:
            // sprites(high), plane A high, plane B high, sprites(low), plane A low, plane B low, backdrop.
            if (draw_sprites_line(sx, 1)) continue;
            if (draw_plane_pixel(baseA, sx, sy, scrollA_h, scrollA_v, 1)) continue;
            if (draw_plane_pixel(baseB, sx, sy, scrollB_h, scrollB_v, 1)) continue;
            if (draw_sprites_line(sx, 0)) continue;
            if (draw_plane_pixel(baseA, sx, sy, scrollA_h, scrollA_v, 0)) continue;
            if (draw_plane_pixel(baseB, sx, sy, scrollB_h, scrollB_v, 0)) continue;
        }
    }
}
