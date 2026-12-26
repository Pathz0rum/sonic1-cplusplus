#pragma once
#include <cstdint>
#include <vector>
#include <string>
#include <memory>
#include <SDL3/SDL.h>

enum class Size : uint8_t { B = 0, W = 1, L = 2 };

struct EA {
    enum Kind : uint8_t {
        DN, AN, IMM, ABS, DISP, INDEX, PCI, IND, POSTINC, PREDEC, SR, CCR
    };
    Kind kind;
    uint8_t reg = 0;
    uint8_t idx = 0;
    bool idx_long = false;
    int16_t disp = 0;
    uint32_t val = 0;
    static EA dn(int n) { EA e{}; e.kind = DN; e.reg = (uint8_t)n; return e; }
    static EA an(int n) { EA e{}; e.kind = AN; e.reg = (uint8_t)n; return e; }
    static EA imm(uint32_t v) { EA e{}; e.kind = IMM; e.val = v; return e; }
    static EA abs(uint32_t a) { EA e{}; e.kind = ABS; e.val = a; return e; }
    static EA disp_ind(int areg, int16_t d) { EA e{}; e.kind = DISP; e.reg = (uint8_t)areg; e.disp = d; return e; }
    static EA index_ind(int areg, int16_t d, int ireg, bool ilong) {
        EA e{}; e.kind = INDEX; e.reg = (uint8_t)areg; e.disp = d; e.idx = (uint8_t)ireg; e.idx_long = ilong; return e;
    }
    static EA pc_index(uint32_t base, int ireg, bool ilong) {
        EA e{}; e.kind = PCI; e.val = base; e.idx = (uint8_t)ireg; e.idx_long = ilong; return e;
    }
    static EA ind(int areg) { EA e{}; e.kind = IND; e.reg = (uint8_t)areg; return e; }
    static EA postinc(int areg) { EA e{}; e.kind = POSTINC; e.reg = (uint8_t)areg; return e; }
    static EA predec(int areg) { EA e{}; e.kind = PREDEC; e.reg = (uint8_t)areg; return e; }
    static EA sr() { EA e{}; e.kind = SR; return e; }
    static EA ccr() { EA e{}; e.kind = CCR; return e; }
};

class Vdp;
class Bus;

class Cpu {
public:
    uint32_t d[8]{};
    uint32_t a[8]{};
    uint16_t sr = 0x2700;
    uint32_t pc = 0;
    Bus* bus = nullptr;
    uint64_t instructions = 0;
    uint64_t frame_count = 0;
    bool stopped = false;
    bool fault = false;

    static constexpr uint16_t FLAG_C = 0x0001;
    static constexpr uint16_t FLAG_V = 0x0002;
    static constexpr uint16_t FLAG_Z = 0x0004;
    static constexpr uint16_t FLAG_N = 0x0008;
    static constexpr uint16_t FLAG_X = 0x0010;

    void reset();
    bool execute_one();

    // CPU instruction semantics
    void move(Size sz, EA src, EA dst);
    void movea(Size sz, EA src, int an);
    void moveq(uint32_t imm8, int dn);
    void lea(EA ea, int an);
    void add(Size sz, EA src, EA dst);
    void sub(Size sz, EA src, EA dst);
    void adda(Size sz, EA src, int an);
    void suba(Size sz, EA src, int an);
    void cmp(Size sz, EA src, EA dst);
    void cmpa(Size sz, EA src, int an);
    void addi(Size sz, uint32_t imm, EA dst);
    void subi(Size sz, uint32_t imm, EA dst);
    void cmpi(Size sz, uint32_t imm, EA dst);
    void andi(Size sz, uint32_t imm, EA dst);
    void ori(Size sz, uint32_t imm, EA dst);
    void eori(Size sz, uint32_t imm, EA dst);
    void addq(Size sz, uint32_t imm, EA dst);
    void subq(Size sz, uint32_t imm, EA dst);
    void addx(Size sz, EA src, EA dst);
    void subx(Size sz, EA src, EA dst);
    void and_(Size sz, EA src, EA dst);
    void or_(Size sz, EA src, EA dst);
    void eor(Size sz, EA src, EA dst);
    void clr(Size sz, EA dst);
    void neg(Size sz, EA dst);
    void negx(Size sz, EA dst);
    void not_(Size sz, EA dst);
    void tst(Size sz, EA dst);
    void tas(Size sz, EA dst);
    void nbcd(Size sz, EA dst);
    void swap(int dn);
    void ext(Size sz, int dn);
    void exg(int mode, int rx, int ry);
    void muls(EA src, int dn);
    void mulu(EA src, int dn);
    void divs(EA src, int dn);
    void divu(EA src, int dn);
    void shift_reg(int kind, Size sz, uint32_t count, bool count_from_dn, int dn);
    void shift_mem(int kind, Size sz, EA dst);
    void bitop(int kind, bool bit_from_dn, uint32_t bitval, EA dst);
    bool condition(int cc) const;
    void bcc(int cc, uint32_t target, uint32_t next);
    void bsr(uint32_t target, uint32_t next);
    void dbcc(int cc, int dn, uint32_t target, uint32_t next);
    void jmp(EA target, uint32_t next);
    void jsr(EA target, uint32_t next);
    void rts();
    void rte();
    void rtr();
    void movem(Size sz, EA mem, uint16_t mask, bool regs_to_mem);
    void nop();

    // helpers used by generated fixed/special code
    uint32_t read_ea(EA ea, Size sz);
    void write_ea(EA ea, Size sz, uint32_t val);
    uint32_t ea_addr(EA ea);
    void set_sr(uint16_t v) { sr = v; }
    uint16_t get_sr() const { return sr; }
    void set_ccr(uint8_t v) { sr = (uint16_t)((sr & 0xff00) | v); }
    uint8_t get_ccr() const { return (uint8_t)(sr & 0xff); }
    void push32(uint32_t v);
    uint32_t pop32();
    void push16(uint16_t v);
    uint16_t pop16();
    bool flag(int bit) const { return (sr & (1u << bit)) != 0; }
    void set_flag(int bit, bool v) { if (v) sr |= (uint16_t)(1u << bit); else sr &= (uint16_t)~(1u << bit); }
    void handle_interrupt(uint32_t target);
};

class Bus {
public:
    std::vector<uint8_t> rom;        // 0x000000..0x7ffff source translated image
    std::vector<uint8_t> sound_bank; // external sound bank data at 0x71990
    std::vector<uint8_t> sound_vdp;  // external sound/vdp data at 0x79688
    uint8_t ram[0x10000]{};
    uint8_t z80ram[0x2000]{};
    uint8_t controllers_th[3]{1,1,1};
    bool buttons[8]{}; // up,down,left,right,A,B,C,Start
    uint8_t version_reg = 0x00;

    std::unique_ptr<Vdp> vdp;

    Bus();
    uint8_t read8(uint32_t addr);
    uint16_t read16(uint32_t addr);
    uint32_t read32(uint32_t addr);
    void write8(uint32_t addr, uint8_t v);
    void write16(uint32_t addr, uint16_t v);
    void write32(uint32_t addr, uint32_t v);
    bool load_assets(const std::string& dir);
};

class Vdp {
public:
    explicit Vdp(Bus* b) : bus(b) {}
    Bus* bus;
    uint8_t vram[0x10000]{};
    uint16_t cram[64]{};
    uint16_t vsram[40]{};
    uint8_t reg[24]{};
    uint16_t status = 0;
    uint16_t address = 0;
    uint8_t code = 0;
    bool cmd_pending = false;
    uint16_t cmd_hi = 0;
    bool dma_fill_pending = false;
    uint16_t read_buffer = 0;
    uint8_t read_latch = 0;

    void reset();
    void write_control16(uint16_t v);
    void write_data16(uint16_t v);
    uint16_t read_data16();
    uint16_t read_status();
    void dma_68k(uint32_t src, uint32_t length, uint32_t dst);
    void dma_fill(uint32_t dst, uint32_t length, uint16_t data);
    void dma_copy(uint32_t src, uint32_t dst, uint32_t length);
    void render(uint32_t* fb, int width, int height);
};
