#include "md_runtime.hpp"
#include <SDL3/SDL.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <cctype>

extern "C" uint32_t md_vint_addr;
extern "C" uint32_t md_hint_addr;
extern "C" uint32_t md_start_addr;
extern "C" uint32_t md_sync_branch_pc;
extern "C" uint32_t md_int_flg_addr;

static constexpr int kWidth = 320;
static constexpr int kHeight = 224;

static std::string find_assets(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--assets") == 0 && i + 1 < argc) return argv[i + 1];
    }
    if (const char* env = std::getenv("SONIC1_ASSETS")) return env;
    std::vector<std::filesystem::path> cands;
    std::error_code ec;
    auto exe = std::filesystem::absolute(argv[0], ec);
    if (!ec) {
        auto d = exe.parent_path();
        cands.push_back(d / "assets");
        cands.push_back(d / ".." / "assets");
    }
    auto cwd = std::filesystem::current_path(ec);
    if (!ec) {
        cands.push_back(cwd / "assets");
        cands.push_back(cwd / "sonic1" / "assets");
    }
    for (auto& p : cands) {
        if (std::filesystem::exists(p / "game_rom.bin", ec)) return p.string();
    }
    return "sonic1/assets";
}

static bool write_ppm(const std::string& path, const std::vector<uint32_t>& fb) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    f << "P6\n" << kWidth << " " << kHeight << "\n255\n";
    for (int i = 0; i < kWidth * kHeight; ++i) {
        uint32_t p = fb[i];
        char rgb[3] = { (char)((p >> 16) & 255), (char)((p >> 8) & 255), (char)(p & 255) };
        f.write(rgb, 3);
    }
    return true;
}

static uint32_t peek_ram8(Bus& bus, uint32_t addr) { return bus.read8(addr); }

int main(int argc, char** argv) {
    bool headless = false;
    bool debug = false;
    int max_frames = -1;
    int realtime = 1;
    std::string screenshot;
    struct InputRule { int start; int end; uint8_t mask; };
    std::vector<InputRule> input_rules;
    std::string assets = find_assets(argc, argv);
    auto parse_keys = [](const std::string& s) -> uint8_t {
        uint8_t m = 0;
        size_t p = 0;
        while (p < s.size()) {
            size_t q = s.find('+', p);
            std::string k = s.substr(p, q == std::string::npos ? std::string::npos : q - p);
            for (auto& c : k) c = (char)std::tolower((unsigned char)c);
            if (k == "up") m |= 1u << 0;
            else if (k == "down") m |= 1u << 1;
            else if (k == "left") m |= 1u << 2;
            else if (k == "right") m |= 1u << 3;
            else if (k == "a") m |= 1u << 4;
            else if (k == "b") m |= 1u << 5;
            else if (k == "c") m |= 1u << 6;
            else if (k == "start") m |= 1u << 7;
            if (q == std::string::npos) break;
            p = q + 1;
        }
        return m;
    };
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--headless") headless = true;
        else if (a == "--debug") debug = true;
        else if (a == "--frames" && i + 1 < argc) max_frames = std::atoi(argv[++i]);
        else if (a == "--no-delay") realtime = 0;
        else if (a == "--screenshot" && i + 1 < argc) screenshot = argv[++i];
        else if (a == "--input" && i + 1 < argc) {
            // Test-harness controller schedule: BEGIN[-END]:key[+key...]
            std::string spec = argv[++i];
            auto colon = spec.find(':');
            if (colon != std::string::npos) {
                std::string range = spec.substr(0, colon);
                int st = 0, en = -1;
                auto dash = range.find('-');
                if (dash == std::string::npos) st = std::atoi(range.c_str());
                else {
                    st = std::atoi(range.substr(0, dash).c_str());
                    en = std::atoi(range.substr(dash + 1).c_str());
                }
                input_rules.push_back({st, en, parse_keys(spec.substr(colon + 1))});
            }
        }
    }

    Bus bus;
    if (!bus.load_assets(assets)) {
        std::fprintf(stderr, "Failed to load translated ROM/data assets from %s (set --assets)\n", assets.c_str());
        return 2;
    }
    bus.vdp->reset();
    Cpu cpu;
    cpu.bus = &bus;
    cpu.reset();
    cpu.pc = md_start_addr;

    std::vector<uint32_t> fb(kWidth * kHeight, 0xff000000u);
    SDL_Window* win = nullptr;
    SDL_Renderer* ren = nullptr;
    SDL_Texture* tex = nullptr;
    if (!headless) {
        if (!SDL_Init(SDL_INIT_VIDEO)) {
            std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
            return 3;
        }
        win = SDL_CreateWindow("Sonic 1 native source port", 960, 672, 0);
        if (!win) {
            std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
            SDL_Quit();
            return 3;
        }
        ren = SDL_CreateRenderer(win, nullptr);
        tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, kWidth, kHeight);
    }

    auto collect_input = [&]() {
        const bool* ks = SDL_GetKeyboardState(nullptr);
        if (!ks) return;
        bus.buttons[0] = ks[SDL_SCANCODE_UP] != 0;
        bus.buttons[1] = ks[SDL_SCANCODE_DOWN] != 0;
        bus.buttons[2] = ks[SDL_SCANCODE_LEFT] != 0;
        bus.buttons[3] = ks[SDL_SCANCODE_RIGHT] != 0;
        bus.buttons[4] = ks[SDL_SCANCODE_A] != 0;
        bus.buttons[5] = ks[SDL_SCANCODE_S] != 0;
        bus.buttons[6] = ks[SDL_SCANCODE_D] != 0;
        bus.buttons[7] = ks[SDL_SCANCODE_RETURN] != 0;
    };

    bool running = true;
    int frame = 0;
    uint64_t total_instr = 0;
    int idle = 0;
    auto last_report = std::chrono::steady_clock::now();

    while (running) {
        if (!headless) {
            SDL_Event ev;
            while (SDL_PollEvent(&ev)) {
                if (ev.type == SDL_EVENT_QUIT) running = false;
                if (ev.type == SDL_EVENT_KEY_DOWN && ev.key.key == SDLK_ESCAPE) running = false;
            }
            if (!running) break;
            collect_input();
        } else {
            for (int b = 0; b < 8; ++b) bus.buttons[b] = false;
        }
        for (const auto& r : input_rules) {
            if (frame >= r.start && (r.end < 0 || frame <= r.end)) {
                for (int b = 0; b < 8; ++b) {
                    if (r.mask & (1u << b)) bus.buttons[b] = true;
                }
            }
        }

        // Detect the source's VBlank synchronization spin loop:
        //   tst.b int_flg ; bne loop  (ETC.ASM sync)
        if (cpu.pc == md_sync_branch_pc && (cpu.sr & Cpu::FLAG_Z) == 0 &&
            bus.read8(md_int_flg_addr) != 0) {
            uint32_t retpc = cpu.pc;
            // Deliver the translated VINT handler through the 68K exception frame.
            cpu.handle_interrupt(md_vint_addr);
            uint64_t guard = 0;
            while (cpu.pc != retpc) {
                if (!cpu.execute_one()) {
                    std::fprintf(stderr, "Unhandled PC in VINT: 0x%06x at frame %d\n", cpu.pc, frame);
                    running = false;
                    break;
                }
                ++total_instr; ++guard;
                if (guard > 20000000ull) {
                    std::fprintf(stderr, "VINT did not return (pc=0x%06x frame=%d)\n", cpu.pc, frame);
                    running = false;
                    break;
                }
            }
            if (!running) break;
            // Optional hint simulation hook is done by rendering; first present VDP state.
            bus.vdp->render(fb.data(), kWidth, kHeight);
            ++frame;
            ++cpu.frame_count;
            if (debug && (frame <= 5 || frame % 30 == 0)) {
                int nz_vram = 0, nz_cram = 0;
                for (auto b : bus.vdp->vram) if (b) ++nz_vram;
                for (auto w : bus.vdp->cram) if (w) ++nz_cram;
                std::fprintf(stderr, "frame %d pc=%06x ret=%06x instr=%llu gmmode=%02x int_flg=%02x vram_nz=%d cram_nz=%d reg1=%02x reg2=%02x reg4=%02x reg5=%02x reg7=%02x reg13=%02x reg16=%02x vs=%04x,%04x\n",
                    frame, cpu.pc, retpc, (unsigned long long)total_instr,
                    bus.read8(0xfff600), bus.read8(md_int_flg_addr), nz_vram, nz_cram,
                    bus.vdp->reg[1], bus.vdp->reg[2], bus.vdp->reg[4], bus.vdp->reg[5], bus.vdp->reg[7], bus.vdp->reg[13], bus.vdp->reg[16],
                    bus.vdp->vsram[0], bus.vdp->vsram[1]);
            }
            if (!headless) {
                SDL_UpdateTexture(tex, nullptr, fb.data(), kWidth * 4);
                SDL_RenderClear(ren);
                SDL_RenderTexture(ren, tex, nullptr, nullptr);
                SDL_RenderPresent(ren);
                if (realtime) SDL_Delay(16);
            }
            if (!screenshot.empty() && (max_frames < 0 || frame == max_frames)) {
                write_ppm(screenshot, fb);
            }
            if (max_frames >= 0 && frame >= max_frames) break;
            idle = 0;
            continue;
        }

        if (!cpu.execute_one()) {
            std::fprintf(stderr, "Unhandled PC 0x%06x (frame %d, instructions %llu)\n", cpu.pc, frame, (unsigned long long)total_instr);
            break;
        }
        ++total_instr;
        if ((++idle & 0xfffff) == 0) {
            auto now = std::chrono::steady_clock::now();
            if (now - last_report > std::chrono::seconds(2)) {
                std::fprintf(stderr, "progress pc=0x%06x frame=%d instr=%llu\n", cpu.pc, frame, (unsigned long long)total_instr);
                last_report = now;
            }
        }
    }

    if (headless && !screenshot.empty() && frame > 0) write_ppm(screenshot, fb);
    std::fprintf(stderr, "Stopped at frame=%d pc=0x%06x instr=%llu\n", frame, cpu.pc, (unsigned long long)total_instr);
    if (headless && !screenshot.empty() && frame == 0) write_ppm(screenshot, fb);

    if (tex) SDL_DestroyTexture(tex);
    if (ren) SDL_DestroyRenderer(ren);
    if (win) SDL_DestroyWindow(win);
    if (!headless) SDL_Quit();
    return (frame > 0 || max_frames < 0) ? 0 : 1;
}
