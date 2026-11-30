#ifndef GAMES_H
#define GAMES_H 1

#include <stdint.h>

// Directly loadable games (zips expected in ../roms, override with M72_ROM_DIR).
enum Game : uint8_t
{
    GAME_KENGO = 0, // Ken-Go (World), secure V35 - via releases MRA
    GAME_COSMCCOP,  // Cosmic Cop (World), plain V35 - via releases MRA

    N_GAMES,

    GAME_INVALID = 0xff
};

// SDRAM region base addresses (byte addresses), from rtl/m72_pkg.sv LOAD_REGIONS
static const uint32_t CPU_ROM_SDR_BASE    = 0x0000000;
static const uint32_t SPRITE_ROM_SDR_BASE = 0x0100000; // stored 64-bit reordered
static const uint32_t BG_B_ROM_SDR_BASE   = 0x0200000;
static const uint32_t CPU_RAM_SDR_BASE    = 0x0400000; // work RAM, not loaded
static const uint32_t BG_A_ROM_SDR_BASE   = 0x1000000;

// rom_loader stream region indices (order of LOAD_REGIONS in rtl/m72_pkg.sv)
enum RomRegion : uint8_t
{
    REGION_CPU_ROM = 0,
    REGION_SPRITE,
    REGION_BG_A,
    REGION_BG_B,
    REGION_SECURE,
    REGION_SAMPLES,
    REGION_OFFSETS,
    REGION_PROTECT,
    REGION_SOUND,
};

Game GameFind(const char *name);
const char *GameName(Game game);
const char *GameLoadedShortName();

bool GameInit(Game game);
bool GameInitMra(const char *mraPath);

// DIP switch defaults for the loaded game ({dip_sw[1], dip_sw[0]}, active-high
// as presented to sim_top's dipswitch port)
uint16_t GameDipDefaults();

#endif // GAMES_H
