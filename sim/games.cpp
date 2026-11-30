#include "games.h"
#include "sim_core.h"
#include "file_search.h"
#include "mra_loader.h"
#include "third_party/pugixml.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{

struct GameEntry
{
    const char *name;
    const char *mraPath;      // MRA-backed loader
    bool (*handLoader)();     // hand-coded loader
    const char *unsupported;  // reason the core can't run it
};

// clang-format off
const GameEntry gGames[N_GAMES] = {
    /* GAME_KENGO    */ {"kengo",    "../releases/Ken-Go (World).mra", nullptr, nullptr},
    /* GAME_COSMCCOP */ {"cosmccop", "../releases/Cosmic Cop (World).mra", nullptr, nullptr},
};
// clang-format on

std::string gLoadedShortName = "none";
uint16_t gDipDefaults = 0x0000;

std::string RomDir()
{
    const char *romDir = std::getenv("M72_ROM_DIR");
    return romDir ? romDir : "../roms";
}

// Parse the <switches default="xx,yy"> attribute: raw bytes for dip_sw[0]
// and dip_sw[1] as MiSTer would send them via ioctl index 254.
uint16_t ParseMraDipDefaults(const char *mraPath)
{
    pugi::xml_document doc;
    if (!doc.load_file(mraPath))
        return 0;

    auto switches = doc.child("misterromdescription").child("switches");
    const char *def = switches.attribute("default").as_string(nullptr);
    if (!def)
        return 0;

    // Separator varies between MRAs: "00,06" or "00 02"
    unsigned b0 = 0, b1 = 0;
    if (sscanf(def, "%x ,%x", &b0, &b1) < 2)
        sscanf(def, "%x %x", &b0, &b1);
    return static_cast<uint16_t>((b1 << 8) | b0);
}

} // namespace

Game GameFind(const char *name)
{
    for (int i = 0; i < N_GAMES; i++)
    {
        if (strcasecmp(gGames[i].name, name) == 0)
            return (Game)i;
    }
    return GAME_INVALID;
}

const char *GameName(Game game)
{
    if (game < N_GAMES)
        return gGames[game].name;
    return "none";
}

const char *GameLoadedShortName()
{
    return gLoadedShortName.c_str();
}

uint16_t GameDipDefaults()
{
    return gDipDefaults;
}

bool GameInitMra(const char *mraPath)
{
    gFileSearch.ClearSearchPaths();
    gFileSearch.AddSearchPath(".");
    gFileSearch.AddSearchPath(RomDir());

    // Add the directory containing the MRA file as a search path
    std::string mraPathStr(mraPath);
    size_t lastSlash = mraPathStr.find_last_of("/\\");
    if (lastSlash != std::string::npos)
    {
        gFileSearch.AddSearchPath(mraPathStr.substr(0, lastSlash));
    }

    MRALoader loader;
    std::vector<uint8_t> romData;
    uint32_t address = 0;

    if (!loader.Load(mraPath, romData, address))
    {
        printf("Failed to load MRA file '%s': %s\n", mraPath, loader.GetLastError().c_str());
        return false;
    }

    if (address != 0)
    {
        printf("MRA '%s' requests a DDR load address (%08x); the M72 core has no DDR load path\n", mraPath, address);
        return false;
    }

    printf("Loaded MRA: %s (%zu bytes)\n", mraPath, romData.size());

    if (!gSimCore.SendIOCTLData(0, romData))
    {
        printf("Failed to send ROM data via ioctl\n");
        return false;
    }

    gDipDefaults = ParseMraDipDefaults(mraPath);

    // Derive a short name from the setname if the file names one we know
    size_t nameStart = (lastSlash == std::string::npos) ? 0 : lastSlash + 1;
    gLoadedShortName = mraPathStr.substr(nameStart);

    printf("Successfully loaded MRA: %s (dips %04x)\n", mraPath, gDipDefaults);
    return true;
}

bool GameInit(Game game)
{
    if (game >= N_GAMES)
    {
        printf("GameInit: invalid game\n");
        return false;
    }

    const GameEntry &entry = gGames[game];
    if (entry.unsupported)
    {
        printf("GameInit: %s\n", entry.unsupported);
        return false;
    }

    if (entry.mraPath)
    {
        if (!GameInitMra(entry.mraPath))
            return false;
    }
    else if (entry.handLoader)
    {
        if (!entry.handLoader())
            return false;
    }
    else
    {
        printf("GameInit: '%s' does not have a loader yet\n", entry.name);
        return false;
    }

    gLoadedShortName = entry.name;
    gSimCore.SetGame(game);
    return true;
}
