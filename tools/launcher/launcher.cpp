/* lib4speed launcher: one front end for the recompiled games (NFS II SE, NFS III Hot Pursuit).
 * Chooses track, car and race options and starts the game executable with the parameters the games understand:
 *   NFS3: NFS3_DIRECT=1 NFS3_TRACK NFS3_CAR NFS3_LAPS NFS3_OPPONENT NFS3_TRAFFIC_OFF NFS3_MANUAL NFS3_COLOR  (see docs/world-renderer-status.md)
 *   NFS2SE: --quick-race TRACK=<n> CAR=<n> (+ NFS_WORLD=1 for LIB4SPEED, NFS_SPLIT=1)
 * UI: Dear ImGui (SDL3 + SDL_Renderer backends), keyboard, mouse and gamepad navigation.
 * Settings (game directories and executables) are stored in launcher.ini next to the launcher (current directory). */

#include <SDL3/SDL.h>
#include <imgui.h>
#include <backends/imgui_impl_sdl3.h>
#include <backends/imgui_impl_sdlrenderer3.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

/* ------------------------------------------------------------------------------------------------------------ */
/* settings */

struct Settings
{
    std::string nfs3Dir, nfs3Exe, nfs2Dir, nfs2Exe;
};

static fs::path firstExisting(const std::vector<fs::path>& candidates)
{
    for (const fs::path& p : candidates)
    {
        std::error_code ec;
        if (fs::exists(p, ec))
            return fs::weakly_canonical(p, ec);
    }
    return {};
}

static Settings defaultSettings()
{
    Settings s;
    const char* basePtr = SDL_GetBasePath();
    const fs::path base = basePtr ? fs::path(basePtr) : fs::current_path();
    const fs::path nfs3 = firstExisting({ base / "../../nfs3/game", base / "../nfs3/game",
                                          fs::current_path() / "../nfs3/game", fs::current_path() / "../../nfs3/game" });
    const fs::path nfs2 = firstExisting({ base / "../../nfs2se/game", base / "../nfs2se/game", fs::current_path() / "../nfs2se/game", fs::current_path() / "../../nfs2se/game" });
    s.nfs3Dir = nfs3.string();
    s.nfs2Dir = nfs2.string();
    if (!nfs3.empty())
        s.nfs3Exe = (nfs3 / "nfs3hp").string();
    if (!nfs2.empty())
        s.nfs2Exe = (nfs2 / "nfs2sea").string();
    return s;
}

static void loadSettings(Settings& s)
{
    std::ifstream in("launcher.ini");
    std::string line;
    while (std::getline(in, line))
    {
        const size_t eq = line.find('=');
        if (eq == std::string::npos)
            continue;
        const std::string key = line.substr(0, eq), value = line.substr(eq + 1);
        if (key == "nfs3_dir") s.nfs3Dir = value;
        else if (key == "nfs3_exe") s.nfs3Exe = value;
        else if (key == "nfs2_dir") s.nfs2Dir = value;
        else if (key == "nfs2_exe") s.nfs2Exe = value;
    }
}

static void saveSettings(const Settings& s)
{
    std::ofstream out("launcher.ini");
    out << "nfs3_dir=" << s.nfs3Dir << "\nnfs3_exe=" << s.nfs3Exe << "\nnfs2_dir=" << s.nfs2Dir << "\nnfs2_exe=" << s.nfs2Exe << "\n";
}

/* ------------------------------------------------------------------------------------------------------------ */
/* NFS III data */

struct Nfs3Track { int id; std::string name; };
struct Nfs3Car { int id; std::string dir; std::string name; };

static std::vector<uint8_t> readFile(const fs::path& p)
{
    std::ifstream in(p, std::ios::binary);
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

/* track names: fedata/text/text.eng holds them in track order ("Hometown", "Redrock Ridge", ...); only tracks with a gamedata/tracks/trkNNN folder are offered */
static std::vector<Nfs3Track> loadNfs3Tracks(const fs::path& dir)
{
    std::vector<Nfs3Track> tracks;
    const std::vector<uint8_t> text = readFile(dir / "fedata/text/text.eng");
    const std::string blob(text.begin(), text.end());
    std::vector<std::string> names;
    const size_t start = blob.find(std::string("Hometown\0Redrock", 16));
    if (start != std::string::npos)
    {
        size_t pos = start;
        for (int i = 0; i < 16 && pos < blob.size(); ++i)
        {
            const size_t end = blob.find('\0', pos);
            names.push_back(blob.substr(pos, end - pos));
            pos = end + 1;
        }
    }
    for (int id = 0; id < 16; ++id)
    {
        char folder[32];
        std::snprintf(folder, sizeof(folder), "gamedata/tracks/trk%03d", id);
        if (!fs::exists(dir / folder))
            continue;
        tracks.push_back({ id, id < int(names.size()) ? names[size_t(id)] : "Track " + std::to_string(id) });
    }
    return tracks;
}

/* car list order of the game (ids written to the car selection field, read from a memory dump) and the names stored in each car.viv/fedata.eng */
static std::vector<Nfs3Car> loadNfs3Cars(const fs::path& dir)
{
    static const char* kOrder[] = { "amd7", "corv", "elni", "f355", "fm50", "scig", "jxjr", "jxk8", "cout", "diab", "merc", "sl60", "vcop", "lcop", "peln", "knoc" };
    std::vector<Nfs3Car> cars;
    for (int id = 0; id < 16; ++id)
    {
        Nfs3Car car{ id, kOrder[id], kOrder[id] };
        const std::vector<uint8_t> viv = readFile(dir / "gamedata/carmodel" / car.dir / "car.viv");
        if (viv.size() > 16 && std::memcmp(viv.data(), "BIGF", 4) == 0)
        {
            auto be32 = [&](size_t off) { return (uint32_t(viv[off]) << 24) | (uint32_t(viv[off + 1]) << 16) | (uint32_t(viv[off + 2]) << 8) | viv[off + 3]; };
            const uint32_t count = be32(8);
            size_t pos = 16;
            for (uint32_t i = 0; i < count && pos + 9 < viv.size(); ++i)
            {
                const uint32_t off = be32(pos), size = be32(pos + 4);
                pos += 8;
                std::string name;
                while (pos < viv.size() && viv[pos])
                    name += char(viv[pos++]);
                ++pos;
                if (name == "fedata.eng" && size_t(off) + size <= viv.size())
                {
                    /* printable strings: short id, manufacturer, model, (full name or price) */
                    std::vector<std::string> strs;
                    std::string cur;
                    for (uint32_t k = 0; k < size; ++k)
                    {
                        const uint8_t c = viv[off + k];
                        if (c >= 32 && c < 127)
                            cur += char(c);
                        else
                        {
                            if (cur.size() >= 4)
                                strs.push_back(cur);
                            cur.clear();
                        }
                    }
                    if (strs.size() >= 4)
                        car.name = strs[3][0] == '$' || strs[3] == "Electronic Arts" ? strs[2] : strs[3];
                    break;
                }
            }
        }
        if (!fs::exists(dir / "gamedata/carmodel" / car.dir))
            continue;
        cars.push_back(car);
    }
    return cars;
}

/* ------------------------------------------------------------------------------------------------------------ */
/* starting a game */

static std::string s_status;

static bool launch(const std::string& exe, const std::string& workDir, const std::vector<std::string>& args, const std::map<std::string, std::string>& env)
{
    if (exe.empty() || !fs::exists(exe))
    {
        s_status = "executable not found: " + exe;
        return false;
    }
    std::vector<const char*> argv;
    argv.push_back(exe.c_str());
    for (const std::string& a : args)
        argv.push_back(a.c_str());
    argv.push_back(nullptr);
    SDL_Environment* environment = SDL_CreateEnvironment(true);
    for (const auto& kv : env)
        SDL_SetEnvironmentVariable(environment, kv.first.c_str(), kv.second.c_str(), true);
    SDL_PropertiesID props = SDL_CreateProperties();
    SDL_SetPointerProperty(props, SDL_PROP_PROCESS_CREATE_ARGS_POINTER, argv.data());
    SDL_SetPointerProperty(props, SDL_PROP_PROCESS_CREATE_ENVIRONMENT_POINTER, environment);
    SDL_SetStringProperty(props, SDL_PROP_PROCESS_CREATE_WORKING_DIRECTORY_STRING, workDir.c_str());
    SDL_Process* process = SDL_CreateProcessWithProperties(props);
    SDL_DestroyProperties(props);
    SDL_DestroyEnvironment(environment);
    if (!process)
    {
        s_status = std::string("start failed: ") + SDL_GetError();
        return false;
    }
    SDL_DestroyProcess(process);   // let it run on its own
    std::string cmd = exe;
    for (const std::string& a : args)
        cmd += " " + a;
    s_status = "started: " + cmd;
    return true;
}

/* ------------------------------------------------------------------------------------------------------------ */
/* UI state */

struct Nfs3Ui
{
    std::vector<Nfs3Track> tracks;
    std::vector<Nfs3Car> cars;
    int track = 0, car = 1, laps = 2, opponent = 1;
    bool manual = false, traffic = true, setColour = false, skipMovies = true, direct = true;
    char colour[16] = "a6a19980";
    char extraArgs[128] = "";
    std::string loadedFrom;
};

struct Nfs2Ui
{
    int track = 6, car = 0;
    bool world = true, split = false;
    char extraArgs[128] = "";
};

static void inputPath(const char* label, std::string& value)
{
    char buffer[512];
    SDL_strlcpy(buffer, value.c_str(), sizeof(buffer));
    ImGui::SetNextItemWidth(-1);
    if (ImGui::InputText(label, buffer, sizeof(buffer)))
        value = buffer;
}

static void drawNfs3(Settings& settings, Nfs3Ui& ui)
{
    if (ui.loadedFrom != settings.nfs3Dir)
    {
        ui.loadedFrom = settings.nfs3Dir;
        ui.tracks = settings.nfs3Dir.empty() ? std::vector<Nfs3Track>() : loadNfs3Tracks(settings.nfs3Dir);
        ui.cars = settings.nfs3Dir.empty() ? std::vector<Nfs3Car>() : loadNfs3Cars(settings.nfs3Dir);
        ui.track = 0;
        ui.car = 1;
    }
    if (ui.tracks.empty() || ui.cars.empty())
    {
        ImGui::TextWrapped("No NFS III data found in '%s'. Set the game directory under Settings.", settings.nfs3Dir.c_str());
        return;
    }
    auto trackName = [&](int i) { return ui.tracks[size_t(i)].name.c_str(); };
    if (ImGui::BeginCombo("Track", trackName(std::min(ui.track, int(ui.tracks.size()) - 1))))
    {
        for (int i = 0; i < int(ui.tracks.size()); ++i)
            if (ImGui::Selectable(trackName(i), ui.track == i))
                ui.track = i;
        ImGui::EndCombo();
    }
    if (ImGui::BeginCombo("Car", ui.cars[size_t(std::min(ui.car, int(ui.cars.size()) - 1))].name.c_str()))
    {
        for (int i = 0; i < int(ui.cars.size()); ++i)
            if (ImGui::Selectable(ui.cars[size_t(i)].name.c_str(), ui.car == i))
                ui.car = i;
        ImGui::EndCombo();
    }
    ImGui::Checkbox("Manual transmission", &ui.manual);
    ImGui::Checkbox("Set paint code (hex, 4 bytes; Corvette: 70000077 = Torch Red, a6a19980 = Arctic White)", &ui.setColour);
    if (ui.setColour)
    {
        ImGui::SetNextItemWidth(160);
        ImGui::InputText("Paint code", ui.colour, sizeof(ui.colour));
    }
    ImGui::SliderInt("Laps", &ui.laps, 1, 20);
    static const char* kOpponent[] = { "Class A", "Class B (default)", "Class C" };
    ImGui::Combo("Opponent car", &ui.opponent, kOpponent, 3);   // stored as 1 = A, 2 = B (default); C = 3 is a guess
    ImGui::Checkbox("Traffic", &ui.traffic);
    ImGui::Checkbox("Skip movies", &ui.skipMovies);
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("Extra game arguments", ui.extraArgs, sizeof(ui.extraArgs));
    ImGui::Separator();
    if (ImGui::Button("Start race", ImVec2(200, 40)))
    {
        std::map<std::string, std::string> env;
        env["NFS3_DIRECT"] = "1";
        env["NFS3_TRACK"] = std::to_string(ui.tracks[size_t(ui.track)].id);
        env["NFS3_CAR"] = std::to_string(ui.cars[size_t(ui.car)].id);
        env["NFS3_LAPS"] = std::to_string(ui.laps);
        env["NFS3_OPPONENT"] = std::to_string(ui.opponent + 1);
        env["NFS3_TRAFFIC_OFF"] = ui.traffic ? "0" : "1";
        env["NFS3_MANUAL"] = ui.manual ? "1" : "0";
        if (ui.setColour)
            env["NFS3_COLOR"] = ui.colour;
        std::vector<std::string> args = { settings.nfs3Dir };
        if (ui.skipMovies)
            args.push_back("-nomovie");
        std::istringstream extra(ui.extraArgs);
        for (std::string a; extra >> a;)
            args.push_back(a);
        launch(settings.nfs3Exe, settings.nfs3Dir, args, env);
    }
    ImGui::SameLine();
    if (ImGui::Button("Original menu", ImVec2(160, 40)))
        launch(settings.nfs3Exe, settings.nfs3Dir, { settings.nfs3Dir, "-nomovie" }, {});
}

static void drawNfs2(Settings& settings, Nfs2Ui& ui)
{
    if (settings.nfs2Dir.empty() || !fs::exists(settings.nfs2Dir))
    {
        ImGui::TextWrapped("No NFS II SE directory set. Set it under Settings.");
        return;
    }
    ImGui::InputInt("Track number (trNN, e.g. 0, 3, 6)", &ui.track);
    ImGui::InputInt("Car number (0-14)", &ui.car);
    ui.track = std::max(0, ui.track);
    ui.car = std::max(0, ui.car);
    ImGui::Checkbox("LIB4SPEED renderer (NFS_WORLD=1)", &ui.world);
    ImGui::Checkbox("Split view original | LIB4SPEED (NFS_SPLIT=1)", &ui.split);
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("Extra KEY=VALUE arguments (e.g. car[1].carType=5)", ui.extraArgs, sizeof(ui.extraArgs));
    ImGui::Separator();
    if (ImGui::Button("Start race", ImVec2(200, 40)))
    {
        std::map<std::string, std::string> env;
        if (ui.world)
            env["NFS_WORLD"] = "1";
        if (ui.split)
            env["NFS_SPLIT"] = "1";
        std::vector<std::string> args = { settings.nfs2Dir, "--quick-race", "TRACK=" + std::to_string(ui.track), "CAR=" + std::to_string(ui.car) };
        std::istringstream extra(ui.extraArgs);
        for (std::string a; extra >> a;)
            args.push_back(a);
        launch(settings.nfs2Exe, settings.nfs2Dir, args, env);
    }
    ImGui::SameLine();
    if (ImGui::Button("Original menu", ImVec2(160, 40)))
    {
        std::map<std::string, std::string> env;
        if (ui.world)
            env["NFS_WORLD"] = "1";
        launch(settings.nfs2Exe, settings.nfs2Dir, { settings.nfs2Dir }, env);
    }
}

int main(int, char**)
{
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD))
    {
        std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_Window* window = SDL_CreateWindow("lib4speed launcher", 960, 640, SDL_WINDOW_RESIZABLE);
    SDL_Renderer* renderer = SDL_CreateRenderer(window, nullptr);
    if (!window || !renderer)
    {
        std::fprintf(stderr, "window/renderer failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_SetRenderVSync(renderer, 1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad;
    io.IniFilename = nullptr;
    io.FontGlobalScale = 1.3f;
    ImGui::StyleColorsDark();
    ImGui_ImplSDL3_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer3_Init(renderer);

    Settings settings = defaultSettings();
    loadSettings(settings);
    Nfs3Ui nfs3;
    Nfs2Ui nfs2;

    bool running = true;
    while (running)
    {
        SDL_Event event;
        while (SDL_PollEvent(&event))
        {
            ImGui_ImplSDL3_ProcessEvent(&event);
            if (event.type == SDL_EVENT_QUIT)
                running = false;
        }
        ImGui_ImplSDLRenderer3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        int w = 0, h = 0;
        SDL_GetWindowSize(window, &w, &h);
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImVec2(float(w), float(h)));
        ImGui::Begin("lib4speed", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        if (ImGui::BeginTabBar("games"))
        {
            if (ImGui::BeginTabItem("Need for Speed III: Hot Pursuit"))
            {
                drawNfs3(settings, nfs3);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("Need for Speed II SE"))
            {
                drawNfs2(settings, nfs2);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("Need for Speed: High Stakes"))
            {
                ImGui::TextWrapped("Not integrated yet (the NFS4 data formats are related to NFS III, see docs).");
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("Settings"))
            {
                inputPath("NFS III directory", settings.nfs3Dir);
                inputPath("NFS III executable (nfs3hp)", settings.nfs3Exe);
                inputPath("NFS II SE directory", settings.nfs2Dir);
                inputPath("NFS II SE executable (nfs2sea)", settings.nfs2Exe);
                if (ImGui::Button("Save"))
                {
                    saveSettings(settings);
                    s_status = "settings saved to launcher.ini";
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
        ImGui::SetCursorPosY(float(h) - ImGui::GetFrameHeightWithSpacing() * 1.5f);
        ImGui::Separator();
        ImGui::TextWrapped("%s", s_status.c_str());
        ImGui::End();

        ImGui::Render();
        SDL_SetRenderDrawColor(renderer, 20, 20, 24, 255);
        SDL_RenderClear(renderer);
        ImGui_ImplSDLRenderer3_RenderDrawData(ImGui::GetDrawData(), renderer);
        SDL_RenderPresent(renderer);
    }

    ImGui_ImplSDLRenderer3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
