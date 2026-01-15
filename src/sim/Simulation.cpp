#include "sim/Simulation.h"

#include "generators/RecursiveBacktrackerGenerator.h"
#include "generators/PrimGenerator.h"
#include "generators/CellularAutomataGenerator.h"
#include "generators/KruskalGenerator.h"

#include "pathfinding/BFSPathfinder.h"
#include "pathfinding/DijkstraPathfinder.h"

#include "agents/AgentBase.h"
#include "agents/BFSAgent.h"
#include "agents/AStarAgent.h"
#include "agents/RightHandAgent.h"
#include "agents/FrontierExplorerAgent.h"
#include "agents/ManualAgent.h"
#include "agents/WeightedEnvironment.h"
#include "agents/EnergyPlannerAgent.h"

#include <algorithm>
#include <cctype>
#include <queue>
#include <unordered_set>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <limits>

namespace ml {

static int MakeOddSize(int v) {
    v = std::clamp(v, 10, 200);
    if (v % 2 == 0) {
        if (v < 200) v += 1;
        else v -= 1;
    }
    return std::clamp(v, 11, 199); // keep inside and odd
}

static int ClampRadius(int w, int h, int r) {
    int maxR = std::min(w, h) / 2 - 1;
    if (maxR < 1) maxR = 1;
    int minR = 3;
    if (maxR < minR) minR = maxR;
    if (r <= 0) r = maxR;
    return std::clamp(r, minR, maxR);
}

static void BuildCircularMask(MaskGrid& mask, CellPos center, int radius) {
    mask.Fill(false);
    const int r2 = radius * radius;
    for (int y = 0; y < mask.Height(); ++y) {
        for (int x = 0; x < mask.Width(); ++x) {
            int dx = x - center.x;
            int dy = y - center.y;
            if (dx * dx + dy * dy <= r2) {
                mask.SetValid({x, y}, true);
            }
        }
    }
}

static bool IsBoundaryCell(const MaskGrid& mask, CellPos p) {
    if (!mask.IsValid(p)) return false;
    CellPos neigh[4] = {{p.x, p.y-1}, {p.x+1, p.y}, {p.x, p.y+1}, {p.x-1, p.y}};
    for (const auto& n : neigh) {
        if (!mask.IsValid(n)) return true;
    }
    return false;
}

static CellPos MakeOddInMask(const MaskGrid& mask, CellPos p) {
    int w = mask.Width();
    int h = mask.Height();
    p.x = std::clamp(p.x, 1, w - 2);
    p.y = std::clamp(p.y, 1, h - 2);
    if ((p.x % 2) == 0) p.x += (p.x == w - 2 ? -1 : 1);
    if ((p.y % 2) == 0) p.y += (p.y == h - 2 ? -1 : 1);
    if (mask.IsValid(p)) return p;

    const int maxR = std::max(w, h);
    for (int r = 1; r <= maxR; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                CellPos cand{p.x + dx, p.y + dy};
                if (cand.x < 1 || cand.y < 1 || cand.x > w - 2 || cand.y > h - 2) continue;
                if ((cand.x % 2) == 0 || (cand.y % 2) == 0) continue;
                if (mask.IsValid(cand)) return cand;
            }
        }
    }
    return p;
}

static CellPos PickBoundaryExit(const MaskGrid& mask, RNG& rng) {
    std::vector<CellPos> candidates;
    candidates.reserve(static_cast<size_t>(mask.Width() * mask.Height() / 8));
    for (int y = 1; y < mask.Height() - 1; ++y) {
        for (int x = 1; x < mask.Width() - 1; ++x) {
            CellPos p{x, y};
            if ((p.x % 2) == 0 || (p.y % 2) == 0) continue;
            if (!IsBoundaryCell(mask, p)) continue;
            candidates.push_back(p);
        }
    }
    if (candidates.empty()) return {1, 1};
    int idx = rng.NextInt(0, static_cast<int>(candidates.size()) - 1);
    return candidates[static_cast<size_t>(idx)];
}

static void CarveCenterRoom(Maze& maze, const MaskGrid& mask, CellPos center, int roomRadius) {
    for (int dy = -roomRadius; dy <= roomRadius; ++dy) {
        for (int dx = -roomRadius; dx <= roomRadius; ++dx) {
            CellPos p{center.x + dx, center.y + dy};
            if (!mask.IsValid(p)) continue;
            maze.SetFree(p, true);
        }
    }
}

static bool IsValidCell(const Maze& maze, const MaskGrid& mask, CellPos p) {
    if (!maze.InBounds(p)) return false;
    if (mask.Enabled() && !mask.IsValid(p)) return false;
    return true;
}

static bool IsFreeCell(const Maze& maze, const MaskGrid& mask, CellPos p) {
    if (!IsValidCell(maze, mask, p)) return false;
    return !maze.IsWall(p);
}

static int CountFreeNeighbors(const Maze& maze, const MaskGrid& mask, CellPos p) {
    int count = 0;
    CellPos n[4] = {{p.x, p.y-1}, {p.x+1, p.y}, {p.x, p.y+1}, {p.x-1, p.y}};
    for (const auto& q : n) {
        if (IsFreeCell(maze, mask, q)) count++;
    }
    return count;
}

static uint64_t EdgeKey(int a, int b) {
    uint64_t lo = static_cast<uint64_t>(std::min(a, b));
    uint64_t hi = static_cast<uint64_t>(std::max(a, b));
    return (hi << 32) | lo;
}

static void ComputeMazeMetrics(const Maze& maze, const MaskGrid& mask, MazeMetrics& out, int& outFreeCells) {
    const int w = maze.Width();
    const int h = maze.Height();
    const int total = w * h;

    std::vector<uint8_t> isFree(static_cast<size_t>(total), 0u);
    std::vector<int> deg(static_cast<size_t>(total), 0);

    int totalValid = 0;
    int wallCount = 0;
    int freeCount = 0;

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            CellPos p{x, y};
            if (!IsValidCell(maze, mask, p)) continue;
            totalValid++;
            if (maze.IsWall(p)) {
                wallCount++;
            } else {
                freeCount++;
                isFree[static_cast<size_t>(ToIndex(x, y, w))] = 1u;
            }
        }
    }

    if (totalValid == 0) {
        out = MazeMetrics{};
        outFreeCells = 0;
        return;
    }

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            CellPos p{x, y};
            if (!IsFreeCell(maze, mask, p)) continue;
            int idx = ToIndex(x, y, w);
            int d = 0;
            CellPos n[4] = {{x, y-1}, {x+1, y}, {x, y+1}, {x-1, y}};
            for (const auto& q : n) {
                if (IsFreeCell(maze, mask, q)) d++;
            }
            deg[static_cast<size_t>(idx)] = d;
        }
    }

    int deadEnds = 0;
    int edges = 0;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int idx = ToIndex(x, y, w);
            if (!isFree[static_cast<size_t>(idx)]) continue;
            if (deg[static_cast<size_t>(idx)] == 1) deadEnds++;
            if (IsFreeCell(maze, mask, {x + 1, y})) edges++;
            if (IsFreeCell(maze, mask, {x, y + 1})) edges++;
        }
    }

    int components = 0;
    std::vector<uint8_t> vis(static_cast<size_t>(total), 0u);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int idx = ToIndex(x, y, w);
            if (!isFree[static_cast<size_t>(idx)] || vis[static_cast<size_t>(idx)]) continue;
            components++;
            std::queue<CellPos> q;
            q.push({x, y});
            vis[static_cast<size_t>(idx)] = 1u;
            while (!q.empty()) {
                CellPos cur = q.front();
                q.pop();
                CellPos n[4] = {{cur.x, cur.y-1}, {cur.x+1, cur.y}, {cur.x, cur.y+1}, {cur.x-1, cur.y}};
                for (const auto& nb : n) {
                    if (!IsFreeCell(maze, mask, nb)) continue;
                    int ni = ToIndex(nb.x, nb.y, w);
                    if (vis[static_cast<size_t>(ni)]) continue;
                    vis[static_cast<size_t>(ni)] = 1u;
                    q.push(nb);
                }
            }
        }
    }

    int loops = edges - freeCount + components;
    if (loops < 0) loops = 0;

    std::unordered_set<uint64_t> visitedEdges;
    long long corridorLenSum = 0;
    int corridorCount = 0;

    auto followCorridor = [&](int startIdx, int nextIdx) {
        int length = 1;
        int prev = startIdx;
        int cur = nextIdx;
        visitedEdges.insert(EdgeKey(prev, cur));
        while (deg[static_cast<size_t>(cur)] == 2) {
            int cx = cur % w;
            int cy = cur / w;
            int next = -1;
            CellPos n[4] = {{cx, cy-1}, {cx+1, cy}, {cx, cy+1}, {cx-1, cy}};
            for (const auto& nb : n) {
                if (!IsFreeCell(maze, mask, nb)) continue;
                int ni = ToIndex(nb.x, nb.y, w);
                if (ni == prev) continue;
                next = ni;
                break;
            }
            if (next == -1) break;
            prev = cur;
            cur = next;
            if (visitedEdges.insert(EdgeKey(prev, cur)).second == false) {
                break;
            }
            length++;
        }
        corridorLenSum += length;
        corridorCount++;
    };

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int idx = ToIndex(x, y, w);
            if (!isFree[static_cast<size_t>(idx)]) continue;
            if (deg[static_cast<size_t>(idx)] == 2) continue;
            CellPos n[4] = {{x, y-1}, {x+1, y}, {x, y+1}, {x-1, y}};
            for (const auto& nb : n) {
                if (!IsFreeCell(maze, mask, nb)) continue;
                int ni = ToIndex(nb.x, nb.y, w);
                if (visitedEdges.count(EdgeKey(idx, ni))) continue;
                followCorridor(idx, ni);
            }
        }
    }

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int idx = ToIndex(x, y, w);
            if (!isFree[static_cast<size_t>(idx)]) continue;
            if (deg[static_cast<size_t>(idx)] != 2) continue;
            CellPos n[4] = {{x, y-1}, {x+1, y}, {x, y+1}, {x-1, y}};
            for (const auto& nb : n) {
                if (!IsFreeCell(maze, mask, nb)) continue;
                int ni = ToIndex(nb.x, nb.y, w);
                if (visitedEdges.count(EdgeKey(idx, ni))) continue;
                followCorridor(idx, ni);
            }
        }
    }

    out.wall_density = static_cast<double>(wallCount) / static_cast<double>(totalValid);
    out.avg_corridor_length = (corridorCount > 0)
        ? static_cast<double>(corridorLenSum) / static_cast<double>(corridorCount)
        : 0.0;
    out.dead_end_count = deadEnds;
    out.loops_count = loops;
    outFreeCells = freeCount;
}

static std::string GeneratorName(const SimConfig& cfg) {
    if (cfg.circularMode) return "Kruskal";
    if (cfg.generatorIndex == 0) return "DFS";
    if (cfg.generatorIndex == 1) return "Prim";
    if (cfg.generatorIndex == 2) return "Cellular";
    return "Kruskal";
}

static std::string SanitizeIdToken(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (unsigned char c : in) {
        if (std::isalnum(c) || c == '-' || c == '_') {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('_');
        }
    }
    if (out.empty()) out = "unknown";
    return out;
}

static std::string FormatRunIdTimestamp(const std::chrono::system_clock::time_point& tp) {
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch());
    const int msPart = static_cast<int>(ms.count() % 1000);

    std::time_t tt = std::chrono::system_clock::to_time_t(tp);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &tt);
#else
    tm = *std::localtime(&tt);
#endif

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y%m%dT%H%M%S")
        << "_" << std::setw(3) << std::setfill('0') << msPart;
    return oss.str();
}

static std::string BuildRunId(const std::chrono::system_clock::time_point& tp,
                              const SimConfig& cfg,
                              const std::string& agentName) {
    std::ostringstream oss;
    oss << FormatRunIdTimestamp(tp)
        << "_seed" << cfg.seed
        << "_rnd" << (cfg.randomSeed ? 1 : 0)
        << "_agent" << SanitizeIdToken(agentName)
        << "_gen" << SanitizeIdToken(GeneratorName(cfg));
    return oss.str();
}

int SimEnvironmentFull::Width() const { return m_maze ? m_maze->Width() : 0; }
int SimEnvironmentFull::Height() const { return m_maze ? m_maze->Height() : 0; }

Sense4 SimEnvironmentFull::SenseWalls4(CellPos at) const {
    Sense4 s{};
    if (!m_maze) return s;
    auto isBlocked = [&](CellPos p) {
        if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return true;
        return m_maze->IsWall(p);
    };
    s.n = isBlocked({at.x, at.y-1});
    s.e = isBlocked({at.x+1, at.y});
    s.s = isBlocked({at.x, at.y+1});
    s.w = isBlocked({at.x-1, at.y});
    return s;
}

int SimEnvironmentFull::CellCost(CellPos p) const {
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return 1;
    if (!m_weighted || !m_world) return 1;
    return m_world->CellCost(p);
}

bool SimEnvironmentFull::TryMove(CellPos from, Dir dir, CellPos& outNewPos) const {
    if (!m_maze) return false;
    CellPos to = m_maze->Step(from, dir);
    if (!m_maze->InBounds(to)) return false;
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(to)) return false;
    if (m_maze->IsWall(to)) return false;
    outNewPos = to;
    return true;
}

bool SimEnvironmentFull::IsWall(CellPos p) const {
    if (!m_maze) return true;
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return true;
    return m_maze->IsWall(p);
}
bool SimEnvironmentFull::IsFree(CellPos p) const {
    if (!m_maze) return false;
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return false;
    return m_maze->IsFree(p);
}

int SimEnvironmentPartial::Width() const { return m_maze ? m_maze->Width() : 0; }
int SimEnvironmentPartial::Height() const { return m_maze ? m_maze->Height() : 0; }

Sense4 SimEnvironmentPartial::SenseWalls4(CellPos at) const {
    Sense4 s{};
    if (!m_maze) return s;
    auto isBlocked = [&](CellPos p) {
        if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return true;
        return m_maze->IsWall(p);
    };
    s.n = isBlocked({at.x, at.y-1});
    s.e = isBlocked({at.x+1, at.y});
    s.s = isBlocked({at.x, at.y+1});
    s.w = isBlocked({at.x-1, at.y});
    return s;
}

int SimEnvironmentPartial::CellCost(CellPos p) const {
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(p)) return 1;
    if (!m_weighted || !m_world) return 1;
    return m_world->CellCost(p);
}

bool SimEnvironmentPartial::TryMove(CellPos from, Dir dir, CellPos& outNewPos) const {
    if (!m_maze) return false;
    CellPos to = m_maze->Step(from, dir);
    if (!m_maze->InBounds(to)) return false;
    if (m_mask && m_mask->Enabled() && !m_mask->IsValid(to)) return false;
    if (m_maze->IsWall(to)) return false;
    outNewPos = to;
    return true;
}

Simulation::Simulation()
    : m_genDFS(std::make_unique<RecursiveBacktrackerGenerator>())
    , m_genPrim(std::make_unique<PrimGenerator>())
    , m_genCellular(std::make_unique<CellularAutomataGenerator>())
    , m_genKruskal(std::make_unique<KruskalGenerator>())
    , m_envFull(&m_maze, m_exit)
    , m_envPartial(&m_maze, m_exit)
{
    m_cfg.width = 51;
    m_cfg.height = 51;
    m_cfg.seed = 1;
    m_cfg.randomSeed = true;
    m_cfg.generatorIndex = 0;
    m_cfg.visibility = VisibilityMode::Full;
    m_cfg.agentIndex = 0;
    GenerateMaze();
    ResetAgent();
}

void Simulation::SetTicksPerFrame(int t) {
    m_ticksPerFrame = std::clamp(t, 1, 50);
}

void Simulation::GenerateMaze() {
    m_cfg.width = MakeOddSize(m_cfg.width);
    m_cfg.height = MakeOddSize(m_cfg.height);

    m_mask.Resize(m_cfg.width, m_cfg.height);
    m_mask.SetEnabled(m_cfg.circularMode);

    if (m_cfg.circularMode) {
        const int radius = ClampRadius(m_cfg.width, m_cfg.height, m_cfg.radius);
        m_cfg.radius = radius;
        CellPos center{m_cfg.width / 2, m_cfg.height / 2};
        BuildCircularMask(m_mask, center, radius);

        RNG rng(m_cfg.randomSeed ? RNG().NextU32() : m_cfg.seed);
        m_start = MakeOddInMask(m_mask, center);
        m_exit = PickBoundaryExit(m_mask, rng);
        if (!m_mask.IsValid(m_exit)) {
            m_exit = MakeOddInMask(m_mask, {m_cfg.width - 2, m_cfg.height - 2});
        }
    } else {
        m_mask.Fill(true);
        m_start = {1,1};
        m_exit = {m_cfg.width - 2, m_cfg.height - 2};
    }

    MazeGenConfig gc;
    gc.width = m_cfg.width;
    gc.height = m_cfg.height;
    gc.seed = m_cfg.seed;
    gc.randomSeed = m_cfg.randomSeed;
    gc.start = m_start;
    gc.exit = m_exit;
    gc.mask = m_mask.Enabled() ? &m_mask : nullptr;

    int genIndex = m_cfg.generatorIndex;
    if (m_cfg.circularMode && genIndex == 2) genIndex = 3;

    if (genIndex == 0) {
        m_genDFS->Generate(m_maze, gc);
    } else if (genIndex == 1) {
        m_genPrim->Generate(m_maze, gc);
    } else if (genIndex == 2) {
        m_genCellular->Generate(m_maze, gc);
    } else {
        m_genKruskal->Generate(m_maze, gc);
    }

    m_world.Resize(m_cfg.width, m_cfg.height);

    // reset shortest-path overlay on new maze
    m_shortestPathMask.clear();

    // ensure start/exit are free
    m_maze.SetFree(m_start, true);
    m_maze.SetFree(m_exit, true);

    if (m_cfg.circularMode) {
        constexpr int kRoomRadius = 1;
        CarveCenterRoom(m_maze, m_mask, m_start, kRoomRadius);

        for (int y = 0; y < m_cfg.height; ++y) {
            for (int x = 0; x < m_cfg.width; ++x) {
                CellPos p{x, y};
                if (!m_mask.IsValid(p)) m_maze.SetFree(p, false);
            }
        }
    }

    UpdateMazeMetrics();
    m_foodSeed = m_cfg.randomSeed ? RNG().NextU32() : (m_cfg.seed ^ 0x9e3779b9u);
    ResetWorldState();

    m_envFull.BindMaze(&m_maze);
    m_envPartial.BindMaze(&m_maze);
    m_envFull.BindWorldGraph(&m_world);
    m_envPartial.BindWorldGraph(&m_world);
    m_envFull.BindMask(&m_mask);
    m_envPartial.BindMask(&m_mask);
    m_envFull.SetExit(m_exit);
    m_envPartial.SetExit(m_exit);
    m_envFull.SetWeightedMode(m_cfg.weightedMode);
    m_envPartial.SetWeightedMode(m_cfg.weightedMode);

    m_stepLimit = m_maze.Width() * m_maze.Height() * 20;
}

void Simulation::BuildAgent() {
    // One agent at a time. Visibility restricts allowed agents to prevent "cheating".
    // Full    -> BFS / A* / Manual (Energy mode overrides)
    // Partial -> Right-hand / Frontier / Manual
    if (m_cfg.energyMode) {
        m_cfg.visibility = VisibilityMode::Full;
        if (m_cfg.agentIndex != 5 && m_cfg.agentIndex != 6 && m_cfg.agentIndex != 4) m_cfg.agentIndex = 5;
    } else if (m_cfg.visibility == VisibilityMode::Full) {
        if (m_cfg.agentIndex == 2 || m_cfg.agentIndex == 3 || m_cfg.agentIndex == 5 || m_cfg.agentIndex == 6) {
            m_cfg.agentIndex = 0;
        }
    } else {
        if (m_cfg.agentIndex == 0 || m_cfg.agentIndex == 1 || m_cfg.agentIndex == 5 || m_cfg.agentIndex == 6) {
            m_cfg.agentIndex = 2;
        }
    }

    switch (m_cfg.agentIndex) {
    case 0: // BFS
        m_agent = std::make_unique<BFSAgent>(&m_envFull);
        break;
    case 1: // A*
        m_agent = std::make_unique<AStarAgent>(&m_envFull);
        break;
    case 2: // Right-hand
        m_agent = std::make_unique<RightHandAgent>(&m_envPartial);
        break;
    case 3: // Frontier
        m_agent = std::make_unique<FrontierExplorerAgent>(&m_envPartial);
        break;
    case 5: // Energy BFS
        m_agent = std::make_unique<EnergyPlannerAgent>(&m_envFull, &m_worldState, m_cfg.energyStart,
                                                       EnergyPlannerAgent::Mode::BFS);
        break;
    case 6: // Energy A*
        m_agent = std::make_unique<EnergyPlannerAgent>(&m_envFull, &m_worldState, m_cfg.energyStart,
                                                       EnergyPlannerAgent::Mode::AStar);
        break;
    case 4: // Manual
    default:
        if (m_cfg.visibility == VisibilityMode::Partial) {
            m_agent = std::make_unique<ManualAgent>(&m_envPartial);
        } else {
            m_agent = std::make_unique<ManualAgent>(&m_envFull);
        }
        break;
    }

    if (m_agent) {
        m_agent->OnMazeChanged(m_maze.Width(), m_maze.Height());
        m_agent->Reset(m_start, m_exit);
    }
}

void Simulation::ResetAgent() {
    m_running = false;
    m_paused = false;
    m_totalTicks = 0;
    m_shortestPathMask.clear();
    m_runId.clear();
    m_runLogged = false;
    m_replayTrace.clear();
    m_envFull.SetWeightedMode(m_cfg.weightedMode);
    m_envPartial.SetWeightedMode(m_cfg.weightedMode);
    ResetWorldState();
    BuildAgent();
}

void Simulation::Start() {
    if (!m_agent) BuildAgent();
    if (!m_agent) return;
    m_running = true;
    m_paused = false;
    m_totalTicks = 0;

    m_agent->Reset(m_start, m_exit);
    m_agent->Start();
    m_runStart = std::chrono::steady_clock::now();
    m_runStartWall = std::chrono::system_clock::now();
    m_runId = BuildRunId(m_runStartWall, m_cfg, m_agent ? m_agent->Name() : std::string{});
    m_runLogged = false;
    m_replayTrace.clear();
    m_replayTrace.push_back({m_start, AgentStatus::Running});
}

void Simulation::PauseToggle() {
    if (!m_running) return;
    m_paused = !m_paused;
}

void Simulation::StepOnce() {
    if (!m_running) {
        // allow single-step by auto-starting
        Start();
        m_paused = true;
    }
    if (!m_paused) {
        TickMany(1);
        return;
    }
    m_paused = false;
    TickMany(1);
    if (m_running) m_paused = true;
}

void Simulation::StopReset() {
    ResetAgent();
}

void Simulation::TickMany(int ticks) {
    if (!m_running || m_paused || !m_agent) return;

    for (int i = 0; i < ticks; ++i) {
        if (!m_running || !m_agent) break;

        auto* base = dynamic_cast<AgentBase*>(m_agent.get());
        if (base) base->BeginTick();

        auto t0 = std::chrono::steady_clock::now();
        CellPos prevPos = m_agent->Position();
        m_agent->Tick();
        CellPos newPos = m_agent->Position();
        auto t1 = std::chrono::steady_clock::now();
        long long tickMs = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        long long runElapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - m_runStart).count();

        auto& m = const_cast<AgentMetrics&>(m_agent->Metrics());
        if (newPos != prevPos) {
            int stepCost = m_envFull.CellCost(newPos);
            m.path_cost += std::max(1, stepCost);
            if (CountFreeNeighbors(m_maze, m_mask, newPos) <= 1) {
                m.dead_end_hits++;
            }
            if (m_cfg.energyMode) {
                m_worldState.ConsumeEnergy(std::max(1, stepCost));
                if (m_worldState.HasFood(newPos)) {
                    int gain = m_worldState.TakeFood(newPos);
                    m_worldState.AddEnergy(gain);
                }
                if (m_worldState.Energy() <= 0 && newPos != m_exit) {
                    m_agent->RequestStopFail();
                }
            }
        }
        m.duration_ms = runElapsedMs;
        if (base) {
            if (base->DidMoveThisTick()) m.time_in_moving_ms += tickMs;
            else m.time_in_planning_ms += tickMs;
            if (base->ConsumePlanFoundThisTick() && m.time_to_first_plan_ms < 0) {
                m.time_to_first_plan_ms = runElapsedMs;
            }
        }

        const auto& frontier = m_agent->FrontierMask();
        if (!frontier.empty()) {
            int count = 0;
            for (uint8_t v : frontier) if (v) count++;
            m.frontier_sizes.push_back(count);
        }

        m_replayTrace.push_back({m_agent->Position(), m_agent->Status()});

        m_totalTicks++;

        if (m_totalTicks > m_stepLimit) {
            m_agent->RequestStopFail();
        }

        FinishIfNeeded();
    }
}

void Simulation::ResetWorldState() {
    m_worldState.Resize(m_cfg.width, m_cfg.height);
    m_worldState.ClearFood();
    if (!m_cfg.energyMode) {
        m_worldState.ResetEnergy(1000000);
        return;
    }
    m_worldState.ResetEnergy(m_cfg.energyStart);
    RNG rng(m_foodSeed);
    m_worldState.PlaceFoodRandom(m_cfg.foodCount, m_cfg.foodEnergy, m_maze,
                                 m_mask.Enabled() ? &m_mask : nullptr,
                                 rng, m_start, m_exit);
}

void Simulation::UpdateMazeMetrics() {
    ComputeMazeMetrics(m_maze, m_mask, m_mazeMetrics, m_freeCellCount);
}

void Simulation::FinishIfNeeded() {
    if (!m_agent) return;
    if (m_agent->Status() == AgentStatus::Running) return;

    m_running = false;
    m_paused = false;

    // compute shortest path overlay when the agent succeeds
    if (m_agent->Status() == AgentStatus::Success) {
        BFSPathfinder bfs;
        auto r = bfs.FindPath(m_maze, m_start, m_exit);
        if (r.found) {
            const int w = m_maze.Width();
            const int h = m_maze.Height();
            m_shortestPathMask.assign(static_cast<size_t>(w * h), 0u);
            for (const auto& p : r.path) {
                if (m_maze.InBounds(p)) {
                    m_shortestPathMask[static_cast<size_t>(ToIndex(p.x, p.y, w))] = 1u;
                }
            }
        } else {
            m_shortestPathMask.clear();
        }
    } else {
        m_shortestPathMask.clear();
    }

    // append leaderboard
    auto& m = const_cast<AgentMetrics&>(m_agent->Metrics());
    const long long runElapsedMs =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - m_runStart).count();
    m.duration_ms = runElapsedMs;
    int shortest = ComputeShortestPathCost();
    m.shortest_path_cost = (shortest > 0) ? shortest : 0;
    if (m.status == AgentStatus::Success && m.shortest_path_cost > 0 && m.path_cost > 0) {
        m.optimality_gap = static_cast<double>(m.path_cost) / static_cast<double>(m.shortest_path_cost);
    } else if (m.status == AgentStatus::Success) {
        m.optimality_gap = 0.0;
    } else {
        m.optimality_gap = std::numeric_limits<double>::quiet_NaN();
        m.time_to_first_plan_ms = -1;
        m.time_in_planning_ms = -1;
        m.time_in_moving_ms = -1;
    }
    if (m_freeCellCount > 0) {
        m.coverage = static_cast<double>(m.visited_unique) / static_cast<double>(m_freeCellCount);
    } else {
        m.coverage = 0.0;
    }

    if (m_leaderboard && !m_runLogged) {
        if (m_leaderboard->Append(MakeLeaderboardEntry())) {
            m_runLogged = true;
        }
    }
}

bool Simulation::ShouldDrawShortestPath() const noexcept {
    if (!m_agent) return false;
    return (m_agent->Status() == AgentStatus::Success) && !m_shortestPathMask.empty();
}

int Simulation::ComputeShortestPathCost() const {
    WeightedEnvironmentAdapter env(&m_envFull);
    env.SetRevealPolicy(WeightedEnvironmentAdapter::RevealPolicy::Full);
    DijkstraPathfinder dijkstra;
    auto r = dijkstra.FindPath(env, m_start, m_exit);
    return r.found ? r.totalCost : -1;
}

LeaderboardEntry Simulation::MakeLeaderboardEntry() const {
    // timestamp ISO
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &tt);
#else
    tm = *std::localtime(&tt);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S");

    RunConfigSnapshot snap;
    snap.width = m_cfg.width;
    snap.height = m_cfg.height;
    snap.generator = GeneratorName(m_cfg);
    snap.visibilityMode = (m_cfg.visibility == VisibilityMode::Full) ? "Full" : "Partial";
    snap.agentName = m_agent ? m_agent->Name() : std::string{};
    snap.seed = m_cfg.seed;
    snap.randomSeed = m_cfg.randomSeed;

    LeaderboardEntry e;
    e.runId = m_runId;
    e.timestampIso = oss.str();
    e.cfg = snap;
    e.maze = m_mazeMetrics;
    e.metrics = m_agent ? m_agent->Metrics() : AgentMetrics{};
    return e;
}

bool Simulation::SaveSnapshotToLeaderboard() {
    if (!m_leaderboard || !m_agent) return false;
    if (m_agent->Status() == AgentStatus::Running) return false;
    if (m_runLogged) return false;
    const bool wrote = m_leaderboard->Append(MakeLeaderboardEntry());
    if (wrote) m_runLogged = true;
    return wrote;
}

void Simulation::ManualRightClick(CellPos target) {
    if (!m_agent) return;
    // Only manual supports it; safe cast
    if (auto* man = dynamic_cast<ManualAgent*>(m_agent.get())) {
        man->OnRightClick(target);
    }
}

std::string Simulation::ActiveAgentName() const {
    return m_agent ? m_agent->Name() : std::string{};
}

} // namespace ml
