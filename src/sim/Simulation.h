#pragma once
#include <memory>
#include <string>
#include <chrono>
#include <vector>

#include "core/Maze.h"
#include "core/RNG.h"
#include "generators/IMazeGenerator.h"
#include "agents/Environment.h"
#include "agents/IAgent.h"
#include "sim/Leaderboard.h"
#include "world/WorldGraph.h"
#include "core/MaskGrid.h"
#include "sim/WorldState.h"

namespace ml {

struct ReplayFrame {
    CellPos pos{1,1};
    AgentStatus status{AgentStatus::Running};
};

enum class VisibilityMode : uint8_t { Full, Partial };

struct SimConfig {
    int width{31};
    int height{31};
    uint32_t seed{1};
    bool randomSeed{false};
    int generatorIndex{0}; // 0=DFS, 1=Prim, 2=CellularAutomata, 3=Kruskal
    VisibilityMode visibility{VisibilityMode::Full};
    int agentIndex{0}; // 0=BFS,1=A*,2=Right,3=Frontier,4=Manual,5=Energy BFS,6=Energy A*
    bool weightedMode{false};
    bool circularMode{false};
    int radius{0};
    bool energyMode{false};
    int energyStart{100};
    int foodCount{8};
    int foodEnergy{25};
};

class SimEnvironmentFull final : public IFullEnvironment {
public:
    explicit SimEnvironmentFull(const Maze* maze, CellPos exit) : m_maze(maze), m_exit(exit) {}

    int Width() const override;
    int Height() const override;
    CellPos GetExit() const override { return m_exit; }

    Sense4 SenseWalls4(CellPos at) const override;
    int CellCost(CellPos p) const override;
    bool TryMove(CellPos from, Dir dir, CellPos& outNewPos) const override;

    bool IsWall(CellPos p) const override;
    bool IsFree(CellPos p) const override;

    void SetExit(CellPos e) { m_exit = e; }
    void BindMaze(const Maze* m) { m_maze = m; }
    void BindWorldGraph(const WorldGraph* g) { m_world = g; }
    void BindMask(const MaskGrid* m) { m_mask = m; }
    void SetWeightedMode(bool enabled) { m_weighted = enabled; }

private:
    const Maze* m_maze{nullptr};
    const WorldGraph* m_world{nullptr};
    const MaskGrid* m_mask{nullptr};
    CellPos m_exit{1,1};
    bool m_weighted{false};
};

class SimEnvironmentPartial final : public IPartialEnvironment {
public:
    explicit SimEnvironmentPartial(const Maze* maze, CellPos exit) : m_maze(maze), m_exit(exit) {}

    int Width() const override;
    int Height() const override;
    CellPos GetExit() const override { return m_exit; }

    Sense4 SenseWalls4(CellPos at) const override;
    int CellCost(CellPos p) const override;
    bool TryMove(CellPos from, Dir dir, CellPos& outNewPos) const override;

    void SetExit(CellPos e) { m_exit = e; }
    void BindMaze(const Maze* m) { m_maze = m; }
    void BindWorldGraph(const WorldGraph* g) { m_world = g; }
    void BindMask(const MaskGrid* m) { m_mask = m; }
    void SetWeightedMode(bool enabled) { m_weighted = enabled; }

private:
    const Maze* m_maze{nullptr};
    const WorldGraph* m_world{nullptr};
    const MaskGrid* m_mask{nullptr};
    CellPos m_exit{1,1};
    bool m_weighted{false};
};

class Simulation {
public:
    Simulation();

    const Maze& GetMaze() const noexcept { return m_maze; }
    Maze& GetMaze() noexcept { return m_maze; }

    const SimConfig& GetConfig() const noexcept { return m_cfg; }
    SimConfig& GetConfig() noexcept { return m_cfg; }

    bool IsRunning() const noexcept { return m_running; }
    bool IsPaused() const noexcept { return m_paused; }
    CellPos GetStart() const noexcept { return m_start; }
    CellPos GetExit() const noexcept { return m_exit; }
    bool IsMaskEnabled() const noexcept { return m_mask.Enabled(); }
    bool IsCellValid(CellPos p) const noexcept { return m_mask.IsValid(p); }
    bool IsEnergyMode() const noexcept { return m_cfg.energyMode; }
    const WorldState& GetWorldState() const noexcept { return m_worldState; }

    int TicksPerFrame() const noexcept { return m_ticksPerFrame; }
    void SetTicksPerFrame(int t);

    void GenerateMaze();
    void ResetAgent(bool resetFood = true);
    void Start();
    void PauseToggle();
    void StepOnce();
    void StopReset();

    void TickMany(int ticks);

    // UI: shortest path highlight (computed when agent finishes SUCCESS)
    const std::vector<uint8_t>& ShortestPathMask() const noexcept { return m_shortestPathMask; }
    bool ShouldDrawShortestPath() const noexcept;
    int ComputeShortestPathCost() const;

    // Save the finished run to leaderboard.csv if it hasn't been recorded yet.
    // Useful for a "Save to CSV" UI button.
    bool SaveSnapshotToLeaderboard();

    // For UI: manual click
    void ManualRightClick(CellPos target);
    bool ToggleFoodAt(CellPos target, int foodEnergy, bool removeOnly, int maxFoodCount = -1);
    void ApplyFoodCells(const std::vector<FoodCell>& cells);

    const IAgent* ActiveAgent() const noexcept { return m_agent.get(); }
    IAgent* ActiveAgent() noexcept { return m_agent.get(); }

    std::string ActiveAgentName() const;

    const std::vector<ReplayFrame>& ReplayTrace() const noexcept { return m_replayTrace; }

    // Called when run ends to append leaderboard
    void AttachLeaderboard(std::shared_ptr<Leaderboard> lb) { m_leaderboard = std::move(lb); }

private:
    LeaderboardEntry MakeLeaderboardEntry() const;
    void BuildAgent();
    void FinishIfNeeded();
    void ResetWorldState(bool resetFood);
    void UpdateMazeMetrics();

private:
    Maze m_maze;
    WorldGraph m_world;
    MaskGrid m_mask;
    WorldState m_worldState;
    SimConfig m_cfg;

    std::unique_ptr<IMazeGenerator> m_genDFS;
    std::unique_ptr<IMazeGenerator> m_genPrim;
    std::unique_ptr<IMazeGenerator> m_genCellular;
    std::unique_ptr<IMazeGenerator> m_genKruskal;

    CellPos m_start{1,1};
    CellPos m_exit{1,1};
    uint32_t m_foodSeed{1};

    SimEnvironmentFull m_envFull;
    SimEnvironmentPartial m_envPartial;

    std::unique_ptr<IAgent> m_agent;

    bool m_running{false};
    bool m_paused{false};

    int m_ticksPerFrame{1};
    int m_stepLimit{0};
    int m_totalTicks{0};

    std::shared_ptr<Leaderboard> m_leaderboard;

    MazeMetrics m_mazeMetrics{};
    int m_freeCellCount{0};

    // shortest path overlay (mask of tiles)
    std::vector<uint8_t> m_shortestPathMask;

    // manual fast-travel path (manual agent only)
    bool m_fastTravelActive{false};
    std::vector<CellPos> m_fastTravelPath;
    size_t m_fastTravelIndex{0};

    // duration accounting (logic-only)
    std::chrono::steady_clock::time_point m_runStart;
    std::chrono::system_clock::time_point m_runStartWall;
    std::string m_runId;
    bool m_runLogged{false};
    std::vector<ReplayFrame> m_replayTrace;
};

} // namespace ml
