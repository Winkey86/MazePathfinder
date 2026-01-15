#pragma once
#include <string>
#include <unordered_set>
#include "agents/AgentMetrics.h"

namespace ml {

struct RunConfigSnapshot {
    int width{31};
    int height{31};
    std::string generator;
    std::string visibilityMode;
    std::string agentName;
    uint32_t seed{1};
    bool randomSeed{false};
};

struct MazeMetrics {
    double wall_density{0.0};
    double avg_corridor_length{0.0};
    int dead_end_count{0};
    int loops_count{0};
};

struct LeaderboardEntry {
    std::string runId;
    std::string timestampIso;
    RunConfigSnapshot cfg;
    MazeMetrics maze;
    AgentMetrics metrics;
};

class Leaderboard {
public:
    explicit Leaderboard(std::string csvPath);

    bool Append(const LeaderboardEntry& e);

    const std::string& Path() const noexcept { return m_path; }

private:
    std::string m_path;
    bool m_headerWritten{false};
    bool m_loadedRunIds{false};
    std::unordered_set<std::string> m_writtenRunIds;
    void EnsureHeader();
    void LoadExistingRunIds();
    std::string WriteFrontierTrace(const std::string& runId, const std::vector<int>& sizes) const;
};

} // namespace ml
