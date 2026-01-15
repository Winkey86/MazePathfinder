#include "sim/Leaderboard.h"
#include <fstream>
#include <filesystem>
#include <sstream>

namespace ml {

Leaderboard::Leaderboard(std::string csvPath) : m_path(std::move(csvPath)) {}

void Leaderboard::EnsureHeader() {
    if (m_headerWritten) return;

    const bool exists = std::filesystem::exists(m_path);
    if (exists) {
        m_headerWritten = true;
        return;
    }

    std::ofstream out(m_path, std::ios::binary);
    out << "run_id,timestamp,width,height,generator,visibility,agent,seed,random_seed,"
           "status,steps,path_length,path_cost,shortest_path_cost,optimality_gap,"
           "visited_unique,expanded_nodes,replans,replan_cost,"
           "time_to_first_plan_ms,time_in_planning_ms,time_in_moving_ms,"
           "coverage,backtracks,dead_end_hits,trace_path,"
           "maze_wall_density,maze_avg_corridor_length,maze_dead_end_count,maze_loops_count,"
           "duration_ms\n";
    m_headerWritten = true;
}

void Leaderboard::LoadExistingRunIds() {
    if (m_loadedRunIds) return;
    m_loadedRunIds = true;

    std::ifstream in(m_path, std::ios::binary);
    if (!in) return;

    std::string header;
    if (!std::getline(in, header)) return;
    if (header.rfind("run_id,", 0) != 0) return;

    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        size_t comma = line.find(',');
        if (comma == std::string::npos) continue;
        std::string runId = line.substr(0, comma);
        if (!runId.empty()) m_writtenRunIds.insert(runId);
    }
}

std::string Leaderboard::WriteFrontierTrace(const std::string& runId, const std::vector<int>& sizes) const {
    if (runId.empty() || sizes.empty()) return {};

    std::filesystem::path dir("traces");
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);

    std::filesystem::path path = dir / (runId + ".txt");
    std::ofstream out(path, std::ios::binary);
    if (!out) return {};

    for (size_t i = 0; i < sizes.size(); ++i) {
        if (i > 0) out << '|';
        out << sizes[i];
    }
    return path.generic_string();
}

bool Leaderboard::Append(const LeaderboardEntry& e) {
    EnsureHeader();
    LoadExistingRunIds();

    if (e.runId.empty()) return false;
    if (m_writtenRunIds.count(e.runId)) return false;

    std::ofstream out(m_path, std::ios::binary | std::ios::app);
    const bool success = (e.metrics.status == AgentStatus::Success);
    const std::string tracePath = WriteFrontierTrace(e.runId, e.metrics.frontier_sizes);
    out
        << e.runId << ","
        << e.timestampIso << ","
        << e.cfg.width << ","
        << e.cfg.height << ","
        << '"' << e.cfg.generator << '"' << ","
        << e.cfg.visibilityMode << ","
        << '"' << e.cfg.agentName << '"' << ","
        << e.cfg.seed << ","
        << (e.cfg.randomSeed ? 1 : 0) << ","
        << ToString(e.metrics.status) << ","
        << e.metrics.steps << ","
        << e.metrics.path_length << ","
        << e.metrics.path_cost << ","
        << e.metrics.shortest_path_cost << ",";
    if (success) out << e.metrics.optimality_gap;
    out << ","
        << e.metrics.visited_unique << ","
        << e.metrics.expanded_nodes << ","
        << e.metrics.replans << ","
        << e.metrics.replan_cost << ","
        << e.metrics.time_to_first_plan_ms << ","
        << e.metrics.time_in_planning_ms << ","
        << e.metrics.time_in_moving_ms << ","
        << e.metrics.coverage << ","
        << e.metrics.backtracks << ","
        << e.metrics.dead_end_hits << ","
        << tracePath << ","
        << e.maze.wall_density << ","
        << e.maze.avg_corridor_length << ","
        << e.maze.dead_end_count << ","
        << e.maze.loops_count << ","
        << e.metrics.duration_ms
        << "\n";

    m_writtenRunIds.insert(e.runId);
    return true;
}

} // namespace ml
