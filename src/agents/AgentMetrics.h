#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "core/Types.h"

namespace ml {

struct AgentMetrics {
    int steps{0};
    int path_length{0};
    int path_cost{0};
    int shortest_path_cost{0};
    double optimality_gap{0.0};
    int visited_unique{0};
    int expanded_nodes{0};
    int replans{0};
    int replan_cost{0};
    long long time_to_first_plan_ms{-1};
    long long time_in_planning_ms{0};
    long long time_in_moving_ms{0};
    double coverage{0.0};
    int backtracks{0};
    int dead_end_hits{0};
    std::vector<int> frontier_sizes;
    long long duration_ms{0};
    AgentStatus status{AgentStatus::Running};
};

} // namespace ml
