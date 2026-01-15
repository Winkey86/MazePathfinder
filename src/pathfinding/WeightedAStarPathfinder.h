#pragma once
#include <string>
#include "agents/WeightedEnvironment.h"
#include "pathfinding/PathTypes.h"

namespace ml {

class WeightedAStarPathfinder {
public:
    std::string Name() const { return "A* (Weighted)"; }
    PathResult FindPath(const IWeightedEnvironment& env, CellPos start, CellPos goal);
};

} // namespace ml
