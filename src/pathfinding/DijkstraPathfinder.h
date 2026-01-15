#pragma once
#include <string>
#include "agents/WeightedEnvironment.h"
#include "pathfinding/PathTypes.h"

namespace ml {

class DijkstraPathfinder {
public:
    std::string Name() const { return "Dijkstra (Weighted)"; }
    PathResult FindPath(const IWeightedEnvironment& env, CellPos start, CellPos goal);
};

} // namespace ml
