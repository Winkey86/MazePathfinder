#include "pathfinding/WeightedAStarPathfinder.h"
#include <queue>
#include <limits>
#include <algorithm>
#include <cmath>

namespace ml {

struct WNode {
    int f;
    int g;
    CellPos pos;
};

struct WCmp {
    bool operator()(const WNode& a, const WNode& b) const noexcept {
        if (a.f != b.f) return a.f > b.f;
        return a.g > b.g;
    }
};

static int Manhattan(CellPos a, CellPos b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

static bool InBounds(CellPos p, int w, int h) {
    return p.x >= 0 && p.y >= 0 && p.x < w && p.y < h;
}

PathResult WeightedAStarPathfinder::FindPath(const IWeightedEnvironment& env, CellPos start, CellPos goal) {
    PathResult res;
    const int w = env.Width();
    const int h = env.Height();
    if (w <= 0 || h <= 0) return res;
    if (!InBounds(start, w, h) || !InBounds(goal, w, h)) return res;
    if (start == goal) {
        res.found = true;
        res.path = {start};
        res.totalCost = 0;
        return res;
    }

    const int N = w * h;
    const int INF = std::numeric_limits<int>::max() / 4;
    const int minStepCost = 1;

    std::vector<int> gScore(static_cast<size_t>(N), INF);
    std::vector<int> prev(static_cast<size_t>(N), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(N), 0u);

    auto idx = [&](CellPos p) { return ToIndex(p.x, p.y, w); };

    std::priority_queue<WNode, std::vector<WNode>, WCmp> open;
    gScore[static_cast<size_t>(idx(start))] = 0;
    open.push({Manhattan(start, goal) * minStepCost, 0, start});

    while (!open.empty()) {
        WNode curN = open.top();
        open.pop();
        CellPos cur = curN.pos;
        int ci = idx(cur);
        if (closed[static_cast<size_t>(ci)]) continue;
        closed[static_cast<size_t>(ci)] = 1u;
        res.expandedNodes++;

        if (cur == goal) {
            res.found = true;
            break;
        }

        auto neigh = env.Neighbors(cur);
        for (const auto& nb : neigh) {
            if (!InBounds(nb.pos, w, h)) continue;
            int ni = idx(nb.pos);
            if (closed[static_cast<size_t>(ni)]) continue;
            int stepCost = std::max(1, nb.cost);
            int tentativeG = gScore[static_cast<size_t>(ci)] + stepCost;
            if (tentativeG < gScore[static_cast<size_t>(ni)]) {
                gScore[static_cast<size_t>(ni)] = tentativeG;
                prev[static_cast<size_t>(ni)] = ci;
                int f = tentativeG + Manhattan(nb.pos, goal) * minStepCost;
                open.push({f, tentativeG, nb.pos});
            }
        }
    }

    const int gi = idx(goal);
    if (!res.found) return res;
    if (gScore[static_cast<size_t>(gi)] >= INF) return res;

    res.totalCost = gScore[static_cast<size_t>(gi)];
    std::vector<CellPos> path;
    int curi = gi;
    while (curi != -1) {
        path.push_back({curi % w, curi / w});
        curi = prev[static_cast<size_t>(curi)];
    }
    std::reverse(path.begin(), path.end());
    res.path = std::move(path);
    return res;
}

} // namespace ml
