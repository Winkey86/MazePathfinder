#include "pathfinding/DijkstraPathfinder.h"
#include <queue>
#include <limits>
#include <algorithm>

namespace ml {

struct DjNode {
    int dist;
    CellPos pos;
};

struct DjCmp {
    bool operator()(const DjNode& a, const DjNode& b) const noexcept {
        return a.dist > b.dist;
    }
};

static bool InBounds(CellPos p, int w, int h) {
    return p.x >= 0 && p.y >= 0 && p.x < w && p.y < h;
}

PathResult DijkstraPathfinder::FindPath(const IWeightedEnvironment& env, CellPos start, CellPos goal) {
    PathResult res;
    const int w = env.Width();
    const int h = env.Height();
    if (w <= 0 || h <= 0) return res;
    if (!InBounds(start, w, h) || !InBounds(goal, w, h)) return res;

    const int N = w * h;
    const int INF = std::numeric_limits<int>::max() / 4;

    std::vector<int> dist(static_cast<size_t>(N), INF);
    std::vector<int> prev(static_cast<size_t>(N), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(N), 0u);

    auto idx = [&](CellPos p) { return ToIndex(p.x, p.y, w); };

    dist[static_cast<size_t>(idx(start))] = 0;
    std::priority_queue<DjNode, std::vector<DjNode>, DjCmp> open;
    open.push({0, start});

    while (!open.empty()) {
        DjNode curN = open.top();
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
            int nd = dist[static_cast<size_t>(ci)] + std::max(1, nb.cost);
            if (nd < dist[static_cast<size_t>(ni)]) {
                dist[static_cast<size_t>(ni)] = nd;
                prev[static_cast<size_t>(ni)] = ci;
                open.push({nd, nb.pos});
            }
        }
    }

    int gi = idx(goal);
    if (!res.found) {
        if (start == goal) {
            res.found = true;
        } else {
            return res;
        }
    }

    if (start == goal) {
        res.path = {start};
        res.totalCost = 0;
        return res;
    }

    if (dist[static_cast<size_t>(gi)] >= INF) {
        res.found = false;
        return res;
    }
    res.totalCost = dist[static_cast<size_t>(gi)];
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
