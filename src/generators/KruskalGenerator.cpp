#include "generators/KruskalGenerator.h"
#include <vector>
#include <algorithm>

namespace ml {

static CellPos MakeOddInBounds(const Maze& m, CellPos p) {
    if (p.x < 1) p.x = 1;
    if (p.y < 1) p.y = 1;
    if (p.x > m.Width() - 2) p.x = m.Width() - 2;
    if (p.y > m.Height() - 2) p.y = m.Height() - 2;
    if ((p.x % 2) == 0) p.x += (p.x == m.Width() - 2 ? -1 : 1);
    if ((p.y % 2) == 0) p.y += (p.y == m.Height() - 2 ? -1 : 1);
    return p;
}

static bool IsValidCell(const MaskGrid* mask, CellPos p) {
    return !mask || mask->IsValid(p);
}

static CellPos MakeOddInMask(const Maze& m, const MaskGrid* mask, CellPos p) {
    p = MakeOddInBounds(m, p);
    if (IsValidCell(mask, p)) return p;

    const int w = m.Width();
    const int h = m.Height();
    const int maxR = std::max(w, h);
    for (int r = 1; r <= maxR; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                CellPos cand{p.x + dx, p.y + dy};
                if (cand.x < 1 || cand.y < 1 || cand.x > w - 2 || cand.y > h - 2) continue;
                if ((cand.x % 2) == 0 || (cand.y % 2) == 0) continue;
                if (IsValidCell(mask, cand)) return cand;
            }
        }
    }
    return p;
}

struct Edge {
    CellPos a;
    CellPos b;
};

struct DSU {
    std::vector<int> parent;
    std::vector<int> rank;

    explicit DSU(int n) {
        parent.resize(static_cast<size_t>(n));
        rank.assign(static_cast<size_t>(n), 0);
        for (int i = 0; i < n; ++i) parent[static_cast<size_t>(i)] = i;
    }

    int Find(int x) {
        int root = x;
        while (parent[static_cast<size_t>(root)] != root) {
            root = parent[static_cast<size_t>(root)];
        }
        while (parent[static_cast<size_t>(x)] != x) {
            int nxt = parent[static_cast<size_t>(x)];
            parent[static_cast<size_t>(x)] = root;
            x = nxt;
        }
        return root;
    }

    bool Union(int a, int b) {
        a = Find(a);
        b = Find(b);
        if (a == b) return false;
        if (rank[static_cast<size_t>(a)] < rank[static_cast<size_t>(b)]) std::swap(a, b);
        parent[static_cast<size_t>(b)] = a;
        if (rank[static_cast<size_t>(a)] == rank[static_cast<size_t>(b)]) {
            rank[static_cast<size_t>(a)]++;
        }
        return true;
    }
};

void KruskalGenerator::Generate(Maze& maze, const MazeGenConfig& cfg) {
    maze.Resize(cfg.width, cfg.height);
    maze.FillWalls();

    RNG rng(cfg.randomSeed ? RNG().NextU32() : cfg.seed);

    CellPos startOdd = MakeOddInMask(maze, cfg.mask, cfg.start);
    CellPos exitOdd = MakeOddInMask(maze, cfg.mask, cfg.exit);

    const int w = maze.Width();
    const int h = maze.Height();
    const int total = w * h;

    DSU dsu(total);
    std::vector<Edge> edges;

    for (int y = 1; y < h - 1; ++y) {
        for (int x = 1; x < w - 1; ++x) {
            CellPos p{x, y};
            if (!maze.IsOddCell(p)) continue;
            if (!IsValidCell(cfg.mask, p)) continue;
            int pi = ToIndex(p.x, p.y, w);

            auto neigh = maze.OddNeighbors2(p);
            for (auto n : neigh) {
                if (!IsValidCell(cfg.mask, n)) continue;
                int ni = ToIndex(n.x, n.y, w);
                if (ni <= pi) continue;
                edges.push_back({p, n});
            }
        }
    }

    rng.Shuffle(edges.begin(), edges.end());

    for (const auto& e : edges) {
        int ai = ToIndex(e.a.x, e.a.y, w);
        int bi = ToIndex(e.b.x, e.b.y, w);
        if (dsu.Union(ai, bi)) {
            maze.CarvePassage(e.a, e.b);
        }
    }

    maze.SetFree(startOdd, true);
    maze.SetFree(exitOdd, true);
}

} // namespace ml
