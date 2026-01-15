#include "world/WorldGraph.h"
#include <algorithm>

namespace ml {

WorldGraph::WorldGraph(int w, int h) {
    Resize(w, h);
}

void WorldGraph::Resize(int w, int h) {
    m_w = std::max(0, w);
    m_h = std::max(0, h);
    const size_t count = static_cast<size_t>(m_w * m_h);
    m_cellCost.assign(count, 1);
    m_edgePenalty.assign(count, std::array<int, 4>{0, 0, 0, 0});
    m_portals.clear();
}

bool WorldGraph::InBounds(CellPos p) const noexcept {
    return p.x >= 0 && p.y >= 0 && p.x < m_w && p.y < m_h;
}

size_t WorldGraph::DirIndex(Dir d) noexcept {
    return static_cast<size_t>(d);
}

int WorldGraph::CellCost(CellPos p) const {
    if (!InBounds(p)) return 1;
    return m_cellCost[static_cast<size_t>(ToIndex(p.x, p.y, m_w))];
}

void WorldGraph::SetCellCost(CellPos p, int cost) {
    if (!InBounds(p)) return;
    m_cellCost[static_cast<size_t>(ToIndex(p.x, p.y, m_w))] = std::max(1, cost);
}

int WorldGraph::EdgePenalty(CellPos p, Dir dir) const {
    if (!InBounds(p)) return 0;
    const auto& arr = m_edgePenalty[static_cast<size_t>(ToIndex(p.x, p.y, m_w))];
    return arr[DirIndex(dir)];
}

void WorldGraph::SetEdgePenalty(CellPos p, Dir dir, int penalty) {
    if (!InBounds(p)) return;
    auto& arr = m_edgePenalty[static_cast<size_t>(ToIndex(p.x, p.y, m_w))];
    arr[DirIndex(dir)] = std::max(0, penalty);
}

void WorldGraph::ClearPortals() {
    m_portals.clear();
}

void WorldGraph::AddPortal(CellPos a, CellPos b, int cost) {
    if (!InBounds(a) || !InBounds(b)) return;
    Portal p;
    p.a = a;
    p.b = b;
    p.cost = std::max(1, cost);
    m_portals.push_back(p);
}

} // namespace ml
