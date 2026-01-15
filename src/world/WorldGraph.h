#pragma once
#include <array>
#include <vector>
#include "core/Types.h"
#include "core/Directions.h"

namespace ml {

class WorldGraph {
public:
    struct Portal {
        CellPos a;
        CellPos b;
        int cost{1};
    };

    WorldGraph() = default;
    WorldGraph(int w, int h);

    void Resize(int w, int h);
    int Width() const noexcept { return m_w; }
    int Height() const noexcept { return m_h; }
    bool InBounds(CellPos p) const noexcept;

    int CellCost(CellPos p) const;
    void SetCellCost(CellPos p, int cost);

    int EdgePenalty(CellPos p, Dir dir) const;
    void SetEdgePenalty(CellPos p, Dir dir, int penalty);

    void ClearPortals();
    void AddPortal(CellPos a, CellPos b, int cost = 1);
    const std::vector<Portal>& Portals() const noexcept { return m_portals; }

private:
    static size_t DirIndex(Dir d) noexcept;

    int m_w{0};
    int m_h{0};
    std::vector<int> m_cellCost;
    std::vector<std::array<int, 4>> m_edgePenalty;
    std::vector<Portal> m_portals;
};

} // namespace ml
