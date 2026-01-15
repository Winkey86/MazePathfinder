#include "agents/WeightedEnvironment.h"
#include <algorithm>

namespace ml {

void KnownCostMap::Resize(int w, int h) {
    m_w = std::max(0, w);
    m_h = std::max(0, h);
    const size_t count = static_cast<size_t>(m_w * m_h);
    m_known.assign(count, 0u);
    m_cost.assign(count, 1);
}

bool KnownCostMap::InBounds(CellPos p) const noexcept {
    return p.x >= 0 && p.y >= 0 && p.x < m_w && p.y < m_h;
}

bool KnownCostMap::Get(CellPos p, int& outCost) const noexcept {
    if (!InBounds(p)) {
        outCost = 1;
        return false;
    }
    const size_t i = static_cast<size_t>(ToIndex(p.x, p.y, m_w));
    outCost = m_cost[i];
    return m_known[i] != 0u;
}

void KnownCostMap::Set(CellPos p, int cost) {
    if (!InBounds(p)) return;
    const size_t i = static_cast<size_t>(ToIndex(p.x, p.y, m_w));
    m_known[i] = 1u;
    m_cost[i] = std::max(1, cost);
}

void KnownCostMap::Clear() {
    std::fill(m_known.begin(), m_known.end(), 0u);
    std::fill(m_cost.begin(), m_cost.end(), 1);
}

WeightedEnvironmentAdapter::WeightedEnvironmentAdapter(const IPartialEnvironment* base)
    : m_base(base) {
    ResetKnown();
}

void WeightedEnvironmentAdapter::Bind(const IPartialEnvironment* base) {
    m_base = base;
    ResetKnown();
}

void WeightedEnvironmentAdapter::ResetKnown() {
    if (!m_base) {
        m_known.Resize(0, 0);
        return;
    }
    m_known.Resize(m_base->Width(), m_base->Height());
}

void WeightedEnvironmentAdapter::Reveal(CellPos p) {
    if (!m_base) return;
    EnsureKnownSize();
    m_known.Set(p, m_base->CellCost(p));
}

int WeightedEnvironmentAdapter::Width() const {
    return m_base ? m_base->Width() : 0;
}

int WeightedEnvironmentAdapter::Height() const {
    return m_base ? m_base->Height() : 0;
}

CellPos WeightedEnvironmentAdapter::GetExit() const {
    return m_base ? m_base->GetExit() : CellPos{};
}

Sense4 WeightedEnvironmentAdapter::SenseWalls4(CellPos at) const {
    return m_base ? m_base->SenseWalls4(at) : Sense4{};
}

int WeightedEnvironmentAdapter::CellCost(CellPos p) const {
    return m_base ? m_base->CellCost(p) : m_defaultCost;
}

bool WeightedEnvironmentAdapter::TryMove(CellPos from, Dir dir, CellPos& outPos) const {
    return m_base ? m_base->TryMove(from, dir, outPos) : false;
}

std::vector<WeightedNeighbor> WeightedEnvironmentAdapter::Neighbors(CellPos p) const {
    std::vector<WeightedNeighbor> out;
    if (!m_base) return out;

    Sense4 s = m_base->SenseWalls4(p);
    struct Step { Dir dir; bool blocked; };
    const Step steps[4] = {
        {Dir::N, s.n},
        {Dir::E, s.e},
        {Dir::S, s.s},
        {Dir::W, s.w},
    };

    out.reserve(4);
    for (const auto& st : steps) {
        if (st.blocked) continue;
        const auto d = Delta(st.dir);
        CellPos nxt{p.x + d.dx, p.y + d.dy};
        CostSense cs = SenseCellCost(nxt);
        out.push_back({nxt, cs.known ? cs.cost : m_defaultCost});
    }
    return out;
}

bool WeightedEnvironmentAdapter::TryMove(CellPos from, Dir dir, CellPos& outPos, int& outCost) const {
    if (!m_base) return false;
    if (!m_base->TryMove(from, dir, outPos)) return false;
    outCost = m_base->CellCost(outPos);
    if (m_policy == RevealPolicy::RevealOnVisit) {
        EnsureKnownSize();
        m_known.Set(outPos, outCost);
    }
    return true;
}

CostSense WeightedEnvironmentAdapter::SenseCellCost(CellPos p) const {
    if (!m_base) return {false, m_defaultCost};
    if (m_policy == RevealPolicy::Full) {
        return {true, m_base->CellCost(p)};
    }
    EnsureKnownSize();
    int cost = m_defaultCost;
    bool known = m_known.Get(p, cost);
    return {known, known ? cost : m_defaultCost};
}

void WeightedEnvironmentAdapter::EnsureKnownSize() const {
    if (!m_base) return;
    if (m_known.Width() != m_base->Width() || m_known.Height() != m_base->Height()) {
        m_known.Resize(m_base->Width(), m_base->Height());
    }
}

} // namespace ml
