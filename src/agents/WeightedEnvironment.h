#pragma once
#include <vector>
#include <cstdint>
#include "agents/Environment.h"
#include "core/Directions.h"

namespace ml {

struct WeightedNeighbor {
    CellPos pos;
    int cost{1};
};

struct CostSense {
    bool known{false};
    int cost{1};
};

class IWeightedEnvironment : public IPartialEnvironment {
public:
    virtual ~IWeightedEnvironment() = default;

    virtual std::vector<WeightedNeighbor> Neighbors(CellPos p) const = 0;
    virtual bool TryMove(CellPos from, Dir dir, CellPos& outPos, int& outCost) const = 0;
    virtual CostSense SenseCellCost(CellPos p) const = 0;
};

class KnownCostMap {
public:
    void Resize(int w, int h);

    int Width() const noexcept { return m_w; }
    int Height() const noexcept { return m_h; }

    bool InBounds(CellPos p) const noexcept;
    bool Get(CellPos p, int& outCost) const noexcept;
    void Set(CellPos p, int cost);
    void Clear();

private:
    int m_w{0};
    int m_h{0};
    std::vector<uint8_t> m_known;
    std::vector<int> m_cost;
};

class WeightedEnvironmentAdapter final : public IWeightedEnvironment {
public:
    enum class RevealPolicy : uint8_t { Full, RevealOnVisit };

    explicit WeightedEnvironmentAdapter(const IPartialEnvironment* base = nullptr);

    void Bind(const IPartialEnvironment* base);
    void SetRevealPolicy(RevealPolicy p) {
        if (m_policy == p) return;
        m_policy = p;
        ResetKnown();
    }
    RevealPolicy GetRevealPolicy() const noexcept { return m_policy; }

    void ResetKnown();
    void Reveal(CellPos p);
    const KnownCostMap& KnownCosts() const noexcept { return m_known; }

    // IPartialEnvironment
    int Width() const override;
    int Height() const override;
    CellPos GetExit() const override;
    Sense4 SenseWalls4(CellPos at) const override;
    int CellCost(CellPos p) const override;
    bool TryMove(CellPos from, Dir dir, CellPos& outPos) const override;

    // IWeightedEnvironment
    std::vector<WeightedNeighbor> Neighbors(CellPos p) const override;
    bool TryMove(CellPos from, Dir dir, CellPos& outPos, int& outCost) const override;
    CostSense SenseCellCost(CellPos p) const override;

private:
    void EnsureKnownSize() const;

    const IPartialEnvironment* m_base{nullptr};
    RevealPolicy m_policy{RevealPolicy::Full};
    mutable KnownCostMap m_known;
    int m_defaultCost{1};
};

} // namespace ml
