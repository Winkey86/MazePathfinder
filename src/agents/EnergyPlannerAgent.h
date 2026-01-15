#pragma once
#include "agents/AgentBase.h"
#include "agents/WeightedEnvironment.h"
#include "sim/WorldState.h"
#include <deque>
#include <cstdint>

namespace ml {

class EnergyPlannerAgent final : public AgentBase {
public:
    enum class Mode : uint8_t { BFS, AStar };

    EnergyPlannerAgent(const IPartialEnvironment* env,
                       const WorldState* world,
                       int energyStart,
                       Mode mode);

    std::string Name() const override;

    void Reset(CellPos start, CellPos exit) override;
    void Start() override;
    void Tick() override;

private:
    struct FoodItem {
        CellPos pos;
        int value{0};
    };

    bool PlanOnce();
    std::vector<int> ComputeBfsDistances(CellPos src) const;
    void BuildFoodIndex(const std::vector<int>& distFromStart);
    bool SearchPlan(const std::vector<int>& distExit,
                    uint32_t startMask,
                    int startEnergy,
                    int maxEnergy,
                    std::deque<CellPos>& outPlan);

    WeightedEnvironmentAdapter m_env;
    const WorldState* m_world{nullptr};
    Mode m_mode{Mode::AStar};
    int m_energyStart{1};

    std::vector<FoodItem> m_foods;
    std::vector<int> m_foodIndex;
    std::deque<CellPos> m_plan;
    bool m_planned{false};
};

} // namespace ml
