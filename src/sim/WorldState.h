#pragma once
#include <vector>
#include <cstdint>
#include "core/Types.h"
#include "core/Maze.h"
#include "core/MaskGrid.h"
#include "core/RNG.h"

namespace ml {

struct FoodCell {
    CellPos pos;
    int value{0};
};

class WorldState {
public:
    void Resize(int w, int h);
    void ResetEnergy(int energy);
    int Energy() const noexcept { return m_energy; }

    bool ConsumeEnergy(int cost);
    void AddEnergy(int amount);

    void ClearFood();
    bool HasFood(CellPos p) const noexcept;
    int FoodValue(CellPos p) const noexcept;
    int TakeFood(CellPos p);
    std::vector<CellPos> FoodPositions() const;
    std::vector<FoodCell> FoodCells() const;
    int FoodCount() const noexcept { return m_foodCount; }
    bool SetFood(CellPos p, int value);
    bool RemoveFood(CellPos p);
    void SetFoodCells(const std::vector<FoodCell>& cells);

    void PlaceFoodRandom(int count,
                         int foodEnergy,
                         const Maze& maze,
                         const MaskGrid* mask,
                         RNG& rng,
                         CellPos start,
                         CellPos exit);

private:
    int m_w{0};
    int m_h{0};
    int m_energy{0};
    int m_foodCount{0};
    std::vector<int> m_food;
};

} // namespace ml
