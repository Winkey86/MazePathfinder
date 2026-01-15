#include "sim/WorldState.h"
#include <algorithm>

namespace ml {

void WorldState::Resize(int w, int h) {
    m_w = std::max(0, w);
    m_h = std::max(0, h);
    m_food.assign(static_cast<size_t>(m_w * m_h), 0);
    m_foodCount = 0;
}

void WorldState::ResetEnergy(int energy) {
    m_energy = std::max(0, energy);
}

bool WorldState::ConsumeEnergy(int cost) {
    cost = std::max(0, cost);
    if (m_energy < cost) {
        m_energy = 0;
        return false;
    }
    m_energy -= cost;
    return true;
}

void WorldState::AddEnergy(int amount) {
    if (amount <= 0) return;
    m_energy += amount;
}

void WorldState::ClearFood() {
    std::fill(m_food.begin(), m_food.end(), 0);
    m_foodCount = 0;
}

bool WorldState::SetFood(CellPos p, int value) {
    if (value <= 0) return false;
    if (p.x < 0 || p.y < 0 || p.x >= m_w || p.y >= m_h) return false;
    size_t i = static_cast<size_t>(ToIndex(p.x, p.y, m_w));
    bool had = m_food[i] > 0;
    m_food[i] = value;
    if (!had) m_foodCount++;
    return true;
}

bool WorldState::RemoveFood(CellPos p) {
    if (p.x < 0 || p.y < 0 || p.x >= m_w || p.y >= m_h) return false;
    size_t i = static_cast<size_t>(ToIndex(p.x, p.y, m_w));
    if (m_food[i] > 0) {
        m_food[i] = 0;
        m_foodCount = std::max(0, m_foodCount - 1);
        return true;
    }
    return false;
}

bool WorldState::HasFood(CellPos p) const noexcept {
    if (p.x < 0 || p.y < 0 || p.x >= m_w || p.y >= m_h) return false;
    return m_food[static_cast<size_t>(ToIndex(p.x, p.y, m_w))] > 0;
}

int WorldState::FoodValue(CellPos p) const noexcept {
    if (p.x < 0 || p.y < 0 || p.x >= m_w || p.y >= m_h) return 0;
    return m_food[static_cast<size_t>(ToIndex(p.x, p.y, m_w))];
}

int WorldState::TakeFood(CellPos p) {
    if (p.x < 0 || p.y < 0 || p.x >= m_w || p.y >= m_h) return 0;
    size_t i = static_cast<size_t>(ToIndex(p.x, p.y, m_w));
    int v = m_food[i];
    if (v > 0) {
        m_food[i] = 0;
        m_foodCount = std::max(0, m_foodCount - 1);
    }
    return v;
}

std::vector<CellPos> WorldState::FoodPositions() const {
    std::vector<CellPos> out;
    out.reserve(static_cast<size_t>(m_foodCount));
    for (int y = 0; y < m_h; ++y) {
        for (int x = 0; x < m_w; ++x) {
            if (m_food[static_cast<size_t>(ToIndex(x, y, m_w))] > 0) {
                out.push_back({x, y});
            }
        }
    }
    return out;
}

std::vector<FoodCell> WorldState::FoodCells() const {
    std::vector<FoodCell> out;
    out.reserve(static_cast<size_t>(m_foodCount));
    for (int y = 0; y < m_h; ++y) {
        for (int x = 0; x < m_w; ++x) {
            int value = m_food[static_cast<size_t>(ToIndex(x, y, m_w))];
            if (value > 0) {
                out.push_back({{x, y}, value});
            }
        }
    }
    return out;
}

void WorldState::SetFoodCells(const std::vector<FoodCell>& cells) {
    ClearFood();
    for (const auto& cell : cells) {
        if (cell.value <= 0) continue;
        SetFood(cell.pos, cell.value);
    }
}

void WorldState::PlaceFoodRandom(int count,
                                 int foodEnergy,
                                 const Maze& maze,
                                 const MaskGrid* mask,
                                 RNG& rng,
                                 CellPos start,
                                 CellPos exit) {
    ClearFood();
    if (count <= 0 || foodEnergy <= 0) return;

    std::vector<CellPos> candidates;
    for (int y = 1; y < maze.Height() - 1; ++y) {
        for (int x = 1; x < maze.Width() - 1; ++x) {
            CellPos p{x, y};
            if (p == start || p == exit) continue;
            if (mask && mask->Enabled() && !mask->IsValid(p)) continue;
            if (maze.IsWall(p)) continue;
            candidates.push_back(p);
        }
    }
    if (candidates.empty()) return;

    rng.Shuffle(candidates.begin(), candidates.end());
    int placed = 0;
    int limit = std::min(count, static_cast<int>(candidates.size()));
    for (int i = 0; i < limit; ++i) {
        CellPos p = candidates[static_cast<size_t>(i)];
        m_food[static_cast<size_t>(ToIndex(p.x, p.y, m_w))] = foodEnergy;
        placed++;
    }
    m_foodCount = placed;
}

} // namespace ml
