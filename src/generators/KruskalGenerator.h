#pragma once
#include "generators/IMazeGenerator.h"

namespace ml {

class KruskalGenerator final : public IMazeGenerator {
public:
    std::string Name() const override { return "Randomized Kruskal"; }
    void Generate(Maze& maze, const MazeGenConfig& cfg) override;
};

} // namespace ml
