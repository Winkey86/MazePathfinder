#include "ui/Renderer.h"
#include <algorithm>
#include <cstdint>
#include <cmath>

namespace ml::ui {

Renderer::Renderer() = default;

ml::CellPos Renderer::WorldToCell(sf::Vector2f world, const Simulation& sim) const {
    int x = (int)std::floor(world.x / m_tile);
    int y = (int)std::floor(world.y / m_tile);
    x = std::clamp(x, 0, sim.GetMaze().Width() - 1);
    y = std::clamp(y, 0, sim.GetMaze().Height() - 1);
    return {x,y};
}

void Renderer::Draw(sf::RenderTarget& rt, const Simulation& sim, const sf::View& view, bool partialShading) const {
    (void)view;

    const auto& maze = sim.GetMaze();
    const int w = maze.Width();
    const int h = maze.Height();
    const bool maskEnabled = sim.IsMaskEnabled();

    const ml::IAgent* agent = sim.ActiveAgent();
    const auto& visited = agent ? agent->VisitedMask() : std::vector<uint8_t>();
    const auto& frontier = agent ? agent->FrontierMask() : std::vector<uint8_t>();

    // Use vertex array for tiles (fast)
    sf::VertexArray va(sf::PrimitiveType::Triangles);

    auto tileColor = [&](int x, int y) -> sf::Color {
        ml::CellPos p{x,y};
        if (maskEnabled && !sim.IsCellValid(p)) {
            return sf::Color(10, 10, 10);
        }
        bool wall = maze.IsWall(p);
        sf::Color c = wall ? sf::Color(40,40,40) : sf::Color(95,95,95);

        int idx = ml::ToIndex(x,y,w);
        if (!wall && agent) {
            if (!frontier.empty() && frontier[(size_t)idx]) c = sf::Color(120,120,255);
            if (!visited.empty() && visited[(size_t)idx]) c = sf::Color(180,180,180);
        }

        if (partialShading && !wall) {
            // unknown shading: if not visited and not frontier -> darker
            if (agent && !visited.empty() && !visited[(size_t)idx] && (!frontier.empty() && !frontier[(size_t)idx])) {
                c.r = static_cast<std::uint8_t>(static_cast<float>(c.r) * 0.55f);
                c.g = static_cast<std::uint8_t>(static_cast<float>(c.g) * 0.55f);
                c.b = static_cast<std::uint8_t>(static_cast<float>(c.b) * 0.55f);
            }
        }
        return c;
    };

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            ml::CellPos p{x, y};
            if (maskEnabled && !sim.IsCellValid(p)) continue;

            float x0 = x * m_tile;
            float y0 = y * m_tile;
            float x1 = x0 + m_tile;
            float y1 = y0 + m_tile;

            sf::Color c = tileColor(x,y);

            // two triangles
            va.append(sf::Vertex({x0,y0}, c));
            va.append(sf::Vertex({x1,y0}, c));
            va.append(sf::Vertex({x1,y1}, c));

            va.append(sf::Vertex({x0,y0}, c));
            va.append(sf::Vertex({x1,y1}, c));
            va.append(sf::Vertex({x0,y1}, c));
        }
    }
    rt.draw(va);

    // Shortest path overlay (shown after success)
    if (sim.ShouldDrawShortestPath()) {
        const auto& mask = sim.ShortestPathMask();
        if (!mask.empty()) {
            sf::VertexArray pathVa(sf::PrimitiveType::Triangles);
            sf::Color pc = sf::Color::Red;
            pc.a = 170;

            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x) {
                    int idx = ml::ToIndex(x, y, w);
                    if (!mask[(size_t)idx]) continue;
                    if (maskEnabled && !sim.IsCellValid({x, y})) continue;
                    if (maze.IsWall({x,y})) continue;

                    float x0 = x * m_tile;
                    float y0 = y * m_tile;
                    float x1 = x0 + m_tile;
                    float y1 = y0 + m_tile;

                    pathVa.append(sf::Vertex({x0,y0}, pc));
                    pathVa.append(sf::Vertex({x1,y0}, pc));
                    pathVa.append(sf::Vertex({x1,y1}, pc));

                    pathVa.append(sf::Vertex({x0,y0}, pc));
                    pathVa.append(sf::Vertex({x1,y1}, pc));
                    pathVa.append(sf::Vertex({x0,y1}, pc));
                }
            }
            rt.draw(pathVa);
        }
    }

    // Food overlay (energy mode)
    if (sim.IsEnergyMode()) {
        const auto& world = sim.GetWorldState();
        sf::RectangleShape food({m_tile * 0.5f, m_tile * 0.5f});
        food.setFillColor(sf::Color(220, 200, 80, 220));
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                ml::CellPos p{x, y};
                if (maskEnabled && !sim.IsCellValid(p)) continue;
                if (!world.HasFood(p)) continue;
                float x0 = x * m_tile + m_tile * 0.25f;
                float y0 = y * m_tile + m_tile * 0.25f;
                food.setPosition({x0, y0});
                rt.draw(food);
            }
        }
    }

    // grid overlay
    sf::VertexArray lines(sf::PrimitiveType::Lines);
    const sf::Color gridC(255,255,255,28);
    auto addLine = [&](float x0, float y0, float x1, float y1) {
        lines.append(sf::Vertex({x0, y0}, gridC));
        lines.append(sf::Vertex({x1, y1}, gridC));
    };
    if (!maskEnabled) {
        // vertical
        for (int x = 0; x <= w; ++x) {
            float X = x * m_tile;
            addLine(X, 0.f, X, h * m_tile);
        }
        for (int y = 0; y <= h; ++y) {
            float Y = y * m_tile;
            addLine(0.f, Y, w * m_tile, Y);
        }
    } else {
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                if (!sim.IsCellValid({x, y})) continue;
                float x0 = x * m_tile;
                float y0 = y * m_tile;
                float x1 = x0 + m_tile;
                float y1 = y0 + m_tile;
                addLine(x0, y0, x1, y0);
                addLine(x1, y0, x1, y1);
                addLine(x1, y1, x0, y1);
                addLine(x0, y1, x0, y0);
            }
        }
    }
    rt.draw(lines);

    // draw start/exit
    sf::RectangleShape mark({m_tile, m_tile});
    mark.setFillColor(sf::Color(80,200,120,200));
    ml::CellPos start = sim.GetStart();
    if (!maskEnabled || sim.IsCellValid(start)) {
        mark.setPosition({start.x * m_tile, start.y * m_tile});
        rt.draw(mark);
    }

    sf::RectangleShape exit({m_tile, m_tile});
    exit.setFillColor(sf::Color(220,120,120,220));
    ml::CellPos goal = sim.GetExit();
    if (!maskEnabled || sim.IsCellValid(goal)) {
        exit.setPosition({goal.x * m_tile, goal.y * m_tile});
        rt.draw(exit);
    }

    // draw agent
    if (agent) {
        sf::CircleShape dot(m_tile * 0.35f);
        dot.setFillColor(sf::Color::Cyan);
        dot.setPosition({agent->Position().x * m_tile + m_tile*0.15f, agent->Position().y * m_tile + m_tile*0.15f});
        rt.draw(dot);
    }
}

} // namespace ml::ui
