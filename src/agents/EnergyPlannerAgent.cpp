#include "agents/EnergyPlannerAgent.h"
#include <algorithm>
#include <queue>
#include <unordered_map>
#include <limits>
#include <cmath>

namespace ml {

namespace {

constexpr int kMaxTrackedFoods = 24;
constexpr int kInf = std::numeric_limits<int>::max() / 4;

struct StateKey {
    int cell{0};
    int energy{0};
    uint32_t mask{0};

    bool operator==(const StateKey& o) const noexcept {
        return cell == o.cell && energy == o.energy && mask == o.mask;
    }
};

struct StateKeyHash {
    size_t operator()(const StateKey& k) const noexcept {
        size_t h = std::hash<int>{}(k.cell);
        h ^= (std::hash<int>{}(k.energy) + 0x9e3779b9 + (h << 6) + (h >> 2));
        h ^= (std::hash<uint32_t>{}(k.mask) + 0x9e3779b9 + (h << 6) + (h >> 2));
        return h;
    }
};

struct DomKey {
    int cell{0};
    uint32_t mask{0};

    bool operator==(const DomKey& o) const noexcept {
        return cell == o.cell && mask == o.mask;
    }
};

struct DomKeyHash {
    size_t operator()(const DomKey& k) const noexcept {
        size_t h = std::hash<int>{}(k.cell);
        h ^= (std::hash<uint32_t>{}(k.mask) + 0x9e3779b9 + (h << 6) + (h >> 2));
        return h;
    }
};

static bool InBounds(CellPos p, int w, int h) {
    return p.x >= 0 && p.y >= 0 && p.x < w && p.y < h;
}

static CellPos FromIndex(int idx, int w) {
    return {idx % w, idx / w};
}

class DominanceTable {
public:
    bool IsDominatedAndUpdate(const DomKey& key, int g, int energy) {
        auto& vec = m_table[key];
        for (const auto& it : vec) {
            if (it.first <= g && it.second >= energy) {
                return true;
            }
        }
        vec.erase(std::remove_if(vec.begin(), vec.end(),
                                 [&](const auto& it) { return it.first >= g && it.second <= energy; }),
                  vec.end());
        vec.emplace_back(g, energy);
        return false;
    }

private:
    std::unordered_map<DomKey, std::vector<std::pair<int, int>>, DomKeyHash> m_table;
};

} // namespace

EnergyPlannerAgent::EnergyPlannerAgent(const IPartialEnvironment* env,
                                       const WorldState* world,
                                       int energyStart,
                                       Mode mode)
    : m_env(env)
    , m_world(world)
    , m_mode(mode)
    , m_energyStart(std::max(1, energyStart)) {
    m_env.SetRevealPolicy(WeightedEnvironmentAdapter::RevealPolicy::Full);
}

std::string EnergyPlannerAgent::Name() const {
    return (m_mode == Mode::AStar) ? "Energy A*" : "Energy BFS";
}

void EnergyPlannerAgent::Reset(CellPos start, CellPos exit) {
    AgentBase::Reset(start, exit);
    m_env.ResetKnown();
    m_plan.clear();
    m_planned = false;
}

void EnergyPlannerAgent::Start() {
    AgentBase::Start();
    m_plan.clear();
    m_planned = false;
}

std::vector<int> EnergyPlannerAgent::ComputeBfsDistances(CellPos src) const {
    const int w = m_env.Width();
    const int h = m_env.Height();
    std::vector<int> dist(static_cast<size_t>(w * h), kInf);
    if (w <= 0 || h <= 0) return dist;
    if (!InBounds(src, w, h)) return dist;

    std::queue<CellPos> q;
    dist[static_cast<size_t>(ToIndex(src.x, src.y, w))] = 0;
    q.push(src);

    while (!q.empty()) {
        CellPos cur = q.front();
        q.pop();
        int curIdx = ToIndex(cur.x, cur.y, w);
        int curDist = dist[static_cast<size_t>(curIdx)];

        Sense4 s = m_env.SenseWalls4(cur);
        const Dir dirs[4] = {Dir::N, Dir::E, Dir::S, Dir::W};
        const bool blocked[4] = {s.n, s.e, s.s, s.w};
        for (int i = 0; i < 4; ++i) {
            if (blocked[i]) continue;
            const auto d = Delta(dirs[i]);
            CellPos nxt{cur.x + d.dx, cur.y + d.dy};
            if (!InBounds(nxt, w, h)) continue;
            int ni = ToIndex(nxt.x, nxt.y, w);
            if (dist[static_cast<size_t>(ni)] > curDist + 1) {
                dist[static_cast<size_t>(ni)] = curDist + 1;
                q.push(nxt);
            }
        }
    }
    return dist;
}

void EnergyPlannerAgent::BuildFoodIndex(const std::vector<int>& distFromStart) {
    m_foods.clear();
    const int w = m_env.Width();
    const int h = m_env.Height();
    m_foodIndex.assign(static_cast<size_t>(w * h), -1);
    if (!m_world || w <= 0 || h <= 0) return;

    auto foods = m_world->FoodPositions();
    if (foods.empty()) return;

    struct Candidate {
        CellPos pos;
        int value{0};
        int dist{kInf};
    };
    std::vector<Candidate> candidates;
    candidates.reserve(foods.size());
    for (auto p : foods) {
        int idx = ToIndex(p.x, p.y, w);
        int d = (idx >= 0 && idx < w * h) ? distFromStart[static_cast<size_t>(idx)] : kInf;
        if (d >= kInf) continue;
        candidates.push_back({p, m_world->FoodValue(p), d});
    }
    if (candidates.empty()) return;

    if (candidates.size() > kMaxTrackedFoods) {
        std::sort(candidates.begin(), candidates.end(),
                  [](const Candidate& a, const Candidate& b) {
                      if (a.dist != b.dist) return a.dist < b.dist;
                      if (a.pos.y != b.pos.y) return a.pos.y < b.pos.y;
                      return a.pos.x < b.pos.x;
                  });
        candidates.resize(kMaxTrackedFoods);
    }

    for (const auto& c : candidates) {
        int idx = ToIndex(c.pos.x, c.pos.y, w);
        if (idx < 0 || idx >= w * h) continue;
        if (m_foodIndex[static_cast<size_t>(idx)] != -1) continue;
        int foodIdx = static_cast<int>(m_foods.size());
        m_foods.push_back({c.pos, c.value});
        m_foodIndex[static_cast<size_t>(idx)] = foodIdx;
    }
}

bool EnergyPlannerAgent::SearchPlan(const std::vector<int>& distExit,
                                    uint32_t startMask,
                                    int startEnergy,
                                    int maxEnergy,
                                    std::deque<CellPos>& outPlan) {
    const int w = m_env.Width();
    const int h = m_env.Height();
    if (w <= 0 || h <= 0) return false;

    int startCell = ToIndex(m_pos.x, m_pos.y, w);
    int exitCell = ToIndex(m_exit.x, m_exit.y, w);
    if (startCell < 0 || startCell >= w * h) return false;
    if (exitCell < 0 || exitCell >= w * h) return false;
    if (distExit[static_cast<size_t>(startCell)] >= kInf) return false;

    StateKey start{startCell, startEnergy, startMask};
    StateKey sentinel{-1, 0, 0};

    DominanceTable dom;
    if (dom.IsDominatedAndUpdate({start.cell, start.mask}, 0, start.energy)) return false;

    std::unordered_map<StateKey, int, StateKeyHash> bestG;
    std::unordered_map<StateKey, StateKey, StateKeyHash> parent;
    bestG[start] = 0;
    parent[start] = sentinel;

    auto buildPlan = [&](const StateKey& goal) {
        std::vector<CellPos> rev;
        StateKey cur = goal;
        while (cur.cell >= 0) {
            rev.push_back(FromIndex(cur.cell, w));
            auto it = parent.find(cur);
            if (it == parent.end()) break;
            cur = it->second;
        }
        if (rev.empty()) return false;
        std::reverse(rev.begin(), rev.end());
        outPlan.clear();
        for (size_t i = 1; i < rev.size(); ++i) {
            outPlan.push_back(rev[i]);
        }
        return true;
    };

    if (m_mode == Mode::BFS) {
        std::queue<StateKey> q;
        q.push(start);

        while (!q.empty()) {
            StateKey cur = q.front();
            q.pop();
            auto itG = bestG.find(cur);
            if (itG == bestG.end()) continue;
            int g = itG->second;
            m_metrics.expanded_nodes++;

            if (cur.cell == exitCell) {
                return buildPlan(cur);
            }

            CellPos curPos = FromIndex(cur.cell, w);
            Sense4 s = m_env.SenseWalls4(curPos);
            const Dir dirs[4] = {Dir::N, Dir::E, Dir::S, Dir::W};
            const bool blocked[4] = {s.n, s.e, s.s, s.w};
            for (int i = 0; i < 4; ++i) {
                if (blocked[i]) continue;
                const auto d = Delta(dirs[i]);
                CellPos nxt{curPos.x + d.dx, curPos.y + d.dy};
                if (!InBounds(nxt, w, h)) continue;
                int nextCell = ToIndex(nxt.x, nxt.y, w);
                if (distExit[static_cast<size_t>(nextCell)] >= kInf) continue;

                int stepCost = std::max(1, m_env.CellCost(nxt));
                if (cur.energy < stepCost) continue;

                int newEnergy = cur.energy - stepCost;
                uint32_t newMask = cur.mask;
                int fi = m_foodIndex.empty() ? -1 : m_foodIndex[static_cast<size_t>(nextCell)];
                if (fi >= 0 && (newMask & (1u << fi)) == 0u) {
                    newEnergy = std::min(maxEnergy, newEnergy + m_foods[static_cast<size_t>(fi)].value);
                    newMask |= (1u << fi);
                }

                int newG = g + 1;
                if (dom.IsDominatedAndUpdate({nextCell, newMask}, newG, newEnergy)) continue;

                StateKey next{nextCell, newEnergy, newMask};
                auto it = bestG.find(next);
                if (it != bestG.end() && it->second <= newG) continue;
                bestG[next] = newG;
                parent[next] = cur;
                q.push(next);
            }
        }
        return false;
    }

    struct Node {
        int f{0};
        int g{0};
        StateKey key{};
    };
    struct NodeCmp {
        bool operator()(const Node& a, const Node& b) const noexcept {
            if (a.f == b.f) return a.g > b.g;
            return a.f > b.f;
        }
    };

    std::priority_queue<Node, std::vector<Node>, NodeCmp> open;
    open.push({distExit[static_cast<size_t>(startCell)], 0, start});

    while (!open.empty()) {
        Node curN = open.top();
        open.pop();
        auto itG = bestG.find(curN.key);
        if (itG == bestG.end() || itG->second != curN.g) continue;
        m_metrics.expanded_nodes++;

        if (curN.key.cell == exitCell) {
            return buildPlan(curN.key);
        }

        CellPos curPos = FromIndex(curN.key.cell, w);
        Sense4 s = m_env.SenseWalls4(curPos);
        const Dir dirs[4] = {Dir::N, Dir::E, Dir::S, Dir::W};
        const bool blocked[4] = {s.n, s.e, s.s, s.w};
        for (int i = 0; i < 4; ++i) {
            if (blocked[i]) continue;
            const auto d = Delta(dirs[i]);
            CellPos nxt{curPos.x + d.dx, curPos.y + d.dy};
            if (!InBounds(nxt, w, h)) continue;
            int nextCell = ToIndex(nxt.x, nxt.y, w);
            if (distExit[static_cast<size_t>(nextCell)] >= kInf) continue;

            int stepCost = std::max(1, m_env.CellCost(nxt));
            if (curN.key.energy < stepCost) continue;

            int newEnergy = curN.key.energy - stepCost;
            uint32_t newMask = curN.key.mask;
            int fi = m_foodIndex.empty() ? -1 : m_foodIndex[static_cast<size_t>(nextCell)];
            if (fi >= 0 && (newMask & (1u << fi)) == 0u) {
                newEnergy = std::min(maxEnergy, newEnergy + m_foods[static_cast<size_t>(fi)].value);
                newMask |= (1u << fi);
            }

            int newG = curN.g + stepCost;
            if (dom.IsDominatedAndUpdate({nextCell, newMask}, newG, newEnergy)) continue;

            StateKey next{nextCell, newEnergy, newMask};
            auto it = bestG.find(next);
            if (it != bestG.end() && it->second <= newG) continue;
            bestG[next] = newG;
            parent[next] = curN.key;
            int f = newG + distExit[static_cast<size_t>(nextCell)];
            open.push({f, newG, next});
        }
    }
    return false;
}

bool EnergyPlannerAgent::PlanOnce() {
    if (!m_world) return false;

    auto distExit = ComputeBfsDistances(m_exit);
    if (distExit.empty()) return false;

    auto distStart = ComputeBfsDistances(m_pos);
    BuildFoodIndex(distStart);

    int maxEnergy = m_energyStart;
    for (const auto& f : m_foods) {
        maxEnergy += std::max(0, f.value);
    }
    maxEnergy = std::max(1, maxEnergy);

    int startEnergy = std::min(std::max(0, m_world->Energy()), maxEnergy);
    uint32_t startMask = 0;
    if (!m_foodIndex.empty()) {
        int startCell = ToIndex(m_pos.x, m_pos.y, m_env.Width());
        if (startCell >= 0 && startCell < m_env.Width() * m_env.Height()) {
            int fi = m_foodIndex[static_cast<size_t>(startCell)];
            if (fi >= 0) {
                startEnergy = std::min(maxEnergy, startEnergy + m_foods[static_cast<size_t>(fi)].value);
                startMask |= (1u << fi);
            }
        }
    }

    std::deque<CellPos> plan;
    if (!SearchPlan(distExit, startMask, startEnergy, maxEnergy, plan)) return false;

    m_plan = std::move(plan);
    ClearFrontier();
    if (!m_plan.empty()) SetFrontier(m_plan.front());
    MarkPlanStart();
    return true;
}

void EnergyPlannerAgent::Tick() {
    if (!IsRunning()) return;
    if (!m_world) { RequestStopFail(); return; }

    if (m_pos == m_exit) {
        m_metrics.status = AgentStatus::Success;
        m_metrics.path_length = m_metrics.steps;
        return;
    }

    if (!m_planned) {
        if (!PlanOnce()) {
            m_metrics.status = AgentStatus::Fail;
            return;
        }
        m_planned = true;
    }

    if (m_plan.empty()) {
        m_metrics.status = AgentStatus::Fail;
        return;
    }

    CellPos next = m_plan.front();
    if (std::abs(next.x - m_pos.x) + std::abs(next.y - m_pos.y) != 1) {
        m_plan.clear();
        m_planned = false;
        AddReplan();
        return;
    }

    Dir dir = Dir::N;
    if (next.x > m_pos.x) dir = Dir::E;
    else if (next.x < m_pos.x) dir = Dir::W;
    else if (next.y > m_pos.y) dir = Dir::S;

    CellPos newPos{};
    int stepCost = 1;
    if (m_env.TryMove(m_pos, dir, newPos, stepCost)) {
        m_plan.pop_front();
        MoveTo(newPos);
    } else {
        m_plan.clear();
        m_planned = false;
        AddReplan();
    }

    if (m_pos == m_exit) {
        m_metrics.status = AgentStatus::Success;
        m_metrics.path_length = m_metrics.steps;
    }
}

} // namespace ml
