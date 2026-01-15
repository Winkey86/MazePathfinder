#include "ui/App.h"

#include <algorithm>
#include <memory>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <cctype>
#include <iomanip>
#include <limits>

namespace ml::ui {

static sf::Vector2f ToF(sf::Vector2i p) { return sf::Vector2f((float)p.x, (float)p.y); }

static std::string TrimCopy(const std::string& s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) start++;
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) end--;
    return s.substr(start, end - start);
}

static std::string ToLowerCopy(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

static bool ParseBool(const std::string& s, bool& out) {
    std::string v = ToLowerCopy(TrimCopy(s));
    if (v == "1" || v == "true" || v == "yes" || v == "on") { out = true; return true; }
    if (v == "0" || v == "false" || v == "no" || v == "off") { out = false; return true; }
    return false;
}

static std::string GeneratorNameFromIndex(int idx) {
    switch (idx) {
    case 0: return "DFS";
    case 1: return "Prim";
    case 2: return "Cellular";
    case 3: return "Kruskal";
    default: return "DFS";
    }
}

static int GeneratorIndexFromName(const std::string& name) {
    std::string v = ToLowerCopy(TrimCopy(name));
    if (v == "dfs") return 0;
    if (v == "prim") return 1;
    if (v == "cellular" || v == "cellularautomata") return 2;
    if (v == "kruskal") return 3;
    return 0;
}

static std::string VisibilityNameFromMode(VisibilityMode m) {
    return (m == VisibilityMode::Full) ? "Full" : "Partial";
}

static bool VisibilityFromName(const std::string& name, VisibilityMode& out) {
    std::string v = ToLowerCopy(TrimCopy(name));
    if (v == "full") { out = VisibilityMode::Full; return true; }
    if (v == "partial") { out = VisibilityMode::Partial; return true; }
    return false;
}

static std::string AgentNameFromIndex(int idx) {
    switch (idx) {
    case 0: return "BFS";
    case 1: return "A*";
    case 2: return "Right-hand";
    case 3: return "Frontier";
    case 4: return "Manual";
    case 5: return "Energy BFS";
    case 6: return "Energy A*";
    default: return "BFS";
    }
}

static std::string NormalizeAgentKey(const std::string& name) {
    std::string v = ToLowerCopy(TrimCopy(name));
    std::string out;
    out.reserve(v.size());
    for (char c : v) {
        if (std::isalnum(static_cast<unsigned char>(c))) out.push_back(c);
    }
    return out;
}

static int AgentIndexFromName(const std::string& name) {
    std::string v = NormalizeAgentKey(name);
    if (v == "bfs") return 0;
    if (v == "astar" || v == "a") return 1;
    if (v == "righthand") return 2;
    if (v == "frontier") return 3;
    if (v == "manual") return 4;
    if (v == "energybfs") return 5;
    if (v == "energyastar" || v == "energya") return 6;
    return 0;
}

static std::vector<std::string> ParseCsvLine(const std::string& line) {
    std::vector<std::string> fields;
    std::string cur;
    bool inQuotes = false;

    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (inQuotes) {
            if (c == '"') {
                if (i + 1 < line.size() && line[i + 1] == '"') {
                    cur.push_back('"');
                    ++i;
                } else {
                    inQuotes = false;
                }
            } else {
                cur.push_back(c);
            }
        } else {
            if (c == '"') {
                inQuotes = true;
            } else if (c == ',') {
                fields.push_back(cur);
                cur.clear();
            } else if (c != '\r') {
                cur.push_back(c);
            }
        }
    }
    fields.push_back(cur);
    return fields;
}

static bool TryParseDouble(const std::string& s, double& out) {
    std::istringstream iss(TrimCopy(s));
    double v = 0.0;
    if (!(iss >> v)) return false;
    out = v;
    return true;
}

static bool TryParseInt64(const std::string& s, long long& out) {
    std::istringstream iss(TrimCopy(s));
    long long v = 0;
    if (!(iss >> v)) return false;
    out = v;
    return true;
}

static bool IsMissingValue(const std::string& s) {
    std::string v = ToLowerCopy(TrimCopy(s));
    if (v.empty()) return true;
    if (v == "nan") return true;
    return false;
}

static std::string FormatPercent(const std::string& s, int precision) {
    if (IsMissingValue(s)) return "-";
    double v = 0.0;
    if (!TryParseDouble(s, v)) return "-";
    std::ostringstream oss;
    oss.setf(std::ios::fixed);
    oss << std::setprecision(precision) << (v * 100.0) << "%";
    return oss.str();
}

static std::string FormatMaybeInt(const std::string& s, bool negOneAsMissing) {
    if (IsMissingValue(s)) return "-";
    long long v = 0;
    if (!TryParseInt64(s, v)) {
        double dv = 0.0;
        if (!TryParseDouble(s, dv)) return "-";
        v = static_cast<long long>(std::llround(dv));
    }
    if (negOneAsMissing && v == -1) return "-";
    return std::to_string(v);
}

static std::string FormatMaybeFloat(const std::string& s, int precision, bool negOneAsMissing) {
    if (IsMissingValue(s)) return "-";
    double v = 0.0;
    if (!TryParseDouble(s, v)) return "-";
    if (negOneAsMissing && v == -1.0) return "-";
    std::ostringstream oss;
    oss.setf(std::ios::fixed);
    oss << std::setprecision(precision) << v;
    return oss.str();
}

static std::string RunIdStampOnly(const std::string& id) {
    if (id.empty()) return {};
    size_t cut = id.find('_');
    std::string part = (cut != std::string::npos) ? id.substr(0, cut) : id;
    if (part.size() > 15 && part.find('T') != std::string::npos) {
        part = part.substr(0, 15);
    }
    return part;
}

App::App() {
    // Main window
    auto desktop = sf::VideoMode::getDesktopMode();
    m_window.create(desktop, "MazeLab", sf::Style::Default);
    m_window.setVerticalSyncEnabled(true);

    m_view = m_window.getDefaultView();
    m_view.setCenter({0.f, 0.f});

    m_fonts.LoadDefault();
    m_renderer.SetTileSize(12.f);

    // Attach leaderboard
    m_sim.AttachLeaderboard(std::make_shared<ml::Leaderboard>("leaderboard.csv"));

    // Defaults
    m_wStep.label = "W"; m_wStep.min = 10; m_wStep.max = 200; m_wStep.value = m_sim.GetConfig().width;
    m_hStep.label = "H"; m_hStep.min = 10; m_hStep.max = 200; m_hStep.value = m_sim.GetConfig().height;
    m_seedStep.label = "Seed"; m_seedStep.min = 0; m_seedStep.max = 999999; m_seedStep.value = (int)m_sim.GetConfig().seed;
    m_randomSeed.label = "Random seed"; m_randomSeed.value = m_sim.GetConfig().randomSeed;
    m_weightedMode.label = "Weighted mode"; m_weightedMode.value = m_sim.GetConfig().weightedMode;
    m_circularMode.label = "Circular maze"; m_circularMode.value = m_sim.GetConfig().circularMode;
    m_energyMode.label = "Energy/Food mode"; m_energyMode.value = m_sim.GetConfig().energyMode;
    m_radiusStep.label = "Radius"; m_radiusStep.min = 3; m_radiusStep.max = 200;
    m_radiusStep.value = std::max(3, m_sim.GetConfig().radius);
    m_energyStartStep.label = "Energy start"; m_energyStartStep.min = 1; m_energyStartStep.max = 10000;
    m_energyStartStep.value = std::max(1, m_sim.GetConfig().energyStart);
    m_foodCountStep.label = "Food count"; m_foodCountStep.min = 0; m_foodCountStep.max = 200;
    m_foodCountStep.value = std::max(0, m_sim.GetConfig().foodCount);
    m_foodEnergyStep.label = "Food energy"; m_foodEnergyStep.min = 1; m_foodEnergyStep.max = 1000;
    m_foodEnergyStep.value = std::max(1, m_sim.GetConfig().foodEnergy);
    m_foodEditMode.label = "Food edit mode";
    m_foodEditMode.value = false;

    m_genSel.label = "Generator";
    RefreshGeneratorSelector();

    m_visSel.label = "Visibility";
    m_visSel.SetItems({"Full", "Partial"});
    m_visSel.selected = (m_sim.GetConfig().visibility == ml::VisibilityMode::Full) ? 0 : 1;

    m_agentSel.label = "Agent";
    RefreshAgentSelector();

    m_btnGenerate.label = "Generate";
    m_btnStart.label = "Start/Pause";
    m_btnStep.label = "Step";
    m_btnReset.label = "Reset";
    m_btnSaveCsv.label = "Save to CSV";

    m_btnHidePanel.label = "Hide";
    m_btnDetachPanel.label = "Detach";
    m_btnShowPanel.label = "Show Panel";

    m_tabConfig.label = "Config";
    m_tabAgents.label = "Params list";
    m_tabStats.label = "Stats";
    m_tabWorld.label = "World";

    m_tabConfig.onClick = [&] { m_activeTab = PanelTab::Config; LayoutUI(); };
    m_tabAgents.onClick = [&] { m_activeTab = PanelTab::Agents; LayoutUI(); };
    m_tabStats.onClick = [&] { OpenStatsWindow(); };
    m_tabWorld.onClick = [&] { m_activeTab = PanelTab::World; LayoutUI(); };

    m_presetSel.label = "Preset";
    m_btnSavePreset.label = "Save Preset";
    m_btnLoadPreset.label = "Load Preset";
    m_runSel.label = "Run id";

    m_btnStatsLoadLatest.label = "Load latest";
    m_btnStatsLoadBest.label = "Load best";
    m_btnStatsLoadById.label = "Load by run_id";
    m_btnStatsHelp.label = "Help";

    m_btnReplayToggle.label = "Play";
    m_btnReplayStep.label = "Step";
    m_btnReplayReset.label = "Reset";

    m_speed.label = "Speed";
    m_speed.min = 1;
    m_speed.max = 25;
    m_speed.value = m_sim.TicksPerFrame();
    if (m_sim.IsEnergyMode()) {
        m_foodBaseline = m_sim.GetWorldState().FoodCells();
        m_foodBaselineSet = true;
    } else {
        m_foodBaselineSet = false;
    }

    // Wiring
    m_btnGenerate.onClick = [&] {
        SyncSimToUI();
        m_sim.GenerateMaze();
        m_sim.ResetAgent();
        if (m_sim.IsEnergyMode()) {
            if (!m_presetFood.empty()) {
                m_sim.ApplyFoodCells(m_presetFood);
            }
            m_foodBaseline = m_sim.GetWorldState().FoodCells();
            m_foodBaselineSet = true;
            m_foodCountStep.value = std::min(m_foodCountStep.max, m_sim.GetWorldState().FoodCount());
        } else {
            m_foodBaseline.clear();
            m_foodBaselineSet = false;
        }
    };
    m_btnStart.onClick = [&] {
        if (auto* ag = m_sim.ActiveAgent()) {
            if (ag->Position() == m_sim.GetExit() && ag->Status() != ml::AgentStatus::Running) return;
        }
        if (m_sim.IsRunning()) {
            m_sim.PauseToggle();
            return;
        }
        SyncSimToUI();
        m_sim.ResetAgent(false);
        m_sim.Start();
    };
    m_btnStep.onClick = [&] {
        if (auto* ag = m_sim.ActiveAgent()) {
            if (ag->Position() == m_sim.GetExit() && ag->Status() != ml::AgentStatus::Running) return;
        }
        m_sim.StepOnce();
    };
    m_btnReset.onClick = [&] {
        m_sim.StopReset();
        if (m_sim.IsEnergyMode()) {
            if (m_foodBaselineSet) {
                m_sim.ApplyFoodCells(m_foodBaseline);
            } else {
                m_foodBaseline = m_sim.GetWorldState().FoodCells();
                m_foodBaselineSet = true;
            }
            m_foodCountStep.value = std::min(m_foodCountStep.max, m_sim.GetWorldState().FoodCount());
        }
    };

    m_btnSaveCsv.onClick = [&] {
        if (m_sim.SaveSnapshotToLeaderboard()) {
            m_toast = "Saved to leaderboard.csv";
        } else {
            m_toast = "Nothing to save";
        }
        m_toastTimer = 2.0f;
    };

    m_btnSavePreset.onClick = [&] {
        SyncSimToUI();
        const std::string path = SelectedPresetPath();
        if (path.empty()) {
            m_toast = "No preset selected";
        } else if (SavePresetToPath(path, m_sim.GetConfig())) {
            RefreshPresetSelector();
            m_toast = "Preset saved";
        } else {
            m_toast = "Preset save failed";
        }
        m_toastTimer = 2.0f;
    };

    m_btnLoadPreset.onClick = [&] {
        const std::string path = SelectedPresetPath();
        if (path.empty()) {
            m_toast = "No preset selected";
        } else {
            auto cfg = m_sim.GetConfig();
            std::vector<ml::FoodCell> presetFood;
            if (LoadPresetFromPath(path, cfg, presetFood)) {
                m_sim.GetConfig() = cfg;
                SyncUIToSim();
                m_presetFood = std::move(presetFood);
                if (cfg.energyMode) {
                    if (!m_presetFood.empty()) {
                        m_sim.ApplyFoodCells(m_presetFood);
                    }
                    m_foodBaseline = m_sim.GetWorldState().FoodCells();
                    m_foodBaselineSet = true;
                    m_foodCountStep.value = std::min(m_foodCountStep.max, m_sim.GetWorldState().FoodCount());
                } else {
                    m_presetFood.clear();
                    m_foodBaseline.clear();
                    m_foodBaselineSet = false;
                }
                m_toast = "Preset loaded";
            } else {
                m_toast = "Preset load failed";
            }
        }
        m_toastTimer = 2.0f;
    };

    m_btnReplayToggle.onClick = [&] {
        if (m_sim.IsRunning()) return;
        const auto& trace = m_sim.ReplayTrace();
        if (trace.empty()) return;
        if (m_replayIndex + 1 >= trace.size()) {
            ResetReplayState();
        }
        m_replayPlaying = !m_replayPlaying;
    };

    m_btnReplayStep.onClick = [&] {
        if (m_sim.IsRunning()) return;
        AdvanceReplay(1);
    };

    m_btnReplayReset.onClick = [&] {
        if (m_sim.IsRunning()) return;
        ResetReplayState();
    };

    m_btnStatsLoadLatest.onClick = [&] {
        LoadStatsLatest();
    };
    m_btnStatsLoadBest.onClick = [&] {
        LoadStatsBest();
    };
    m_btnStatsLoadById.onClick = [&] {
        if (m_runSel.selected >= 0) {
            SetStatsActiveIndex(m_runSel.selected);
        }
    };
    m_btnStatsHelp.onClick = [&] {
        m_statsHelpVisible = !m_statsHelpVisible;
    };

    m_btnHidePanel.onClick = [&] {
        if (m_panelDetached) {
            if (m_panelWindow.isOpen()) m_panelWindow.close();
            m_panelDetached = false;
        }
        m_panelVisible = false;
    };

    m_btnDetachPanel.onClick = [&] {
        SetPanelDetached(!m_panelDetached);
    };

    m_btnShowPanel.onClick = [&] {
        m_panelVisible = true;
    };

    // Default: left side
    m_panelPos = {10.f, 60.f};

    RefreshPresetSelector();
    LayoutUI();

    // Center camera to maze
    m_view = m_window.getDefaultView();
    m_view.setCenter({(m_sim.GetMaze().Width() * m_renderer.TileSize()) * 0.5f,
                      (m_sim.GetMaze().Height() * m_renderer.TileSize()) * 0.5f});

    m_frameClock.restart();
}

sf::FloatRect App::PanelRect(const sf::Vector2u& targetSize, bool detached) const {
    if (detached) {
        return sf::FloatRect({0.f, 0.f}, {(float)targetSize.x, (float)targetSize.y});
    }
    return sf::FloatRect(m_panelPos, {m_panelW, m_panelH});
}

sf::FloatRect App::PanelHeaderRect(const sf::Vector2u& targetSize, bool detached) const {
    auto pr = PanelRect(targetSize, detached);
    return sf::FloatRect(pr.position, {pr.size.x, m_panelHeaderH});
}

bool App::IsMouseOverPanel(const sf::Vector2f& mouse, const sf::Vector2u& targetSize) const {
    if (!m_panelVisible) return false;
    if (m_panelDetached) return false;
    return PanelRect(targetSize, false).contains(mouse);
}

void App::SetPanelDetached(bool detached) {
    if (detached == m_panelDetached) return;

    if (detached) {
        // create separate window with the panel
        if (!m_panelWindow.isOpen()) {
            const unsigned w = (unsigned)std::max(320.f, m_panelW);
            const unsigned h = (unsigned)std::max(520.f, m_panelH);
            sf::VideoMode vm(sf::Vector2u(w, h));
            m_panelWindow.create(vm, "MazeLab Panel", sf::Style::Titlebar | sf::Style::Close | sf::Style::Resize);
            m_panelWindow.setVerticalSyncEnabled(true);
        }
        m_panelDetached = true;
        m_panelVisible = true;
        m_btnDetachPanel.label = "Attach";
    } else {
            if (m_panelWindow.isOpen()) m_panelWindow.close();
        m_panelDetached = false;
        m_btnDetachPanel.label = "Detach";
        // keep visible (user can hide explicitly)
        m_panelVisible = true;
    }

    LayoutUI();
}

void App::LayoutUI() {
    // Keep panel height within the main window
    auto mainSz = m_window.getSize();
    m_panelH = std::min(m_panelH, std::max(300.f, (float)mainSz.y - 20.f));
    m_panelW = std::min(m_panelW, std::max(260.f, (float)mainSz.x - 20.f));

    LayoutUIForTarget(mainSz, false);
    if (m_panelDetached && m_panelWindow.isOpen()) {
        LayoutUIForTarget(m_panelWindow.getSize(), true);
    }
}

void App::LayoutUIForTarget(const sf::Vector2u& targetSize, bool detached) {
    auto pr = PanelRect(targetSize, detached);
    const float baseX = pr.position.x;
    const float baseY = pr.position.y;
    const float W = pr.size.x;

    // Header buttons
    m_btnHidePanel.rect = sf::FloatRect({baseX + W - 74.f, baseY + 4.f}, {70.f, m_panelHeaderH - 8.f});
    m_btnDetachPanel.rect = sf::FloatRect({baseX + W - 150.f, baseY + 4.f}, {72.f, m_panelHeaderH - 8.f});

    // Show button when hidden (only in main)
    m_btnShowPanel.rect = sf::FloatRect({8.f, 8.f}, {110.f, 28.f});

    // Content
    float x = baseX + 10.f;
    float y = baseY + m_panelHeaderH + 8.f;
    const float gap = 8.f;
    const float rowH = 34.f;
    const float full = W - 20.f;

    const float tabH = 26.f;
    const float tabGap = 6.f;
    float tabW = (full - tabGap * 3.f) * 0.25f;
    m_tabConfig.rect = sf::FloatRect({x, y}, {tabW, tabH});
    m_tabAgents.rect = sf::FloatRect({x + tabW + tabGap, y}, {tabW, tabH});
    m_tabStats.rect = sf::FloatRect({x + (tabW + tabGap) * 2.f, y}, {tabW, tabH});
    m_tabWorld.rect = sf::FloatRect({x + (tabW + tabGap) * 3.f, y}, {tabW, tabH});

    y += tabH + gap;

    float contentY = y;
    float contentH = pr.size.y - (contentY - pr.position.y) - 10.f;
    m_statsRect = sf::FloatRect({x, contentY}, {full, std::max(80.f, contentH)});

    const float replayBtnH = 32.f;
    const float controlsGap = gap;
    float mapH = std::max(60.f, m_statsRect.size.y - replayBtnH - controlsGap);
    m_minimapRect = sf::FloatRect({m_statsRect.position.x, m_statsRect.position.y}, {m_statsRect.size.x, mapH});
    float ctrlY = m_minimapRect.position.y + m_minimapRect.size.y + controlsGap;
    float btnW = (full - controlsGap * 2.f) / 3.f;
    m_btnReplayToggle.rect = sf::FloatRect({m_statsRect.position.x, ctrlY}, {btnW, replayBtnH});
    m_btnReplayStep.rect = sf::FloatRect({m_statsRect.position.x + btnW + controlsGap, ctrlY}, {btnW, replayBtnH});
    m_btnReplayReset.rect = sf::FloatRect({m_statsRect.position.x + (btnW + controlsGap) * 2.f, ctrlY}, {btnW, replayBtnH});

    auto row = [&](float w) {
        sf::FloatRect r{{x, y}, {w, rowH}};
        x += w + gap;
        return r;
    };
    auto nextLine = [&] {
        x = baseX + 10.f;
        y += rowH + gap;
    };

    y = contentY;
    x = baseX + 10.f;
    float half = (full - gap) * 0.5f;

    if (m_activeTab == PanelTab::Config) {
        // W/H
        m_wStep.rect = row(half);
        m_hStep.rect = row(half);
        nextLine();

        // Seed
        m_seedStep.rect = row(full);
        nextLine();

        // Random seed toggle
        m_randomSeed.rect = row(full);
        nextLine();

        // Weighted mode toggle
        m_weightedMode.rect = row(full);
        nextLine();

        // Circular mode + radius
        m_circularMode.rect = row(full);
        nextLine();
        m_radiusStep.rect = row(full);
        nextLine();

        // Energy/Food
        m_energyMode.rect = row(full);
        nextLine();
        m_energyStartStep.rect = row(full);
        nextLine();
        m_foodCountStep.rect = row(full);
        nextLine();
        m_foodEnergyStep.rect = row(full);
        nextLine();
        m_foodEditMode.rect = row(full);
        nextLine();

        // Generator/Visibility/Agent
        m_genSel.rect = row(full);
        nextLine();
        m_visSel.rect = row(full);
        nextLine();
        m_agentSel.rect = row(full);
        nextLine();

        // Presets
        m_presetSel.rect = row(full);
        nextLine();
        m_btnSavePreset.rect = row(half);
        m_btnLoadPreset.rect = row(half);
        nextLine();

        // Buttons
        m_btnGenerate.rect = row(half);
        m_btnStart.rect = row(half);
        nextLine();

        m_btnStep.rect = row(half);
        m_btnReset.rect = row(half);
        nextLine();

        m_btnSaveCsv.rect = row(full);
        nextLine();

        // Speed
        m_speed.rect = row(full);
    } else if (m_activeTab == PanelTab::Agents) {
        const bool energyMode = m_energyMode.value;
        const bool fullVis = (m_visSel.selected == 0);
        int currentAgentId = m_sim.GetConfig().agentIndex;
        if (!m_agentIds.empty() && m_agentSel.selected >= 0 && m_agentSel.selected < (int)m_agentIds.size()) {
            currentAgentId = m_agentIds[(size_t)m_agentSel.selected];
        }
        int currentGenId = m_sim.GetConfig().generatorIndex;
        if (!m_genIds.empty() && m_genSel.selected >= 0 && m_genSel.selected < (int)m_genIds.size()) {
            currentGenId = m_genIds[(size_t)m_genSel.selected];
        }

        m_paramAgentButtons.clear();
        m_paramAgentIds.clear();
        m_paramGenButtons.clear();
        m_paramGenIds.clear();

        std::vector<int> agentIds;
        if (energyMode) {
            agentIds = {5, 6, 4};
        } else if (fullVis) {
            agentIds = {0, 1, 4};
        } else {
            agentIds = {2, 3, 4};
        }

        const float labelH = 22.f;
        m_paramsAgentsLabelPos = {x, y};
        y += labelH + 4.f;

        int col = 0;
        for (int id : agentIds) {
            Button b;
            b.rect = row(half);
            b.label = (currentAgentId == id ? "* " : "  ") + AgentNameFromIndex(id);
            b.onClick = [this, id] {
                for (size_t i = 0; i < m_agentIds.size(); ++i) {
                    if (m_agentIds[i] == id) {
                        m_agentSel.selected = (int)i;
                        break;
                    }
                }
                SyncSimToUI();
                LayoutUI();
            };
            m_paramAgentButtons.push_back(b);
            m_paramAgentIds.push_back(id);
            col++;
            if (col == 2) {
                nextLine();
                col = 0;
            }
        }
        if (col != 0) nextLine();

        y += 6.f;
        x = baseX + 10.f;
        m_paramsGensLabelPos = {x, y};
        y += labelH + 4.f;

        std::vector<int> genIds;
        if (m_circularMode.value) genIds = {0, 1, 3};
        else genIds = {0, 1, 2, 3};

        col = 0;
        for (int id : genIds) {
            Button b;
            b.rect = row(half);
            b.label = (currentGenId == id ? "* " : "  ") + GeneratorNameFromIndex(id);
            b.onClick = [this, id] {
                for (size_t i = 0; i < m_genIds.size(); ++i) {
                    if (m_genIds[i] == id) {
                        m_genSel.selected = (int)i;
                        break;
                    }
                }
                SyncSimToUI();
                LayoutUI();
            };
            m_paramGenButtons.push_back(b);
            m_paramGenIds.push_back(id);
            col++;
            if (col == 2) {
                nextLine();
                col = 0;
            }
        }
        if (col != 0) nextLine();
    } else if (m_activeTab == PanelTab::Stats) {
        m_runSel.rect = row(full);
    }
}

void App::SyncSimToUI() {
    auto& cfg = m_sim.GetConfig();
    cfg.width = m_wStep.value;
    cfg.height = m_hStep.value;
    cfg.seed = (uint32_t)std::max(0, m_seedStep.value);
    cfg.randomSeed = m_randomSeed.value;
    cfg.weightedMode = m_weightedMode.value;
    cfg.circularMode = m_circularMode.value;
    cfg.radius = m_radiusStep.value;
    cfg.energyMode = m_energyMode.value;
    cfg.energyStart = m_energyStartStep.value;
    cfg.foodCount = m_foodCountStep.value;
    cfg.foodEnergy = m_foodEnergyStep.value;
    if (!cfg.energyMode) {
        m_foodEditMode.value = false;
    }
    if (!m_genIds.empty() && m_genSel.selected >= 0 && m_genSel.selected < (int)m_genIds.size()) {
        cfg.generatorIndex = m_genIds[(size_t)m_genSel.selected];
    }
    cfg.visibility = (m_visSel.selected == 0) ? ml::VisibilityMode::Full : ml::VisibilityMode::Partial;
    if (!m_agentIds.empty() && m_agentSel.selected >= 0 && m_agentSel.selected < (int)m_agentIds.size()) {
        cfg.agentIndex = m_agentIds[(size_t)m_agentSel.selected];
    }
    if (cfg.energyMode) {
        cfg.visibility = ml::VisibilityMode::Full;
        if (cfg.agentIndex != 5 && cfg.agentIndex != 6 && cfg.agentIndex != 4) cfg.agentIndex = 5;
    }
    m_sim.SetTicksPerFrame(m_speed.value);
}

void App::SyncUIToSim() {
    const auto& cfg = m_sim.GetConfig();
    m_wStep.value = cfg.width;
    m_hStep.value = cfg.height;
    m_seedStep.value = (int)cfg.seed;
    m_randomSeed.value = cfg.randomSeed;
    m_weightedMode.value = cfg.weightedMode;
    m_circularMode.value = cfg.circularMode;
    m_radiusStep.value = std::max(3, cfg.radius);
    m_energyMode.value = cfg.energyMode;
    m_energyStartStep.value = std::max(1, cfg.energyStart);
    m_foodCountStep.value = std::max(0, cfg.foodCount);
    m_foodEnergyStep.value = std::max(1, cfg.foodEnergy);
    if (!cfg.energyMode) {
        m_foodEditMode.value = false;
    }
    RefreshGeneratorSelector();
    m_visSel.selected = (cfg.visibility == ml::VisibilityMode::Full) ? 0 : 1;
    if (cfg.energyMode) m_visSel.selected = 0;
    RefreshAgentSelector();
    // map cfg.agentIndex to selector index
    int sel = 0;
    for (size_t i = 0; i < m_agentIds.size(); ++i) {
        if (m_agentIds[i] == cfg.agentIndex) { sel = (int)i; break; }
    }
    m_agentSel.selected = sel;
    m_speed.value = m_sim.TicksPerFrame();
}

void App::RefreshAgentSelector() {
    // Keep current agent choice if possible, otherwise fall back to first.
    int prevAgentIdx = 0;
    if (!m_agentIds.empty() && m_agentSel.selected >= 0 && m_agentSel.selected < (int)m_agentIds.size()) {
        prevAgentIdx = m_agentIds[(size_t)m_agentSel.selected];
    } else {
        prevAgentIdx = m_sim.GetConfig().agentIndex;
    }

    if (m_energyMode.value) {
        m_agentIds = {5, 6, 4};
        m_agentSel.SetItems({"Energy BFS", "Energy A*", "Manual"});
    } else if (m_visSel.selected == 0) {
        m_agentIds = {0, 1, 4};
        m_agentSel.SetItems({"BFS", "A*", "Manual"});
    } else {
        m_agentIds = {2, 3, 4};
        m_agentSel.SetItems({"Right-hand", "Frontier", "Manual"});
    }

    int sel = 0;
    for (size_t i = 0; i < m_agentIds.size(); ++i) {
        if (m_agentIds[i] == prevAgentIdx) { sel = (int)i; break; }
    }
    m_agentSel.selected = sel;
}

void App::RefreshGeneratorSelector() {
    int prevGen = m_sim.GetConfig().generatorIndex;
    if (!m_genIds.empty() && m_genSel.selected >= 0 && m_genSel.selected < (int)m_genIds.size()) {
        prevGen = m_genIds[(size_t)m_genSel.selected];
    }
    if (m_circularMode.value && prevGen == 2) prevGen = 3;

    if (m_circularMode.value) {
        m_genIds = {0, 1, 3};
        m_genSel.SetItems({"DFS", "Prim", "Kruskal"});
    } else {
        m_genIds = {0, 1, 2, 3};
        m_genSel.SetItems({"DFS", "Prim", "Cellular", "Kruskal"});
    }

    int sel = 0;
    for (size_t i = 0; i < m_genIds.size(); ++i) {
        if (m_genIds[i] == prevGen) { sel = (int)i; break; }
    }
    m_genSel.selected = sel;
}

void App::RefreshPresetSelector() {
    std::string prevLabel;
    if (!m_presetSel.items.empty() && m_presetSel.selected >= 0 && m_presetSel.selected < (int)m_presetSel.items.size()) {
        prevLabel = m_presetSel.items[(size_t)m_presetSel.selected];
    }

    m_presetPaths.clear();
    std::vector<std::pair<std::string, std::string>> items;

    std::filesystem::path dir("presets");
    std::error_code ec;
    if (std::filesystem::exists(dir, ec)) {
        for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
            if (ec) break;
            if (!entry.is_regular_file(ec)) continue;
            auto path = entry.path();
            if (path.extension() != ".ini") continue;
            items.emplace_back(path.stem().string(), path.string());
        }
    }

    std::sort(items.begin(), items.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });

    std::vector<std::string> labels;
    labels.reserve(items.size());
    m_presetPaths.reserve(items.size());
    for (const auto& pair : items) {
        labels.push_back(pair.first);
        m_presetPaths.push_back(pair.second);
    }

    if (labels.empty()) {
        labels.push_back("default");
        m_presetPaths.push_back((dir / "default.ini").string());
    }

    m_presetSel.SetItems(labels);
    if (!prevLabel.empty()) {
        for (size_t i = 0; i < labels.size(); ++i) {
            if (labels[i] == prevLabel) {
                m_presetSel.selected = (int)i;
                break;
            }
        }
    }
}

std::string App::SelectedPresetPath() const {
    if (m_presetSel.selected < 0 || m_presetSel.selected >= (int)m_presetPaths.size()) return {};
    return m_presetPaths[(size_t)m_presetSel.selected];
}

bool App::SavePresetToPath(const std::string& path, const SimConfig& cfg) const {
    if (path.empty()) return false;

    std::filesystem::path p(path);
    if (!p.parent_path().empty()) {
        std::error_code ec;
        std::filesystem::create_directories(p.parent_path(), ec);
    }

    std::ofstream out(p, std::ios::binary);
    if (!out) return false;

    out << "width=" << cfg.width << "\n";
    out << "height=" << cfg.height << "\n";
    out << "seed=" << cfg.seed << "\n";
    out << "random_seed=" << (cfg.randomSeed ? 1 : 0) << "\n";
    out << "generator=" << GeneratorNameFromIndex(cfg.generatorIndex) << "\n";
    out << "visibility=" << VisibilityNameFromMode(cfg.visibility) << "\n";
    out << "agent=" << AgentNameFromIndex(cfg.agentIndex) << "\n";
    out << "weighted_mode=" << (cfg.weightedMode ? 1 : 0) << "\n";
    out << "circular_mode=" << (cfg.circularMode ? 1 : 0) << "\n";
    out << "radius=" << cfg.radius << "\n";
    out << "energy_mode=" << (cfg.energyMode ? 1 : 0) << "\n";
    out << "energy_start=" << cfg.energyStart << "\n";
    int foodCount = cfg.foodCount;
    std::vector<ml::FoodCell> foodCells;
    if (cfg.energyMode) {
        if (m_foodBaselineSet) {
            foodCells = m_foodBaseline;
        } else {
            foodCells = m_sim.GetWorldState().FoodCells();
        }
        foodCount = static_cast<int>(foodCells.size());
    }

    out << "food_count=" << foodCount << "\n";
    out << "food_energy=" << cfg.foodEnergy << "\n";
    if (cfg.energyMode && !foodCells.empty()) {
        std::ostringstream cells;
        for (size_t i = 0; i < foodCells.size(); ++i) {
            if (i > 0) cells << ";";
            cells << foodCells[i].pos.x << "," << foodCells[i].pos.y << "," << foodCells[i].value;
        }
        out << "food_cells=" << cells.str() << "\n";
    }
    return true;
}

static bool ParseIntValue(const std::string& s, int& out) {
    std::istringstream iss(TrimCopy(s));
    int v = 0;
    if (!(iss >> v)) return false;
    out = v;
    return true;
}

static bool ParseFoodCellToken(const std::string& s, ml::FoodCell& out) {
    std::string token = TrimCopy(s);
    if (token.empty()) return false;
    size_t a = token.find(',');
    if (a == std::string::npos) return false;
    size_t b = token.find(',', a + 1);
    if (b == std::string::npos) return false;
    int x = 0, y = 0, v = 0;
    if (!ParseIntValue(token.substr(0, a), x)) return false;
    if (!ParseIntValue(token.substr(a + 1, b - a - 1), y)) return false;
    if (!ParseIntValue(token.substr(b + 1), v)) return false;
    out = {{x, y}, v};
    return true;
}

static void ParseFoodCells(const std::string& s, std::vector<ml::FoodCell>& out) {
    out.clear();
    std::string token;
    std::stringstream ss(s);
    while (std::getline(ss, token, ';')) {
        ml::FoodCell cell{};
        if (ParseFoodCellToken(token, cell)) {
            out.push_back(cell);
        }
    }
}

bool App::LoadPresetFromPath(const std::string& path,
                             SimConfig& cfg,
                             std::vector<ml::FoodCell>& outFood) const {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;

    outFood.clear();
    std::string line;
    while (std::getline(in, line)) {
        line = TrimCopy(line);
        if (line.empty()) continue;
        if (line[0] == '#' || line[0] == ';') continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = ToLowerCopy(TrimCopy(line.substr(0, eq)));
        std::string value = TrimCopy(line.substr(eq + 1));

        int iv = 0;
        bool bv = false;
        if (key == "width" && ParseIntValue(value, iv)) cfg.width = std::clamp(iv, 10, 200);
        else if (key == "height" && ParseIntValue(value, iv)) cfg.height = std::clamp(iv, 10, 200);
        else if (key == "seed" && ParseIntValue(value, iv)) cfg.seed = (uint32_t)std::clamp(iv, 0, 999999);
        else if (key == "random_seed" && ParseBool(value, bv)) cfg.randomSeed = bv;
        else if (key == "generator") cfg.generatorIndex = GeneratorIndexFromName(value);
        else if (key == "visibility") {
            VisibilityMode vis = cfg.visibility;
            if (VisibilityFromName(value, vis)) cfg.visibility = vis;
        } else if (key == "agent") cfg.agentIndex = AgentIndexFromName(value);
        else if (key == "weighted_mode" && ParseBool(value, bv)) cfg.weightedMode = bv;
        else if (key == "circular_mode" && ParseBool(value, bv)) cfg.circularMode = bv;
        else if (key == "radius" && ParseIntValue(value, iv)) cfg.radius = std::clamp(iv, 0, 200);
        else if (key == "energy_mode" && ParseBool(value, bv)) cfg.energyMode = bv;
        else if (key == "energy_start" && ParseIntValue(value, iv)) cfg.energyStart = std::clamp(iv, 1, 10000);
        else if (key == "food_count" && ParseIntValue(value, iv)) cfg.foodCount = std::clamp(iv, 0, 200);
        else if (key == "food_energy" && ParseIntValue(value, iv)) cfg.foodEnergy = std::clamp(iv, 1, 1000);
        else if (key == "food_cells") ParseFoodCells(value, outFood);
    }

    if (!outFood.empty()) {
        const int maxCount = 200;
        if ((int)outFood.size() > maxCount) {
            outFood.resize(static_cast<size_t>(maxCount));
        }
        cfg.foodCount = static_cast<int>(outFood.size());
    }

    if (cfg.circularMode && cfg.generatorIndex == 2) cfg.generatorIndex = 3;
    if (cfg.energyMode) {
        cfg.visibility = VisibilityMode::Full;
        if (cfg.agentIndex != 5 && cfg.agentIndex != 6 && cfg.agentIndex != 4) cfg.agentIndex = 5;
    } else if (cfg.visibility == VisibilityMode::Full) {
        if (cfg.agentIndex == 2 || cfg.agentIndex == 3 || cfg.agentIndex == 5 || cfg.agentIndex == 6) cfg.agentIndex = 0;
    } else {
        if (cfg.agentIndex == 0 || cfg.agentIndex == 1 || cfg.agentIndex == 5 || cfg.agentIndex == 6) cfg.agentIndex = 2;
    }

    return true;
}

int App::FindLeaderboardColumn(const std::string& name) const {
    std::string target = ToLowerCopy(name);
    for (size_t i = 0; i < m_leaderboardHeader.size(); ++i) {
        if (ToLowerCopy(m_leaderboardHeader[i]) == target) return (int)i;
    }
    return -1;
}

void App::RefreshLeaderboardCache() {
    std::filesystem::path path("leaderboard.csv");
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        m_leaderboardHeader.clear();
        m_leaderboardRows.clear();
        m_leaderboardRowLabels.clear();
        m_leaderboardRunIds.clear();
        m_leaderboardRowLabels.push_back("(missing)");
        m_runSel.SetItems(m_leaderboardRowLabels);
        m_leaderboardLoaded = true;
        return;
    }

    auto writeTime = std::filesystem::last_write_time(path, ec);
    if (!ec && m_leaderboardLoaded && writeTime == m_leaderboardMtime) return;
    m_leaderboardMtime = writeTime;
    m_leaderboardLoaded = true;

    m_leaderboardHeader.clear();
    m_leaderboardRows.clear();
    m_leaderboardRowLabels.clear();
    m_leaderboardRunIds.clear();

    std::ifstream in(path, std::ios::binary);
    if (!in) return;

    std::string line;
    if (!std::getline(in, line)) return;
    m_leaderboardHeader = ParseCsvLine(line);

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        auto row = ParseCsvLine(line);
        if (row.size() < m_leaderboardHeader.size()) {
            row.resize(m_leaderboardHeader.size());
        }
        m_leaderboardRows.push_back(std::move(row));
    }

    std::string prevRunId;
    int prevIndex = m_runSel.selected;
    int idxRunId = FindLeaderboardColumn("run_id");
    if (prevIndex >= 0 && prevIndex < (int)m_leaderboardRows.size() && idxRunId >= 0) {
        prevRunId = m_leaderboardRows[(size_t)prevIndex][(size_t)idxRunId];
    }

    int idxTimestamp = FindLeaderboardColumn("timestamp");
    int idxAgent = FindLeaderboardColumn("agent");
    int idxStatus = FindLeaderboardColumn("status");

    for (size_t i = 0; i < m_leaderboardRows.size(); ++i) {
        const auto& row = m_leaderboardRows[i];
        std::string label;
        std::string runId;
        if (idxRunId >= 0) runId = row[(size_t)idxRunId];
        m_leaderboardRunIds.push_back(runId);
        if (!runId.empty()) label = RunIdStampOnly(runId);
        if (label.empty() && idxTimestamp >= 0) label = row[(size_t)idxTimestamp];
        if (label.empty()) label = "#" + std::to_string(i + 1);

        if (idxAgent >= 0 && !row[(size_t)idxAgent].empty()) {
            label += " | " + row[(size_t)idxAgent];
        }
        if (idxStatus >= 0 && !row[(size_t)idxStatus].empty()) {
            label += " | " + row[(size_t)idxStatus];
        }
        m_leaderboardRowLabels.push_back(label);
    }

    if (m_leaderboardRowLabels.empty()) {
        m_leaderboardRowLabels.push_back("(empty)");
    }

    m_runSel.SetItems(m_leaderboardRowLabels);
    if (!prevRunId.empty() && idxRunId >= 0) {
        for (size_t i = 0; i < m_leaderboardRows.size(); ++i) {
            if (m_leaderboardRows[i][(size_t)idxRunId] == prevRunId) {
                m_runSel.selected = (int)i;
                break;
            }
        }
    }
}

void App::OpenStatsWindow() {
    if (!m_statsWindowOpen || !m_statsWindow.isOpen()) {
        sf::VideoMode vm(sf::Vector2u(1120, 880));
        m_statsWindow.create(vm, "MazeLab Stats", sf::Style::Titlebar | sf::Style::Close | sf::Style::Resize);
        m_statsWindow.setVerticalSyncEnabled(true);
        m_statsWindowOpen = true;
    }
    RefreshLeaderboardCache();
    if (!m_statsActiveValid) {
        LoadStatsLatest();
    }
    if (m_activeTab == PanelTab::Stats) {
        m_activeTab = PanelTab::Config;
        LayoutUI();
    }
}

void App::HandleStatsEvent(const sf::Event& e) {
    if (!m_statsWindow.isOpen()) return;
    if (e.is<sf::Event::Closed>()) {
        m_statsWindow.close();
        m_statsWindowOpen = false;
        return;
    }
    if (e.is<sf::Event::Resized>()) {
        return;
    }
    sf::Vector2f mouse = ToF(sf::Mouse::getPosition(m_statsWindow));
    m_btnStatsLoadLatest.Handle(e, mouse);
    m_btnStatsLoadBest.Handle(e, mouse);
    m_runSel.Handle(e, mouse);
    m_btnStatsLoadById.Handle(e, mouse);
    m_btnStatsHelp.Handle(e, mouse);
    for (auto& btn : m_statsRecentButtons) {
        btn.Handle(e, mouse);
    }
}

void App::DrawStatsWindow() {
    if (!m_statsWindowOpen || !m_statsWindow.isOpen()) return;

    RefreshLeaderboardCache();
    m_statsWindow.clear(sf::Color(14, 14, 14));
    m_statsWindow.setView(m_statsWindow.getDefaultView());
    if (!m_fonts.IsReady()) {
        m_statsWindow.display();
        return;
    }
    const sf::Font& font = m_fonts.Get();
    sf::Vector2u sz = m_statsWindow.getSize();
    const float pad = 12.f;
    const float gap = 10.f;

    sf::Text title(font, "Stats", 18);
    title.setFillColor(m_style.text);
    title.setPosition({pad, pad});
    m_statsWindow.draw(title);

    std::string status;
    if (m_statsActiveValid) {
        int idxStatus = FindLeaderboardColumn("status");
        if (idxStatus >= 0 && idxStatus < (int)m_statsActiveRow.size()) {
            status = m_statsActiveRow[(size_t)idxStatus];
        }
    }

    std::string activeLine = "Active run: ";
    std::string runStamp = RunIdStampOnly(m_statsActiveRunId);
    activeLine += runStamp.empty() ? "-" : runStamp;
    if (!status.empty()) activeLine += " (" + status + ")";
    sf::Text activeText(font, activeLine, 13);
    activeText.setFillColor(sf::Color(200, 200, 200));
    activeText.setPosition({pad, pad + 26.f});
    m_statsWindow.draw(activeText);

    std::string traceLine = "Trace loaded: ";
    traceLine += (m_statsTraceLoaded ? "yes" : "no");
    sf::Text traceText(font, traceLine, 12);
    traceText.setFillColor(m_statsTraceLoaded ? sf::Color(160, 220, 160) : sf::Color(220, 160, 160));
    traceText.setPosition({pad, pad + 44.f});
    m_statsWindow.draw(traceText);

    std::string runIdLine = "Run id: ";
    runIdLine += runStamp.empty() ? "-" : runStamp;
    sf::Text runIdText(font, runIdLine, 12);
    runIdText.setFillColor(sf::Color(180, 180, 180));
    runIdText.setPosition({pad, pad + 60.f});
    m_statsWindow.draw(runIdText);

    float y = pad + 106.f;
    float btnH = 28.f;
    float btnW = 130.f;
    float helpW = 70.f;
    m_btnStatsLoadLatest.rect = sf::FloatRect({pad, y}, {btnW, btnH});
    m_btnStatsLoadBest.rect = sf::FloatRect({pad + btnW + 8.f, y}, {btnW, btnH});
    float runW = std::max(220.f, (float)sz.x * 0.32f);
    m_runSel.rect = sf::FloatRect({pad + (btnW + 8.f) * 2.f, y}, {runW, btnH});
    m_btnStatsLoadById.rect = sf::FloatRect({m_runSel.rect.position.x + runW + 8.f, y}, {btnW + 30.f, btnH});
    m_btnStatsHelp.rect = sf::FloatRect({m_btnStatsLoadById.rect.position.x + m_btnStatsLoadById.rect.size.x + 8.f, y},
                                        {helpW, btnH});

    m_btnStatsLoadLatest.Draw(m_statsWindow, font, m_style);
    m_btnStatsLoadBest.Draw(m_statsWindow, font, m_style);
    m_runSel.Draw(m_statsWindow, font, m_style);
    m_btnStatsLoadById.Draw(m_statsWindow, font, m_style);
    m_btnStatsHelp.Draw(m_statsWindow, font, m_style);

    const int maxRecent = 8;
    const int cols = 4;
    const float recentBtnH = 22.f;
    const float recentGap = 6.f;
    float recentY = y + btnH + 24.f;
    float recentW = (float)sz.x - pad * 2.f;
    float recentBtnW = (recentW - recentGap * (cols - 1)) / (float)cols;
    float recentAreaH = recentBtnH * 2.f + recentGap;

    m_statsRecentButtons.clear();
    m_statsRecentRunIds.clear();
    if (!m_leaderboardRunIds.empty()) {
        size_t total = m_leaderboardRunIds.size();
        size_t start = (total > (size_t)maxRecent) ? total - (size_t)maxRecent : 0;
        for (size_t i = start; i < total; ++i) {
            if (m_leaderboardRunIds[i].empty()) continue;
            m_statsRecentRunIds.push_back(m_leaderboardRunIds[i]);
        }
    }

    for (size_t i = 0; i < m_statsRecentRunIds.size() && i < (size_t)maxRecent; ++i) {
        int row = (int)(i / cols);
        int col = (int)(i % cols);
        Button b;
        b.rect = sf::FloatRect({pad + col * (recentBtnW + recentGap), recentY + row * (recentBtnH + recentGap)},
                               {recentBtnW, recentBtnH});
        std::string stampOnly = RunIdStampOnly(m_statsRecentRunIds[i]);
        b.label = stampOnly.empty() ? "-" : stampOnly;
        std::string runId = m_statsRecentRunIds[i];
        b.onClick = [this, runId] { SetStatsActiveRunId(runId); };
        m_statsRecentButtons.push_back(std::move(b));
    }

    if (!m_statsRecentButtons.empty()) {
        sf::Text recentLabel(font, "Recent run_id", 12);
        recentLabel.setFillColor(sf::Color(180, 180, 180));
        recentLabel.setPosition({pad, recentY - 16.f});
        m_statsWindow.draw(recentLabel);
        for (const auto& btn : m_statsRecentButtons) {
            btn.Draw(m_statsWindow, font, m_style);
        }
    }

    float contentTop = recentY + recentAreaH + gap;
    float leftW = std::max(300.f, (float)sz.x * 0.38f);
    float rightW = (float)sz.x - leftW - pad * 3.f;
    float contentH = (float)sz.y - contentTop - pad;

    sf::FloatRect summaryRect({pad, contentTop}, {leftW, contentH});
    sf::FloatRect graph1Rect({summaryRect.position.x + leftW + pad, contentTop},
                             {rightW, (contentH - gap) * 0.5f});
    sf::FloatRect graph2Rect({graph1Rect.position.x, graph1Rect.position.y + graph1Rect.size.y + gap},
                             {rightW, (contentH - gap) * 0.5f});

    sf::RectangleShape summaryBg;
    summaryBg.setPosition(summaryRect.position);
    summaryBg.setSize(summaryRect.size);
    summaryBg.setFillColor(m_style.panel);
    summaryBg.setOutlineColor(m_style.outline);
    summaryBg.setOutlineThickness(1.f);
    m_statsWindow.draw(summaryBg);

    auto field = [&](const std::string& name) -> std::string {
        int col = FindLeaderboardColumn(name);
        if (!m_statsActiveValid || col < 0 || col >= (int)m_statsActiveRow.size()) return {};
        return m_statsActiveRow[(size_t)col];
    };

    std::string warningLine;
    long long durationMs = 0;
    long long firstPlanMs = 0;
    long long planningMs = 0;
    long long movingMs = 0;
    bool hasDuration = TryParseInt64(field("duration_ms"), durationMs);
    bool hasFirst = TryParseInt64(field("time_to_first_plan_ms"), firstPlanMs);
    bool hasPlan = TryParseInt64(field("time_in_planning_ms"), planningMs);
    bool hasMove = TryParseInt64(field("time_in_moving_ms"), movingMs);
    std::string statusLower = ToLowerCopy(field("status"));

    if (hasDuration) {
        if (hasFirst && firstPlanMs >= 0 && durationMs < firstPlanMs) {
            warningLine = "Warning: duration_ms < time_to_first_plan_ms";
        }
        if (statusLower == "success" && hasPlan && hasMove && planningMs >= 0 && movingMs >= 0) {
            long long total = planningMs + movingMs;
            if (durationMs < total) {
                if (!warningLine.empty()) warningLine += " | ";
                warningLine += "duration_ms < time_in_planning_ms + time_in_moving_ms";
            }
        }
    }

    float kpiY = summaryRect.position.y + 6.f;
    float kpiX = summaryRect.position.x + 8.f;
    float kpiH = 36.f;
    float kpiGap = 8.f;
    float kpiW = (summaryRect.size.x - 16.f - kpiGap * 4.f) / 5.f;

    auto drawKpi = [&](float x, const std::string& label, const std::string& value) {
        sf::RectangleShape box;
        box.setPosition({x, kpiY});
        box.setSize({kpiW, kpiH});
        box.setFillColor(sf::Color(30, 30, 30, 220));
        box.setOutlineColor(m_style.outline);
        box.setOutlineThickness(1.f);
        m_statsWindow.draw(box);

        sf::Text v(font, value, 16);
        v.setFillColor(m_style.text);
        v.setPosition({x + 6.f, kpiY + 2.f});
        m_statsWindow.draw(v);

        sf::Text l(font, label, 11);
        l.setFillColor(sf::Color(180, 180, 180));
        l.setPosition({x + 6.f, kpiY + 20.f});
        m_statsWindow.draw(l);
    };

    drawKpi(kpiX + (kpiW + kpiGap) * 0.f, "Status", field("status"));
    drawKpi(kpiX + (kpiW + kpiGap) * 1.f, "Steps", FormatMaybeInt(field("steps"), false));
    drawKpi(kpiX + (kpiW + kpiGap) * 2.f, "Path cost", FormatMaybeInt(field("path_cost"), false));
    drawKpi(kpiX + (kpiW + kpiGap) * 3.f, "Opt gap", FormatMaybeFloat(field("optimality_gap"), 3, false));
    drawKpi(kpiX + (kpiW + kpiGap) * 4.f, "Expanded", FormatMaybeInt(field("expanded_nodes"), false));

    float textX = summaryRect.position.x + 8.f;
    float textY = kpiY + kpiH + 10.f;
    float lineH = 16.f;
    float groupPad = 6.f;

    if (!warningLine.empty()) {
        sf::Text warn(font, warningLine, 12);
        warn.setFillColor(sf::Color(220, 160, 140));
        warn.setPosition({textX, textY});
        m_statsWindow.draw(warn);
        textY += lineH + 6.f;
    }

    auto drawGroupBox = [&](const std::string& title,
                            const std::vector<std::pair<std::string, std::string>>& rows,
                            sf::Color bg) {
        float h = (float)rows.size() * lineH + lineH + groupPad * 2.f;
        sf::RectangleShape box;
        box.setPosition({textX - 4.f, textY - 2.f});
        box.setSize({summaryRect.size.x - 12.f, h});
        box.setFillColor(bg);
        box.setOutlineColor(m_style.outline);
        box.setOutlineThickness(1.f);
        m_statsWindow.draw(box);

        sf::Text t(font, title, 12);
        t.setFillColor(m_style.accent);
        t.setPosition({textX + 2.f, textY});
        m_statsWindow.draw(t);
        float y = textY + lineH;
        for (const auto& row : rows) {
            sf::Text r(font, row.first + ": " + row.second, 12);
            r.setFillColor(sf::Color(220, 220, 220));
            r.setPosition({textX + 2.f, y});
            m_statsWindow.draw(r);
            y += lineH;
        }
        textY += h + 8.f;
    };

    drawGroupBox("Outcome",
                 {
                     {"status", field("status")},
                     {"duration_ms", FormatMaybeInt(field("duration_ms"), false)}
                 },
                 sf::Color(24, 24, 24, 220));

    drawGroupBox("Path",
                 {
                     {"steps", FormatMaybeInt(field("steps"), false)},
                     {"path_length", FormatMaybeInt(field("path_length"), false)},
                     {"path_cost", FormatMaybeInt(field("path_cost"), false)},
                     {"shortest_path_cost", FormatMaybeInt(field("shortest_path_cost"), false)},
                     {"optimality_gap", FormatMaybeFloat(field("optimality_gap"), 3, false)}
                 },
                 sf::Color(28, 28, 28, 220));

    drawGroupBox("Search",
                 {
                     {"expanded_nodes", FormatMaybeInt(field("expanded_nodes"), false)},
                     {"replans", FormatMaybeInt(field("replans"), false)},
                     {"replan_cost", FormatMaybeInt(field("replan_cost"), false)}
                 },
                 sf::Color(24, 24, 24, 220));

    drawGroupBox("Time",
                 {
                     {"time_to_first_plan_ms", FormatMaybeInt(field("time_to_first_plan_ms"), true) + " ms"},
                     {"time_in_planning_ms", FormatMaybeInt(field("time_in_planning_ms"), true) + " ms"},
                     {"time_in_moving_ms", FormatMaybeInt(field("time_in_moving_ms"), true) + " ms"}
                 },
                 sf::Color(28, 28, 28, 220));

    drawGroupBox("Exploration",
                 {
                     {"coverage", FormatPercent(field("coverage"), 1)},
                     {"visited_unique", FormatMaybeInt(field("visited_unique"), false)},
                     {"backtracks", FormatMaybeInt(field("backtracks"), false)},
                     {"dead_end_hits", FormatMaybeInt(field("dead_end_hits"), false)}
                 },
                 sf::Color(24, 24, 24, 220));

    std::string size = field("width") + "x" + field("height");
    if (field("width").empty() || field("height").empty()) size = "-";
    drawGroupBox("Maze",
                 {
                     {"generator", field("generator")},
                     {"visibility", field("visibility")},
                     {"W,H", size},
                     {"wall_density", FormatMaybeFloat(field("maze_wall_density"), 3, false)},
                     {"avg_corridor_length", FormatMaybeFloat(field("maze_avg_corridor_length"), 3, false)},
                     {"dead_end_count", FormatMaybeInt(field("maze_dead_end_count"), false)},
                     {"loops_count", FormatMaybeInt(field("maze_loops_count"), false)}
                 },
                 sf::Color(28, 28, 28, 220));

    auto drawGraph = [&](const sf::FloatRect& rect, const std::string& title,
                         const std::string& yLabel,
                         const std::string& hintLine1,
                         const std::string& hintLine2,
                         const std::vector<float>& series) {
        sf::RectangleShape bg;
        bg.setPosition(rect.position);
        bg.setSize(rect.size);
        bg.setFillColor(m_style.bg);
        bg.setOutlineColor(m_style.outline);
        bg.setOutlineThickness(1.f);
        m_statsWindow.draw(bg);

        sf::Text label(font, title, 12);
        label.setFillColor(m_style.text);
        label.setPosition({rect.position.x + 6.f, rect.position.y + 4.f});
        m_statsWindow.draw(label);

        if (series.empty()) {
            sf::Text empty(font, "No trace data for this run.", 12);
            empty.setFillColor(sf::Color(200, 180, 160));
            empty.setPosition({rect.position.x + 6.f, rect.position.y + 26.f});
            m_statsWindow.draw(empty);
            sf::Text empty2(font, "This agent may not collect frontier sizes.", 12);
            empty2.setFillColor(sf::Color(180, 170, 160));
            empty2.setPosition({rect.position.x + 6.f, rect.position.y + 44.f});
            m_statsWindow.draw(empty2);
            return;
        }

        double minV = series[0];
        double maxV = series[0];
        double sumV = 0.0;
        for (float v : series) {
            minV = std::min(minV, (double)v);
            maxV = std::max(maxV, (double)v);
            sumV += v;
        }
        double avgV = sumV / (double)series.size();
        double maxPlot = std::max(1.0, maxV);

        std::ostringstream oss;
        oss.setf(std::ios::fixed);
        oss << std::setprecision(2)
            << "min " << minV << "  max " << maxV << "  avg " << avgV
            << "  N " << series.size();
        sf::Text statsLine(font, oss.str(), 11);
        statsLine.setFillColor(sf::Color(180, 180, 180));
        statsLine.setPosition({rect.position.x + 6.f, rect.position.y + 20.f});
        m_statsWindow.draw(statsLine);

        float topPad = 40.f;
        float bottomPad = 46.f;
        sf::FloatRect plot({rect.position.x + 32.f, rect.position.y + topPad},
                           {rect.size.x - 44.f, rect.size.y - topPad - bottomPad});
        if (plot.size.y < 20.f || plot.size.x < 20.f) return;

        const int gridLines = 4;
        for (int i = 0; i <= gridLines; ++i) {
            float t = (float)i / (float)gridLines;
            float y = plot.position.y + plot.size.y - t * plot.size.y;
            sf::VertexArray grid(sf::PrimitiveType::Lines, 2);
            grid[0].position = {plot.position.x, y};
            grid[1].position = {plot.position.x + plot.size.x, y};
            sf::Color gc(70, 70, 70, 120);
            grid[0].color = gc;
            grid[1].color = gc;
            m_statsWindow.draw(grid);
        }

        sf::VertexArray lineStrip(sf::PrimitiveType::LineStrip, series.size());
        for (size_t i = 0; i < series.size(); ++i) {
            float t = (series.size() == 1) ? 0.f : (float)i / (float)(series.size() - 1);
            float x = plot.position.x + t * plot.size.x;
            float norm = (float)(series[i] / maxPlot);
            float yPlot = plot.position.y + plot.size.y - norm * plot.size.y;
            lineStrip[i].position = {x, yPlot};
            lineStrip[i].color = m_style.accent;
        }
        m_statsWindow.draw(lineStrip);

        float xLabelY = plot.position.y + plot.size.y + 2.f;
        sf::Text xLabel(font, "tick", 11);
        xLabel.setFillColor(sf::Color(180, 180, 180));
        xLabel.setPosition({plot.position.x + plot.size.x - 24.f, xLabelY});
        m_statsWindow.draw(xLabel);

        sf::Text yText(font, yLabel, 11);
        yText.setFillColor(sf::Color(180, 180, 180));
        yText.setPosition({rect.position.x + 6.f, plot.position.y - 2.f});
        m_statsWindow.draw(yText);

        float hintY1 = rect.position.y + rect.size.y - 20.f;
        float hintY2 = rect.position.y + rect.size.y - 8.f;
        sf::Text hint1(font, hintLine1, 11);
        hint1.setFillColor(sf::Color(160, 160, 160));
        hint1.setPosition({rect.position.x + 6.f, hintY1});
        m_statsWindow.draw(hint1);
        if (!hintLine2.empty()) {
            sf::Text hint2(font, hintLine2, 11);
            hint2.setFillColor(sf::Color(160, 160, 160));
            hint2.setPosition({rect.position.x + 6.f, hintY2});
            m_statsWindow.draw(hint2);
        }
    };

    if (!m_statsTraceLoaded && !m_statsTraceMissing && m_statsActiveValid) {
        LoadStatsTrace();
    }

    drawGraph(graph1Rect,
              "Search frontier size (queue length)",
              "frontier size",
              "Estimated open-set size per tick.",
              "No trace: agent does not log frontier sizes.",
              m_statsTrace);
    drawGraph(graph2Rect,
              "Frontier activity |dfrontier|",
              "|dfrontier|",
              "Absolute change between consecutive ticks.",
              "Shows search activity bursts.",
              m_statsTraceDerived);

    if (m_statsTraceMissing) {
        sf::Text warn(font, "Trace file missing or empty.", 12);
        warn.setFillColor(sf::Color(220, 160, 160));
        warn.setPosition({graph1Rect.position.x + 6.f, graph1Rect.position.y + graph1Rect.size.y - 18.f});
        m_statsWindow.draw(warn);
    }

    if (m_statsHelpVisible) {
        sf::RectangleShape overlay;
        overlay.setPosition({pad, pad});
        overlay.setSize({(float)sz.x - pad * 2.f, (float)sz.y - pad * 2.f});
        overlay.setFillColor(sf::Color(10, 10, 10, 220));
        overlay.setOutlineColor(m_style.outline);
        overlay.setOutlineThickness(1.f);
        m_statsWindow.draw(overlay);

        std::string helpText =
            "Help\n"
            "status: SUCCESS or FAIL.\n"
            "duration_ms: total run time.\n"
            "steps: total agent steps.\n"
            "path_length: steps in final path.\n"
            "path_cost: accumulated path cost.\n"
            "shortest_path_cost: optimal path cost (Dijkstra).\n"
            "optimality_gap: path_cost / shortest_path_cost (lower is better).\n"
            "expanded_nodes: nodes expanded by search.\n"
            "replans: number of replans.\n"
            "replan_cost: steps between replans.\n"
            "time_to_first_plan_ms: time until first plan.\n"
            "time_in_planning_ms: total planning time.\n"
            "time_in_moving_ms: total moving time.\n"
            "coverage: visited_unique / free_cells.\n"
            "visited_unique: unique visited cells.\n"
            "backtracks: number of backtracks.\n"
            "dead_end_hits: times entering dead ends.\n"
            "generator: maze generator type.\n"
            "visibility: Full or Partial.\n"
            "W,H: maze size in cells.\n"
            "wall_density: wall ratio.\n"
            "avg_corridor_length: average corridor length.\n"
            "dead_end_count: total dead ends.\n"
            "loops_count: total loops.\n"
            "Graph 1: Search frontier size (open-set length per tick).\n"
            "Graph 2: Frontier activity |dfrontier| (abs change per tick).\n"
            "Empty graph: no trace data (agent did not log frontier sizes).";
        sf::Text help(font, helpText, 12);
        help.setFillColor(sf::Color(230, 230, 230));
        help.setPosition({pad + 12.f, pad + 12.f});
        m_statsWindow.draw(help);
    }

    m_statsWindow.display();
}

void App::SetStatsActiveIndex(int index) {
    RefreshLeaderboardCache();
    if (index < 0 || index >= (int)m_leaderboardRows.size()) {
        m_statsActiveValid = false;
        return;
    }
    m_statsActiveRow = m_leaderboardRows[(size_t)index];
    m_statsActiveValid = true;
    m_runSel.selected = index;
    int idxRunId = FindLeaderboardColumn("run_id");
    if (idxRunId >= 0 && idxRunId < (int)m_statsActiveRow.size()) {
        m_statsActiveRunId = m_statsActiveRow[(size_t)idxRunId];
    } else {
        m_statsActiveRunId.clear();
    }
    int idxTracePath = FindLeaderboardColumn("trace_path");
    if (idxTracePath >= 0 && idxTracePath < (int)m_statsActiveRow.size()) {
        m_statsTracePath = m_statsActiveRow[(size_t)idxTracePath];
    } else {
        m_statsTracePath.clear();
    }
    m_statsTrace.clear();
    m_statsTraceDerived.clear();
    m_statsTraceLoaded = false;
    m_statsTraceMissing = false;
    LoadStatsTrace();
}

void App::SetStatsActiveRunId(const std::string& runId) {
    RefreshLeaderboardCache();
    for (size_t i = 0; i < m_leaderboardRunIds.size(); ++i) {
        if (m_leaderboardRunIds[i] == runId) {
            SetStatsActiveIndex((int)i);
            return;
        }
    }
}

void App::LoadStatsLatest() {
    RefreshLeaderboardCache();
    if (m_leaderboardRows.empty()) return;

    int idxTimestamp = FindLeaderboardColumn("timestamp");
    int idxRunId = FindLeaderboardColumn("run_id");

    int bestIdx = -1;
    std::string bestKey;
    for (size_t i = 0; i < m_leaderboardRows.size(); ++i) {
        const auto& row = m_leaderboardRows[i];
        std::string key;
        if (idxTimestamp >= 0 && idxTimestamp < (int)row.size()) key = row[(size_t)idxTimestamp];
        if (key.empty() && idxRunId >= 0 && idxRunId < (int)row.size()) key = row[(size_t)idxRunId];
        if (key.empty()) continue;
        if (bestIdx < 0 || key > bestKey) {
            bestIdx = (int)i;
            bestKey = key;
        }
    }

    if (bestIdx >= 0) {
        SetStatsActiveIndex(bestIdx);
    } else {
        SetStatsActiveIndex((int)m_leaderboardRows.size() - 1);
    }
}

void App::LoadStatsBest() {
    RefreshLeaderboardCache();
    if (m_leaderboardRows.empty()) return;

    int idxStatus = FindLeaderboardColumn("status");
    int idxGap = FindLeaderboardColumn("optimality_gap");
    int idxCost = FindLeaderboardColumn("path_cost");

    int bestGapIdx = -1;
    double bestGap = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < m_leaderboardRows.size(); ++i) {
        const auto& row = m_leaderboardRows[i];
        if (idxStatus >= 0 && idxStatus < (int)row.size()) {
            std::string st = ToLowerCopy(TrimCopy(row[(size_t)idxStatus]));
            if (st != "success") continue;
        } else {
            continue;
        }

        if (idxGap >= 0 && idxGap < (int)row.size()) {
            const std::string& gapStr = row[(size_t)idxGap];
            if (!IsMissingValue(gapStr)) {
                double gap = 0.0;
                if (TryParseDouble(gapStr, gap) && gap < bestGap) {
                    bestGap = gap;
                    bestGapIdx = (int)i;
                }
            }
        }
    }

    if (bestGapIdx >= 0) {
        SetStatsActiveIndex(bestGapIdx);
        return;
    }

    int bestCostIdx = -1;
    double bestCost = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < m_leaderboardRows.size(); ++i) {
        const auto& row = m_leaderboardRows[i];
        if (idxStatus >= 0 && idxStatus < (int)row.size()) {
            std::string st = ToLowerCopy(TrimCopy(row[(size_t)idxStatus]));
            if (st != "success") continue;
        } else {
            continue;
        }

        if (idxCost >= 0 && idxCost < (int)row.size()) {
            double cost = 0.0;
            if (TryParseDouble(row[(size_t)idxCost], cost) && cost < bestCost) {
                bestCost = cost;
                bestCostIdx = (int)i;
            }
        }
    }

    if (bestCostIdx >= 0) {
        SetStatsActiveIndex(bestCostIdx);
        return;
    }

    LoadStatsLatest();
}

void App::LoadStatsTrace() {
    m_statsTrace.clear();
    m_statsTraceDerived.clear();
    m_statsTraceLoaded = false;
    m_statsTraceMissing = false;

    if (m_statsTracePath.empty()) {
        m_statsTraceMissing = true;
        return;
    }

    std::ifstream in(m_statsTracePath, std::ios::binary);
    if (!in) {
        m_statsTraceMissing = true;
        return;
    }
    std::string line;
    if (!std::getline(in, line)) {
        m_statsTraceMissing = true;
        return;
    }

    std::stringstream ss(line);
    std::string part;
    while (std::getline(ss, part, '|')) {
        long long v = 0;
        if (!TryParseInt64(part, v)) continue;
        m_statsTrace.push_back(static_cast<float>(v));
    }
    if (m_statsTrace.empty()) {
        m_statsTraceMissing = true;
        return;
    }

    for (size_t i = 1; i < m_statsTrace.size(); ++i) {
        float d = std::abs(m_statsTrace[i] - m_statsTrace[i - 1]);
        m_statsTraceDerived.push_back(d);
    }
    m_statsTraceLoaded = true;
}

void App::UpdateStatsSeries() {
    auto* ag = m_sim.ActiveAgent();
    if (!ag) return;

    const auto& metrics = ag->Metrics();
    if (!m_seriesActive && m_sim.IsRunning()) {
        m_expandedSeries.clear();
        m_lastExpanded = metrics.expanded_nodes;
        m_expandedSeries.push_back(static_cast<float>(m_lastExpanded));
        m_seriesActive = true;
    }

    if (m_seriesActive) {
        if (metrics.expanded_nodes != m_lastExpanded) {
            m_expandedSeries.push_back(static_cast<float>(metrics.expanded_nodes));
            m_lastExpanded = metrics.expanded_nodes;
        }
        if (!m_sim.IsRunning()) {
            m_seriesActive = false;
        }
    }
}

void App::ResetReplayState() {
    m_replayPlaying = false;
    m_replayTimer = 0.f;
    m_replayIndex = 0;
    m_replayVisitedIndex = 0;
    m_replayVisited.clear();

    const auto& trace = m_sim.ReplayTrace();
    const auto& maze = m_sim.GetMaze();
    int w = maze.Width();
    int h = maze.Height();
    if (w <= 0 || h <= 0 || trace.empty()) return;

    m_replayVisited.assign(static_cast<size_t>(w * h), 0u);
    ml::CellPos p = trace[0].pos;
    int idx = ml::ToIndex(p.x, p.y, w);
    if (idx >= 0 && idx < w * h) {
        m_replayVisited[static_cast<size_t>(idx)] = 1u;
    }
}

void App::AdvanceReplay(size_t steps) {
    if (m_sim.IsRunning()) return;
    const auto& trace = m_sim.ReplayTrace();
    if (trace.empty()) return;

    size_t target = m_replayIndex + steps;
    if (target >= trace.size()) target = trace.size() - 1;

    const auto& maze = m_sim.GetMaze();
    int w = maze.Width();
    int h = maze.Height();
    if (w <= 0 || h <= 0) return;

    if (m_replayVisited.size() != static_cast<size_t>(w * h)) {
        m_replayVisited.assign(static_cast<size_t>(w * h), 0u);
        m_replayVisitedIndex = 0;
        ml::CellPos start = trace[0].pos;
        int idx = ml::ToIndex(start.x, start.y, w);
        if (idx >= 0 && idx < w * h) {
            m_replayVisited[static_cast<size_t>(idx)] = 1u;
        }
    }

    if (target < m_replayIndex) {
        m_replayVisited.assign(static_cast<size_t>(w * h), 0u);
        m_replayVisitedIndex = 0;
        ml::CellPos start = trace[0].pos;
        int idx = ml::ToIndex(start.x, start.y, w);
        if (idx >= 0 && idx < w * h) {
            m_replayVisited[static_cast<size_t>(idx)] = 1u;
        }
    }

    for (size_t i = m_replayVisitedIndex + 1; i <= target && i < trace.size(); ++i) {
        ml::CellPos p = trace[i].pos;
        int idx = ml::ToIndex(p.x, p.y, w);
        if (idx >= 0 && idx < w * h) {
            m_replayVisited[static_cast<size_t>(idx)] = 1u;
        }
        m_replayVisitedIndex = i;
    }
    m_replayIndex = target;
}

void App::UpdateReplay(float dt) {
    if (!m_replayPlaying) return;
    const auto& trace = m_sim.ReplayTrace();
    if (trace.empty()) { m_replayPlaying = false; return; }

    m_replayTimer += dt;
    float stepTime = (m_replayFps <= 0.f) ? 0.1f : (1.0f / m_replayFps);
    while (m_replayTimer >= stepTime) {
        m_replayTimer -= stepTime;
        if (m_replayIndex + 1 >= trace.size()) {
            m_replayPlaying = false;
            break;
        }
        AdvanceReplay(1);
    }
}

void App::DrawTabUnderline(sf::RenderTarget& rt, const Button& btn) const {
    sf::RectangleShape underline;
    underline.setPosition({btn.rect.position.x + 4.f, btn.rect.position.y + btn.rect.size.y - 3.f});
    underline.setSize({btn.rect.size.x - 8.f, 2.f});
    underline.setFillColor(m_style.accent);
    rt.draw(underline);
}

void App::DrawStatsTab(sf::RenderTarget& rt, const sf::Font& font, const sf::FloatRect& rect) {
    RefreshLeaderboardCache();

    sf::FloatRect content = rect;
    const float gap = 8.f;
    if (content.size.y < 40.f) return;

    m_runSel.Draw(rt, font, m_style);

    content.position.y = m_runSel.rect.position.y + m_runSel.rect.size.y + gap;
    content.size.y = rect.size.y - (content.position.y - rect.position.y) - 4.f;

    if (m_leaderboardRows.empty()) {
        sf::Text t(font, "leaderboard.csv is empty or missing.", 13);
        t.setFillColor(sf::Color(200, 200, 200));
        t.setPosition({content.position.x + 6.f, content.position.y + 6.f});
        rt.draw(t);
        return;
    }

    int idx = std::clamp(m_runSel.selected, 0, (int)m_leaderboardRows.size() - 1);
    const auto& row = m_leaderboardRows[(size_t)idx];

    auto field = [&](const std::string& name) -> std::string {
        int col = FindLeaderboardColumn(name);
        if (col < 0 || col >= (int)row.size()) return {};
        return row[(size_t)col];
    };

    std::string status = field("status");
    std::string steps = field("steps");
    std::string visited = field("visited_unique");
    std::string expanded = field("expanded_nodes");
    std::string duration = field("duration_ms");
    std::string runId = RunIdStampOnly(field("run_id"));
    std::string agent = field("agent");
    std::string generator = field("generator");

    std::string line = "Runs: " + std::to_string(m_leaderboardRows.size());
    if (!runId.empty()) line += " | run_id: " + runId;
    line += "\nagent: " + agent + " | generator: " + generator;
    line += "\nstatus: " + status + " | steps: " + steps + " | visited: " + visited;
    line += "\nexpanded: " + expanded + " | duration_ms: " + duration;

    sf::Text t(font, line, 13);
    t.setFillColor(sf::Color(220, 220, 220));
    t.setPosition({content.position.x + 6.f, content.position.y + 6.f});
    rt.draw(t);

    float textH = 68.f;
    sf::FloatRect graphRect{{content.position.x + 6.f, content.position.y + textH},
                            {content.size.x - 12.f, content.size.y - textH - 6.f}};
    if (graphRect.size.y < 40.f) return;

    sf::RectangleShape graphBg;
    graphBg.setPosition(graphRect.position);
    graphBg.setSize(graphRect.size);
    graphBg.setFillColor(m_style.bg);
    graphBg.setOutlineColor(m_style.outline);
    graphBg.setOutlineThickness(1.f);
    rt.draw(graphBg);

    sf::Text label(font, "Polyline placeholder", 12);
    label.setFillColor(m_style.text);
    label.setPosition({graphRect.position.x + 6.f, graphRect.position.y + 4.f});
    rt.draw(label);
}

void App::DrawWorldTab(sf::RenderTarget& rt, const sf::Font& font, const sf::FloatRect& rect) {
    sf::RectangleShape mapBg;
    mapBg.setPosition(m_minimapRect.position);
    mapBg.setSize(m_minimapRect.size);
    mapBg.setFillColor(m_style.bg);
    mapBg.setOutlineColor(m_style.outline);
    mapBg.setOutlineThickness(1.f);
    rt.draw(mapBg);

    const auto& maze = m_sim.GetMaze();
    int w = maze.Width();
    int h = maze.Height();
    if (w <= 0 || h <= 0) return;

    float cellSize = std::min(m_minimapRect.size.x / (float)w, m_minimapRect.size.y / (float)h);
    if (cellSize <= 0.f) return;

    float mapW = cellSize * w;
    float mapH = cellSize * h;
    float ox = m_minimapRect.position.x + (m_minimapRect.size.x - mapW) * 0.5f;
    float oy = m_minimapRect.position.y + (m_minimapRect.size.y - mapH) * 0.5f;

    const bool partial = (m_sim.GetConfig().visibility == VisibilityMode::Partial);
    const auto* ag = m_sim.ActiveAgent();
    const std::vector<uint8_t>* visited = nullptr;
    bool useReplay = (!m_sim.IsRunning() && !m_sim.ReplayTrace().empty() && (m_replayPlaying || m_replayIndex > 0));
    if (partial) {
        if (useReplay) visited = &m_replayVisited;
        else if (ag) visited = &ag->VisitedMask();
    }

    sf::Color wallColor(40, 40, 40, 230);
    sf::Color freeColor(200, 200, 200, 230);
    sf::Color unknownColor(20, 20, 20, 220);

    sf::VertexArray tiles(sf::PrimitiveType::Triangles);
    tiles.resize(static_cast<size_t>(w * h * 6));

    size_t vi = 0;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            ml::CellPos p{x, y};
            bool valid = !m_sim.IsMaskEnabled() || m_sim.IsCellValid(p);
            sf::Color c = unknownColor;
            if (valid) {
                bool wall = maze.IsWall(p);
                if (partial) {
                    bool seen = visited && !visited->empty()
                        && (*visited)[static_cast<size_t>(ml::ToIndex(x, y, w))] != 0u;
                    c = seen ? (wall ? wallColor : freeColor) : unknownColor;
                } else {
                    c = wall ? wallColor : freeColor;
                }
            }

            float px = ox + cellSize * x;
            float py = oy + cellSize * y;
            tiles[vi + 0].position = {px, py};
            tiles[vi + 1].position = {px + cellSize, py};
            tiles[vi + 2].position = {px + cellSize, py + cellSize};
            tiles[vi + 3].position = {px, py};
            tiles[vi + 4].position = {px + cellSize, py + cellSize};
            tiles[vi + 5].position = {px, py + cellSize};
            for (size_t k = 0; k < 6; ++k) {
                tiles[vi + k].color = c;
            }
            vi += 6;
        }
    }
    rt.draw(tiles);

    ml::CellPos exit = m_sim.GetExit();
    sf::RectangleShape exitRect;
    exitRect.setSize({cellSize, cellSize});
    exitRect.setPosition({ox + exit.x * cellSize, oy + exit.y * cellSize});
    exitRect.setFillColor(sf::Color(80, 180, 80, 230));
    rt.draw(exitRect);

    ml::CellPos agentPos = ag ? ag->Position() : ml::CellPos{1,1};
    if (useReplay && !m_sim.ReplayTrace().empty()) {
        const auto& trace = m_sim.ReplayTrace();
        if (m_replayIndex < trace.size()) agentPos = trace[m_replayIndex].pos;
    }

    sf::RectangleShape agentRect;
    agentRect.setSize({cellSize, cellSize});
    agentRect.setPosition({ox + agentPos.x * cellSize, oy + agentPos.y * cellSize});
    agentRect.setFillColor(m_style.accent);
    rt.draw(agentRect);

    m_btnReplayToggle.enabled = !m_sim.IsRunning();
    m_btnReplayStep.enabled = !m_sim.IsRunning();
    m_btnReplayReset.enabled = !m_sim.IsRunning();
    m_btnReplayToggle.label = m_replayPlaying ? "Pause" : "Play";

    m_btnReplayToggle.Draw(rt, font, m_style);
    m_btnReplayStep.Draw(rt, font, m_style);
    m_btnReplayReset.Draw(rt, font, m_style);

    std::string info = "Replay: ";
    if (m_sim.ReplayTrace().empty()) info += "no trace";
    else {
        info += std::to_string(m_replayIndex + 1) + "/" + std::to_string(m_sim.ReplayTrace().size());
    }
    sf::Text t(font, info, 12);
    t.setFillColor(sf::Color(200, 200, 200));
    t.setPosition({m_minimapRect.position.x + 6.f, m_btnReplayToggle.rect.position.y - 18.f});
    rt.draw(t);
}

void App::HandlePanelEvent(const sf::Event& e) {
    if (!m_panelWindow.isOpen()) return;

    if (e.is<sf::Event::Closed>()) {
        // treat as hide
        m_panelWindow.close();
        m_panelDetached = false;
        m_panelVisible = false;
        m_btnDetachPanel.label = "Detach";
        return;
    }
    if (e.is<sf::Event::Resized>()) {
        LayoutUI();
        return;
    }

    sf::Vector2f mouse = ToF(sf::Mouse::getPosition(m_panelWindow));

    m_tabConfig.Handle(e, mouse);
    m_tabAgents.Handle(e, mouse);
    m_tabStats.Handle(e, mouse);
    m_tabWorld.Handle(e, mouse);

    if (m_activeTab == PanelTab::Config) {
        m_wStep.Handle(e, mouse);
        m_hStep.Handle(e, mouse);
        m_seedStep.Handle(e, mouse);
        m_randomSeed.Handle(e, mouse);
        m_weightedMode.Handle(e, mouse);
        bool prevEnergy = m_energyMode.value;
        m_energyMode.Handle(e, mouse);
        m_energyStartStep.Handle(e, mouse);
        m_foodCountStep.Handle(e, mouse);
        m_foodEnergyStep.Handle(e, mouse);
        if (m_energyMode.value) {
            m_foodEditMode.Handle(e, mouse);
        }
        if (m_energyMode.value != prevEnergy) {
            if (m_energyMode.value) m_visSel.selected = 0;
            else m_foodEditMode.value = false;
            RefreshAgentSelector();
        }
        bool prevCircular = m_circularMode.value;
        m_circularMode.Handle(e, mouse);
        m_radiusStep.Handle(e, mouse);
        if (m_circularMode.value != prevCircular) {
            RefreshGeneratorSelector();
        }

        int prevVis = m_visSel.selected;
        m_genSel.Handle(e, mouse);
        m_visSel.Handle(e, mouse);
        if (m_visSel.selected != prevVis) {
            RefreshAgentSelector();
        }
        m_agentSel.Handle(e, mouse);
        m_presetSel.Handle(e, mouse);
        m_btnSavePreset.Handle(e, mouse);
        m_btnLoadPreset.Handle(e, mouse);

        m_btnGenerate.Handle(e, mouse);
        m_btnStart.Handle(e, mouse);
        m_btnStep.Handle(e, mouse);
        m_btnReset.Handle(e, mouse);
        m_btnSaveCsv.Handle(e, mouse);

        m_speed.Handle(e, mouse);
    } else if (m_activeTab == PanelTab::Agents) {
        for (auto& btn : m_paramAgentButtons) {
            btn.Handle(e, mouse);
        }
        for (auto& btn : m_paramGenButtons) {
            btn.Handle(e, mouse);
        }
    } else if (m_activeTab == PanelTab::Stats) {
        m_runSel.Handle(e, mouse);
    } else if (m_activeTab == PanelTab::World) {
        m_btnReplayToggle.Handle(e, mouse);
        m_btnReplayStep.Handle(e, mouse);
        m_btnReplayReset.Handle(e, mouse);
    }

    // Header buttons
    m_btnHidePanel.Handle(e, mouse);
    m_btnDetachPanel.Handle(e, mouse);
}

void App::HandleEvent(const sf::Event& e) {
    if (e.is<sf::Event::Closed>()) {
        m_window.close();
        return;
    }

    if (e.is<sf::Event::Resized>()) {
        LayoutUI();
        // keep view stable but re-center to maze
        m_view = sf::View(sf::FloatRect({0.f, 0.f}, {(float)m_window.getSize().x, (float)m_window.getSize().y}));
        m_view.setCenter({(m_sim.GetMaze().Width() * m_renderer.TileSize()) * 0.5f,
                          (m_sim.GetMaze().Height() * m_renderer.TileSize()) * 0.5f});
        return;
    }

    // Hotkeys
    if (e.is<sf::Event::KeyPressed>()) {
        auto kp = e.getIf<sf::Event::KeyPressed>();
        if (kp) {
            if (kp->code == sf::Keyboard::Key::P) {
                m_panelVisible = !m_panelVisible;
            }
            if (kp->code == sf::Keyboard::Key::F2) {
                SetPanelDetached(!m_panelDetached);
            }
            if (kp->code == sf::Keyboard::Key::S && (kp->control)) {
                if (m_btnSaveCsv.onClick) m_btnSaveCsv.onClick();
            }
        }
    }

    sf::Vector2f mouse = ToF(sf::Mouse::getPosition(m_window));
    bool overPanel = IsMouseOverPanel(mouse, m_window.getSize());
    bool foodEditActive = m_sim.IsEnergyMode() && m_foodEditMode.value;
    bool consumedMapClick = false;

    // If panel hidden: show small button
    if (!m_panelVisible && !m_panelDetached) {
        m_btnShowPanel.Handle(e, mouse);
    }

    // Panel drag (attached)
    if (m_panelVisible && !m_panelDetached) {
        auto hdr = PanelHeaderRect(m_window.getSize(), false);
        if (e.is<sf::Event::MouseButtonPressed>()) {
            auto mb = e.getIf<sf::Event::MouseButtonPressed>();
            if (mb && mb->button == sf::Mouse::Button::Left) {
                if (hdr.contains(mouse) && !m_btnHidePanel.rect.contains(mouse) && !m_btnDetachPanel.rect.contains(mouse)) {
                    m_panelDragging = true;
                    m_panelDragOffset = mouse - m_panelPos;
                }
            }
        }
        if (e.is<sf::Event::MouseButtonReleased>()) {
            auto mb = e.getIf<sf::Event::MouseButtonReleased>();
            if (mb && mb->button == sf::Mouse::Button::Left) {
                m_panelDragging = false;
            }
        }
        if (e.is<sf::Event::MouseMoved>() && m_panelDragging) {
            auto mm = e.getIf<sf::Event::MouseMoved>();
            if (mm) {
                m_panelPos = mouse - m_panelDragOffset;
                // clamp to window
                auto ws = m_window.getSize();
                m_panelPos.x = std::clamp(m_panelPos.x, 0.f, std::max(0.f, (float)ws.x - m_panelW));
                m_panelPos.y = std::clamp(m_panelPos.y, 0.f, std::max(0.f, (float)ws.y - m_panelH));
                LayoutUI();
            }
        }
    }

    // mouse wheel zoom (only when not over panel)
    if (!overPanel && e.is<sf::Event::MouseWheelScrolled>()) {
        auto mw = e.getIf<sf::Event::MouseWheelScrolled>();
        if (mw) {
            float factor = (mw->delta > 0) ? 0.9f : 1.111111f;
            m_view.zoom(factor);
        }
    }

    if (!overPanel && e.is<sf::Event::MouseButtonPressed>()) {
        auto mb = e.getIf<sf::Event::MouseButtonPressed>();
        if (mb && foodEditActive
            && (mb->button == sf::Mouse::Button::Left || mb->button == sf::Mouse::Button::Right)) {
            bool removeOnly = (mb->button == sf::Mouse::Button::Right);
            if (mb->button == sf::Mouse::Button::Left) {
                if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::LShift)
                    || sf::Keyboard::isKeyPressed(sf::Keyboard::Key::RShift)) {
                    removeOnly = true;
                }
            }
            sf::Vector2f world = m_window.mapPixelToCoords({mb->position.x, mb->position.y}, m_view);
            ml::CellPos cell = m_renderer.WorldToCell(world, m_sim);
            m_sim.ToggleFoodAt(cell, m_foodEnergyStep.value, removeOnly, m_foodCountStep.max);
            m_foodCountStep.value = std::min(m_foodCountStep.max, m_sim.GetWorldState().FoodCount());
            if (m_sim.IsEnergyMode()) {
                m_foodBaseline = m_sim.GetWorldState().FoodCells();
                m_foodBaselineSet = true;
            }
            m_presetFood.clear();
            consumedMapClick = true;
        }
    }

    // panning with LMB drag (only when not over panel)
    if (!overPanel && !consumedMapClick && e.is<sf::Event::MouseButtonPressed>()) {
        auto mb = e.getIf<sf::Event::MouseButtonPressed>();
        if (mb && mb->button == sf::Mouse::Button::Left) {
            m_panning = true;
            m_panStartMouse = {mb->position.x, mb->position.y};
            m_panStartCenter = m_view.getCenter();
        }
    }
    if (e.is<sf::Event::MouseButtonReleased>()) {
        auto mb = e.getIf<sf::Event::MouseButtonReleased>();
        if (mb && mb->button == sf::Mouse::Button::Left) {
            m_panning = false;
        }
    }
    if (!overPanel && e.is<sf::Event::MouseMoved>() && m_panning) {
        auto mm = e.getIf<sf::Event::MouseMoved>();
        if (mm) {
            sf::Vector2i cur{mm->position.x, mm->position.y};
            sf::Vector2f delta = ToF(m_panStartMouse - cur);
            auto vs = m_view.getSize();
            auto ws = m_window.getSize();
            sf::Vector2f worldDelta{delta.x * (vs.x / (float)ws.x), delta.y * (vs.y / (float)ws.y)};
            m_view.setCenter(m_panStartCenter + worldDelta);
        }
    }

    // right click in maze => Manual target (only when not over panel)
    if (!overPanel && !consumedMapClick && e.is<sf::Event::MouseButtonPressed>()) {
        auto mb = e.getIf<sf::Event::MouseButtonPressed>();
        if (mb && mb->button == sf::Mouse::Button::Right) {
            sf::Vector2f world = m_window.mapPixelToCoords({mb->position.x, mb->position.y}, m_view);
            ml::CellPos cell = m_renderer.WorldToCell(world, m_sim);
            m_sim.ManualRightClick(cell);
        }
    }

    // UI input handling
    if (m_panelVisible && !m_panelDetached) {
        const bool configTab = (m_activeTab == PanelTab::Config);
        bool stepEditing = configTab && (m_wStep.IsEditing() || m_hStep.IsEditing() || m_seedStep.IsEditing() || m_radiusStep.IsEditing()
            || m_energyStartStep.IsEditing() || m_foodCountStep.IsEditing() || m_foodEnergyStep.IsEditing());
        if ((overPanel && configTab) || stepEditing) {
            m_wStep.Handle(e, mouse);
            m_hStep.Handle(e, mouse);
            m_seedStep.Handle(e, mouse);
            m_radiusStep.Handle(e, mouse);
            m_energyStartStep.Handle(e, mouse);
            m_foodCountStep.Handle(e, mouse);
            m_foodEnergyStep.Handle(e, mouse);
        }
        if (overPanel) {
            m_tabConfig.Handle(e, mouse);
            m_tabAgents.Handle(e, mouse);
            m_tabStats.Handle(e, mouse);
            m_tabWorld.Handle(e, mouse);

            if (configTab) {
                m_randomSeed.Handle(e, mouse);
                m_weightedMode.Handle(e, mouse);
                bool prevEnergy = m_energyMode.value;
                m_energyMode.Handle(e, mouse);
                if (m_energyMode.value) {
                    m_foodEditMode.Handle(e, mouse);
                }
                bool prevCircular = m_circularMode.value;
                m_circularMode.Handle(e, mouse);
                if (m_circularMode.value != prevCircular) {
                    RefreshGeneratorSelector();
                }
                if (m_energyMode.value != prevEnergy) {
                    if (m_energyMode.value) m_visSel.selected = 0;
                    else m_foodEditMode.value = false;
                    RefreshAgentSelector();
                }

                int prevVis = m_visSel.selected;
                m_genSel.Handle(e, mouse);
                m_visSel.Handle(e, mouse);
                if (m_visSel.selected != prevVis) {
                    RefreshAgentSelector();
                }
                m_agentSel.Handle(e, mouse);
                m_presetSel.Handle(e, mouse);
                m_btnSavePreset.Handle(e, mouse);
                m_btnLoadPreset.Handle(e, mouse);

                m_btnGenerate.Handle(e, mouse);
                m_btnStart.Handle(e, mouse);
                m_btnStep.Handle(e, mouse);
                m_btnReset.Handle(e, mouse);
                m_btnSaveCsv.Handle(e, mouse);

                m_speed.Handle(e, mouse);
            } else if (m_activeTab == PanelTab::Agents) {
                for (auto& btn : m_paramAgentButtons) {
                    btn.Handle(e, mouse);
                }
                for (auto& btn : m_paramGenButtons) {
                    btn.Handle(e, mouse);
                }
            } else if (m_activeTab == PanelTab::Stats) {
                m_runSel.Handle(e, mouse);
            } else if (m_activeTab == PanelTab::World) {
                m_btnReplayToggle.Handle(e, mouse);
                m_btnReplayStep.Handle(e, mouse);
                m_btnReplayReset.Handle(e, mouse);
            }

            // Header buttons last
            m_btnHidePanel.Handle(e, mouse);
            m_btnDetachPanel.Handle(e, mouse);
        }
    }
}

void App::DrawPanel(sf::RenderTarget& rt, const sf::Vector2u& targetSize, bool detached) {
    if (!m_panelVisible && !detached) {
        // Show a small button to reopen
        if (m_fonts.IsReady()) {
            m_btnShowPanel.Draw(rt, m_fonts.Get(), m_style);
        }
        return;
    }
    if (!m_panelVisible && detached) return;

    auto pr = PanelRect(targetSize, detached);

    // background
    sf::RectangleShape panel;
    panel.setPosition(pr.position);
    panel.setSize(pr.size);
    panel.setFillColor(m_style.panel);
    panel.setOutlineColor(m_style.outline);
    panel.setOutlineThickness(1.f);
    rt.draw(panel);

    // header bar
    sf::RectangleShape header;
    header.setPosition(pr.position);
    header.setSize({pr.size.x, m_panelHeaderH});
    header.setFillColor(sf::Color(15, 15, 15, 240));
    header.setOutlineColor(m_style.outline);
    header.setOutlineThickness(1.f);
    rt.draw(header);

    if (!m_fonts.IsReady()) return;
    const sf::Font& font = m_fonts.Get();

    // header title
    sf::Text title(font, detached ? "MazeLab Panel (Detached)" : "MazeLab Panel", 14);
    title.setFillColor(m_style.text);
    title.setPosition({pr.position.x + 10.f, pr.position.y + 6.f});
    rt.draw(title);

    // header buttons
    m_btnHidePanel.Draw(rt, font, m_style);
    m_btnDetachPanel.Draw(rt, font, m_style);

    m_tabConfig.Draw(rt, font, m_style);
    m_tabAgents.Draw(rt, font, m_style);
    m_tabStats.Draw(rt, font, m_style);
    m_tabWorld.Draw(rt, font, m_style);

    if (m_activeTab == PanelTab::Config) {
        DrawTabUnderline(rt, m_tabConfig);
    } else if (m_activeTab == PanelTab::Agents) {
        DrawTabUnderline(rt, m_tabAgents);
    } else if (m_activeTab == PanelTab::Stats) {
        DrawTabUnderline(rt, m_tabStats);
    } else {
        DrawTabUnderline(rt, m_tabWorld);
    }

    if (m_activeTab == PanelTab::Config) {
        m_wStep.Draw(rt, font, m_style);
        m_hStep.Draw(rt, font, m_style);
        m_seedStep.Draw(rt, font, m_style);
        m_randomSeed.Draw(rt, font, m_style);
        m_weightedMode.Draw(rt, font, m_style);
        m_circularMode.Draw(rt, font, m_style);
        m_radiusStep.Draw(rt, font, m_style);
        m_energyMode.Draw(rt, font, m_style);
        m_energyStartStep.Draw(rt, font, m_style);
        m_foodCountStep.Draw(rt, font, m_style);
        m_foodEnergyStep.Draw(rt, font, m_style);
        m_foodEditMode.Draw(rt, font, m_style);

        m_genSel.Draw(rt, font, m_style);
        m_visSel.Draw(rt, font, m_style);
        m_agentSel.Draw(rt, font, m_style);
        m_presetSel.Draw(rt, font, m_style);
        m_btnSavePreset.Draw(rt, font, m_style);
        m_btnLoadPreset.Draw(rt, font, m_style);

        m_btnGenerate.Draw(rt, font, m_style);
        m_btnStart.Draw(rt, font, m_style);
        m_btnStep.Draw(rt, font, m_style);
        m_btnReset.Draw(rt, font, m_style);
        m_btnSaveCsv.Draw(rt, font, m_style);

        m_speed.Draw(rt, font, m_style);

        // status + toast
        auto* ag = m_sim.ActiveAgent();
        std::string status = ag ? std::string(ToString(ag->Status())) : "N/A";
        std::string energy = m_sim.IsEnergyMode() ? std::to_string(m_sim.GetWorldState().Energy()) : "off";
        std::string line = "Agent: " + m_sim.ActiveAgentName() + " | Status: " + status +
                           "\nsteps: " + std::to_string(ag ? ag->Metrics().steps : 0) +
                           " | visited: " + std::to_string(ag ? ag->Metrics().visited_unique : 0) +
                           " | expanded: " + std::to_string(ag ? ag->Metrics().expanded_nodes : 0) +
                           "\nreplans: " + std::to_string(ag ? ag->Metrics().replans : 0) +
                           " | duration_ms: " + std::to_string(ag ? ag->Metrics().duration_ms : 0) +
                           "\nenergy: " + energy;

        if (m_sim.IsEnergyMode()) {
            std::string foodEdit = m_foodEditMode.value ? "ON" : "off";
            line += "\nFood edit: " + foodEdit;
            if (m_foodEditMode.value) {
                line += " (LMB toggle, RMB/Shift+LMB remove)";
            }
        }

        float textY = m_speed.rect.position.y + m_speed.rect.size.y + 10.f;
        sf::Text t(font, line, 13);
        t.setFillColor(sf::Color(220, 220, 220));
        t.setPosition({pr.position.x + 10.f, textY});
        rt.draw(t);

        if (m_toastTimer > 0.f && !m_toast.empty()) {
            sf::Text toast(font, m_toast, 13);
            toast.setFillColor(m_style.accent);
            toast.setPosition({pr.position.x + 10.f, textY + 48.f});
            rt.draw(toast);
        }
    } else if (m_activeTab == PanelTab::Agents) {
        sf::Text agentsLabel(font, "Agents", 13);
        agentsLabel.setFillColor(sf::Color(200, 200, 200));
        agentsLabel.setPosition(m_paramsAgentsLabelPos);
        rt.draw(agentsLabel);

        for (const auto& btn : m_paramAgentButtons) {
            btn.Draw(rt, font, m_style);
        }

        sf::Text genLabel(font, "Generators", 13);
        genLabel.setFillColor(sf::Color(200, 200, 200));
        genLabel.setPosition(m_paramsGensLabelPos);
        rt.draw(genLabel);

        for (const auto& btn : m_paramGenButtons) {
            btn.Draw(rt, font, m_style);
        }
    } else if (m_activeTab == PanelTab::Stats) {
        DrawStatsTab(rt, font, m_statsRect);
    } else {
        DrawWorldTab(rt, font, m_statsRect);
    }
}

void App::Run() {
    while (m_window.isOpen()) {
        float dt = m_frameClock.restart().asSeconds();
        if (m_toastTimer > 0.f) {
            m_toastTimer = std::max(0.f, m_toastTimer - dt);
        }

        // MAIN events (SFML 3: pollEvent() -> optional)
        while (auto ev = m_window.pollEvent()) {
            HandleEvent(*ev);
        }

        // PANEL events
        if (m_panelDetached && m_panelWindow.isOpen()) {
            while (auto ev = m_panelWindow.pollEvent()) {
                HandlePanelEvent(*ev);
            }
        }
        if (m_statsWindowOpen && m_statsWindow.isOpen()) {
            while (auto ev = m_statsWindow.pollEvent()) {
                HandleStatsEvent(*ev);
            }
        } else if (m_statsWindowOpen) {
            m_statsWindowOpen = false;
        }

        // sync speed
        m_sim.SetTicksPerFrame(m_speed.value);

        // run simulation ticks (time-based, independent from FPS)
        if (m_sim.IsRunning() && !m_sim.IsPaused()) {
            // Previously x1 roughly matched "1 tick per frame" with vsync (~60 tps).
            // Now we make it 5x slower: base 12 ticks/sec at x1.
            constexpr float baseTicksPerSecond = 12.0f;
            m_tickBudget += dt * baseTicksPerSecond * (float)m_sim.TicksPerFrame();
            int ticks = (int)std::floor(m_tickBudget);
            if (ticks > 0) {
                m_tickBudget -= (float)ticks;
                m_sim.TickMany(ticks);
            }
        } else {
            // when paused/stopped - don't accumulate
            m_tickBudget = 0.f;
        }

        UpdateStatsSeries();
        bool running = m_sim.IsRunning();
        if (running && !m_prevSimRunning) {
            ResetReplayState();
        }
        if (running) {
            m_replayPlaying = false;
        } else {
            UpdateReplay(dt);
        }
        m_prevSimRunning = running;

        // draw main
        m_window.clear(sf::Color(10, 10, 10));
        m_window.setView(m_view);
        bool partialShade = (m_visSel.selected == 1);
        m_renderer.Draw(m_window, m_sim, m_view, partialShade);

        m_window.setView(m_window.getDefaultView());
        if (!m_panelDetached) {
            DrawPanel(m_window, m_window.getSize(), false);
        } else {
            // even when detached, keep a small show button if the panel is hidden
            if (!m_panelVisible && m_fonts.IsReady()) {
                m_btnShowPanel.Draw(m_window, m_fonts.Get(), m_style);
            }
        }
        m_window.display();

        // draw detached panel window
        if (m_panelDetached && m_panelWindow.isOpen()) {
            m_panelWindow.clear(sf::Color(10, 10, 10));
            m_panelWindow.setView(m_panelWindow.getDefaultView());
            DrawPanel(m_panelWindow, m_panelWindow.getSize(), true);
            m_panelWindow.display();
        }
        if (m_statsWindowOpen && m_statsWindow.isOpen()) {
            DrawStatsWindow();
        }
    }

    if (m_panelWindow.isOpen()) m_panelWindow.close();
    if (m_statsWindow.isOpen()) m_statsWindow.close();
}

} // namespace ml::ui
