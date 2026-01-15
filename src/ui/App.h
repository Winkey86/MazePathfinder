#pragma once
#include <SFML/Graphics.hpp>
#include <filesystem>
#include "sim/Simulation.h"
#include "ui/Widgets.h"
#include "ui/Renderer.h"

namespace ml::ui {

class App {
public:
    App();
    void Run();

private:
    enum class PanelTab { Config, Agents, Stats, World };

    void HandleEvent(const sf::Event& e);
    void HandlePanelEvent(const sf::Event& e);
    void LayoutUI();
    void LayoutUIForTarget(const sf::Vector2u& targetSize, bool detached);
    void DrawPanel(sf::RenderTarget& rt, const sf::Vector2u& targetSize, bool detached);
    sf::FloatRect PanelRect(const sf::Vector2u& targetSize, bool detached) const;
    sf::FloatRect PanelHeaderRect(const sf::Vector2u& targetSize, bool detached) const;
    bool IsMouseOverPanel(const sf::Vector2f& mouse, const sf::Vector2u& targetSize) const;
    void SetPanelDetached(bool detached);
    void SyncUIToSim();
    void SyncSimToUI();
    void RefreshAgentSelector();
    void RefreshGeneratorSelector();
    void RefreshPresetSelector();
    std::string SelectedPresetPath() const;
    bool SavePresetToPath(const std::string& path, const SimConfig& cfg) const;
    bool LoadPresetFromPath(const std::string& path,
                            SimConfig& cfg,
                            std::vector<FoodCell>& outFood) const;
    void RefreshLeaderboardCache();
    int FindLeaderboardColumn(const std::string& name) const;
    void OpenStatsWindow();
    void HandleStatsEvent(const sf::Event& e);
    void DrawStatsWindow();
    void SetStatsActiveIndex(int index);
    void SetStatsActiveRunId(const std::string& runId);
    void LoadStatsLatest();
    void LoadStatsBest();
    void LoadStatsTrace();
    void UpdateStatsSeries();
    void ResetReplayState();
    void UpdateReplay(float dt);
    void AdvanceReplay(size_t steps);
    void DrawStatsTab(sf::RenderTarget& rt, const sf::Font& font, const sf::FloatRect& rect);
    void DrawWorldTab(sf::RenderTarget& rt, const sf::Font& font, const sf::FloatRect& rect);
    void DrawTabUnderline(sf::RenderTarget& rt, const Button& btn) const;

    sf::RenderWindow m_window;
    sf::View m_view;

    FontCache m_fonts;
    Style m_style;
    Renderer m_renderer;

    Simulation m_sim;

    // UI elements
    StepperInt m_wStep;
    StepperInt m_hStep;
    StepperInt m_seedStep;
    Toggle m_randomSeed;
    Toggle m_weightedMode;
    Toggle m_circularMode;
    Toggle m_energyMode;
    StepperInt m_radiusStep;
    StepperInt m_energyStartStep;
    StepperInt m_foodCountStep;
    StepperInt m_foodEnergyStep;
    Toggle m_foodEditMode;

    CycleSelector m_genSel;
    CycleSelector m_visSel;
    CycleSelector m_agentSel;
    CycleSelector m_presetSel;
    CycleSelector m_runSel;

    // maps m_agentSel.selected -> SimConfig.agentIndex
    std::vector<int> m_agentIds;
    std::vector<int> m_genIds;
    std::vector<std::string> m_presetPaths;

    Button m_btnGenerate;
    Button m_btnStart;
    Button m_btnStep;
    Button m_btnReset;
    Button m_btnSavePreset;
    Button m_btnLoadPreset;

    SliderInt m_speed;

    Button m_btnSaveCsv;
    Button m_btnHidePanel;
    Button m_btnDetachPanel;
    Button m_btnShowPanel;

    Button m_tabConfig;
    Button m_tabAgents;
    Button m_tabStats;
    Button m_tabWorld;
    PanelTab m_activeTab{PanelTab::Config};

    sf::FloatRect m_statsRect;
    sf::FloatRect m_minimapRect;

    std::vector<Button> m_paramAgentButtons;
    std::vector<int> m_paramAgentIds;
    std::vector<Button> m_paramGenButtons;
    std::vector<int> m_paramGenIds;
    sf::Vector2f m_paramsAgentsLabelPos{};
    sf::Vector2f m_paramsGensLabelPos{};

    std::vector<std::string> m_leaderboardHeader;
    std::vector<std::vector<std::string>> m_leaderboardRows;
    std::vector<std::string> m_leaderboardRowLabels;
    std::vector<std::string> m_leaderboardRunIds;
    std::filesystem::file_time_type m_leaderboardMtime{};
    bool m_leaderboardLoaded{false};

    sf::RenderWindow m_statsWindow;
    bool m_statsWindowOpen{false};
    Button m_btnStatsLoadLatest;
    Button m_btnStatsLoadBest;
    Button m_btnStatsLoadById;
    Button m_btnStatsHelp;
    std::string m_statsActiveRunId;
    std::vector<std::string> m_statsActiveRow;
    bool m_statsActiveValid{false};
    std::string m_statsTracePath;
    std::vector<float> m_statsTrace;
    std::vector<float> m_statsTraceDerived;
    bool m_statsTraceLoaded{false};
    bool m_statsTraceMissing{false};
    std::vector<Button> m_statsRecentButtons;
    std::vector<std::string> m_statsRecentRunIds;
    bool m_statsHelpVisible{false};

    std::vector<float> m_expandedSeries;
    int m_lastExpanded{0};
    bool m_seriesActive{false};

    Button m_btnReplayToggle;
    Button m_btnReplayStep;
    Button m_btnReplayReset;
    bool m_replayPlaying{false};
    float m_replayTimer{0.f};
    float m_replayFps{12.f};
    size_t m_replayIndex{0};
    size_t m_replayVisitedIndex{0};
    std::vector<uint8_t> m_replayVisited;
    bool m_prevSimRunning{false};
    std::vector<FoodCell> m_foodBaseline;
    bool m_foodBaselineSet{false};
    std::vector<FoodCell> m_presetFood;

    // camera
    bool m_panning{false};
    sf::Vector2i m_panStartMouse{};
    sf::Vector2f m_panStartCenter{};

    // panel (left by default)
    bool m_panelVisible{true};
    bool m_panelDetached{false};
    sf::RenderWindow m_panelWindow;

    sf::Vector2f m_panelPos{10.f, 60.f};
    float m_panelW{360.f};
    float m_panelH{960.f};
    float m_panelHeaderH{28.f};

    bool m_panelDragging{false};
    sf::Vector2f m_panelDragOffset{};

    // small toast ("Saved")
    std::string m_toast;
    float m_toastTimer{0.f};
    sf::Clock m_frameClock;

    // time-based ticking (keeps speed independent from FPS)
    float m_tickBudget{0.f};
};

} // namespace ml::ui
