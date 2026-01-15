# MazePathfinder

MazePathfinder — компактный визуальный симулятор генерации и прохождения лабиринтов на C++/SFML для экспериментов с генераторами, агентами(с алгоритмами прохождения) и метриками.  

Зависимости для сборки:
- C++ workload.
- CMake.
- vcpkg (x64-windows).
- SFML 3.0.2 (window/graphics/audio/network) через vcpkg.

Краткие возможности:
- Генерация лабиринтов (DFS, Prim, Cellular Automata, Kruskal).
- Режимы видимости Full и Partial.
- Набор агентов: BFS, A*, Right-hand, Frontier Explorer, Manual, Energy BFS, Energy A*.
- Круговые лабиринты.
- Energy/Food режим.
- Метрики и запись результатов в `leaderboard.csv`, trace-файлы в `traces/`.
- импорт и экспорт пресетов.
