#pragma once
#include <vector>
#include <algorithm>
#include "core/Types.h"

namespace ml {

class MaskGrid {
public:
    void Resize(int w, int h) {
        m_w = std::max(0, w);
        m_h = std::max(0, h);
        m_valid.assign(static_cast<size_t>(m_w * m_h), 1u);
    }

    void SetEnabled(bool enabled) { m_enabled = enabled; }
    bool Enabled() const noexcept { return m_enabled; }

    int Width() const noexcept { return m_w; }
    int Height() const noexcept { return m_h; }

    bool InBounds(CellPos p) const noexcept {
        return p.x >= 0 && p.y >= 0 && p.x < m_w && p.y < m_h;
    }

    bool IsValid(CellPos p) const noexcept {
        if (!InBounds(p)) return false;
        if (!m_enabled) return true;
        return m_valid[static_cast<size_t>(ToIndex(p.x, p.y, m_w))] != 0u;
    }

    void SetValid(CellPos p, bool valid) {
        if (!InBounds(p)) return;
        m_valid[static_cast<size_t>(ToIndex(p.x, p.y, m_w))] = valid ? 1u : 0u;
    }

    void Fill(bool valid) {
        std::fill(m_valid.begin(), m_valid.end(), valid ? 1u : 0u);
    }

    const std::vector<uint8_t>& Raw() const noexcept { return m_valid; }

private:
    int m_w{0};
    int m_h{0};
    bool m_enabled{false};
    std::vector<uint8_t> m_valid;
};

} // namespace ml
