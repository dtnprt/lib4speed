#include "hud.h"

#include <cmath>
#include <cstdio>

namespace lib4speed {

namespace {

std::string fmtTime(float t)
{
    if (t < 0.f) return "-:--.--";
    const int m = int(t / 60.f);
    char b[32];
    std::snprintf(b, sizeof(b), "%d:%05.2f", m, double(t - 60.f * float(m)));
    return b;
}

// the data skin: plain numbers
class DataHudSkin : public HudSkin {
public:
    const char* name() const override { return "data"; }
    std::vector<TextPanel> build(const HudData& d, int w, int) const override
    {
        const int big = std::max(2, w / 640);
        std::vector<TextPanel> out;
        char b[96];
        {   // speed / gear / rpm, bottom right
            TextPanel p;
            p.anchor = TextPanel::BottomRight; p.scale = big + 1; p.background = 0.5f; p.colour[0] = 1.f; p.colour[1] = 0.95f; p.colour[2] = 0.6f;
            std::snprintf(b, sizeof(b), "%4.0f km/h", double(d.speedKmh)); p.lines.emplace_back(b);
            const char* g = d.gear < 0 ? "R" : d.gear == 0 ? "N" : nullptr;
            if (g) std::snprintf(b, sizeof(b), "gear %s", g); else std::snprintf(b, sizeof(b), "gear %d", d.gear);
            p.lines.emplace_back(b);
            // an rpm bar of 20 cells
            const int cells = 20;
            const float f = d.rpmRedline > 0 ? std::fmax(0.f, std::fmin(1.f, d.rpm / d.rpmRedline)) : 0.f;
            std::string bar = "[";
            for (int i = 0; i < cells; ++i) bar += (float(i) < f * float(cells)) ? '#' : '.';
            bar += "]";
            p.lines.push_back(bar);
            std::snprintf(b, sizeof(b), "%5.0f rpm", double(d.rpm)); p.lines.emplace_back(b);
            out.push_back(p);
        }
        {   // race info, top left
            TextPanel p;
            p.anchor = TextPanel::TopLeft; p.scale = big; p.background = 0.4f;
            std::snprintf(b, sizeof(b), "POS %d/%d", d.position, d.racers); p.lines.emplace_back(b);
            std::snprintf(b, sizeof(b), "LAP %d/%d", d.lap, d.laps); p.lines.emplace_back(b);
            out.push_back(p);
        }
        {   // times, top centre
            TextPanel p;
            p.anchor = TextPanel::TopCentre; p.scale = big; p.background = 0.4f;
            p.lines.push_back(fmtTime(d.lapTime));
            std::snprintf(b, sizeof(b), "best %s", fmtTime(d.bestLap).c_str()); p.lines.emplace_back(b);
            out.push_back(p);
        }
        if (d.tickets >= 0)
        {   // the original's RacerTickets box (top right)
            TextPanel p;
            p.anchor = TextPanel::TopRight; p.scale = big; p.background = 0.4f;
            std::snprintf(b, sizeof(b), "TICKETS %d", d.tickets); p.lines.emplace_back(b);
            out.push_back(p);
        }
        if (!d.banner.empty())
        {
            TextPanel p;
            p.anchor = TextPanel::Centre; p.scale = big * 3; p.background = 0.4f; p.colour[0] = 1.f; p.colour[1] = 0.3f; p.colour[2] = 0.2f;
            p.lines.push_back(d.banner);
            out.push_back(p);
        }
        if (!d.message.empty())
        {
            TextPanel p;
            p.anchor = TextPanel::BottomCentre; p.scale = big; p.background = 0.5f; p.colour[0] = 1.f; p.colour[1] = 0.4f; p.colour[2] = 0.3f;
            p.lines.push_back(d.message);
            out.push_back(p);
        }
        return out;
    }
};

} // namespace

std::vector<std::unique_ptr<HudSkin>> createHudSkins()
{
    std::vector<std::unique_ptr<HudSkin>> s;
    s.push_back(std::make_unique<DataHudSkin>());
    return s;
}

} // namespace lib4speed
