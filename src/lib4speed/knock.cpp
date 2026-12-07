#include "knock.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace {

constexpr double kSinePerTurn = 6.283184714;   // [0x54b6b0], slightly less than 2 pi

/* the game multiplies row vectors (v * R); these return R transposed for glm's column vectors */
glm::mat3 aboutY(double turns)   // sub_4dfde0
{
    const float s = float(std::sin(turns * kSinePerTurn)), c = float(std::cos(turns * kSinePerTurn));
    return glm::mat3(glm::vec3(c, 0.f, -s), glm::vec3(0.f, 1.f, 0.f), glm::vec3(s, 0.f, c));
}
glm::mat3 aboutX(double turns)   // sub_4dfd80
{
    const float s = float(std::sin(turns * kSinePerTurn)), c = float(std::cos(turns * kSinePerTurn));
    return glm::mat3(glm::vec3(1.f, 0.f, 0.f), glm::vec3(0.f, c, s), glm::vec3(0.f, -s, c));
}
glm::mat3 fromQuaternion(const glm::vec4& q)   // sub_4b7590 (the blended quaternion is not normalised)
{
    const float x = q.x, y = q.y, z = q.z, w = q.w, x2 = 2.f * x, y2 = 2.f * y, z2 = 2.f * z;
    return glm::mat3(glm::vec3(1.f - y * y2 - z * z2, x * y2 + w * z2, x * z2 - w * y2),
                     glm::vec3(x * y2 - w * z2, 1.f - x * x2 - z * z2, y * z2 + w * x2),
                     glm::vec3(x * z2 + w * y2, y * z2 - w * x2, 1.f - x * x2 - y * y2));
}

} // namespace

bool KnockAnimation::load(const std::string& trackDirectory)
{
    std::filesystem::path dir(trackDirectory);
    if (dir.filename().empty())
        dir = dir.parent_path();
    std::string name = dir.filename().string();   // trkNNN
    if (name.size() < 3)
        return false;
    const std::string number = name.substr(name.size() - 3);
    if (!std::isdigit(static_cast<unsigned char>(number[0])))
        return false;
    char prefix[8];
    std::snprintf(prefix, sizeof(prefix), "tr%02d", std::stoi(number) % 100);
    bool all = true;
    for (int i = 0; i < 2; ++i)
    {
        std::ifstream in(dir / (std::string(prefix) + (i ? "03.can" : "02.can")), std::ios::binary);
        const std::vector<char> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        Track t;
        uint16_t count = 0, delay = 0;
        if (d.size() >= 8) { std::memcpy(&count, d.data() + 4, 2); std::memcpy(&delay, d.data() + 6, 2); }
        t.delay = delay >= 1 && delay <= 400 ? delay : 6;
        for (size_t k = 0; k < count && 8 + 20 * (k + 1) <= d.size(); ++k)
        {
            int32_t p[3];
            int16_t q[4];
            std::memcpy(p, d.data() + 8 + 20 * k, 12);
            std::memcpy(q, d.data() + 8 + 20 * k + 12, 8);
            t.keys.push_back({glm::vec3(float(p[0]), float(p[1]), float(p[2])) * (1.f / 65536.f),
                              glm::vec4(float(q[0]), float(q[1]), float(q[2]), float(q[3])) * (1.f / 16384.f)});
        }
        all = all && t.keys.size() >= 2;
        m_tracks[i] = std::move(t);
    }
    return all;
}

glm::mat4 KnockAnimation::matrix(int variant, int heading, int orient, int time, const glm::vec3& pivot) const
{
    const Track& t = m_tracks[variant == 3 ? 1 : 0];
    if (t.keys.size() < 2)
        return glm::mat4(1.f);
    const int spans = int(t.keys.size()) - 1, segment = std::max(time, 0) / t.delay;
    glm::mat3 r;
    glm::vec3 shift(0.f);
    if (segment >= spans)
        // played to the end: the object lies flat in the direction of the hit (sub_41d5a0)
        r = aboutY(double(heading * 256) / 65536.0) * aboutX(0.25) * aboutY(-double(orient * 256) / 65536.0);
    else
    {
        const Key &a = t.keys[size_t(segment)], &b = t.keys[size_t(segment) + 1];
        const float f = float(std::max(time, 0) % t.delay) / float(t.delay), part = float(segment) / float(spans);
        shift = a.pos * (1.f - f) + b.pos * f;
        const double turn = -(double(heading * 256) / 65536.0 * double(1.f - part) + double(orient * 256) / 65536.0 * double(part));
        // sub_41d510 forgets to scale the heading of its last factor: it is a whole number of turns (nearly no rotation)
        r = aboutY(double(heading * 256)) * fromQuaternion(a.q * (1.f - f) + b.q * f) * aboutY(turn);
    }
    const glm::mat4 mirror = glm::scale(glm::mat4(1.f), glm::vec3(-1.f, 1.f, 1.f));   // game <-> viewer coordinates
    const glm::vec3 moved = pivot + glm::vec3(-shift.x, shift.y, shift.z);
    return glm::translate(glm::mat4(1.f), moved) * mirror * glm::mat4(r) * mirror * glm::translate(glm::mat4(1.f), -pivot);
}
