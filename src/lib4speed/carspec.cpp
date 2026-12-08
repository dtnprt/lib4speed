#include "carspec.h"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace lib4speed {

double CarSpec::torqueAt(double rpm) const
{
    if (torqueCurve.empty())
        return 0;
    const double x = std::max(0.0, rpm) / 256.0;
    const size_t i = size_t(x);
    if (i + 1 >= torqueCurve.size())
        return torqueCurve.back();
    const double f = x - double(i);
    return torqueCurve[i] * (1 - f) + torqueCurve[i + 1] * f;
}

static std::vector<double> numbers(const std::string& line)
{
    std::vector<double> v;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ','))
    {
        char* end = nullptr;
        const double x = std::strtod(item.c_str(), &end);
        if (end != item.c_str())
            v.push_back(x);
    }
    return v;
}

bool loadCarSpec(const std::string& path, CarSpec& spec, std::string& error)
{
    std::ifstream in(path);
    if (!in)
    {
        error = "cannot open " + path;
        return false;
    }
    std::string line, name;
    int key = -1;
    while (std::getline(in, line))
    {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
            line.pop_back();
        if (line.empty())
            continue;
        if (key < 0)
        {
            // header line "text(index)"
            const size_t open = line.rfind('(');
            if (open != std::string::npos && line.back() == ')')
                key = std::atoi(line.c_str() + open + 1);
        }
        else
        {
            spec.raw[key] = numbers(line);
            key = -1;
        }
    }
    const auto get = [&](int k) -> const std::vector<double>* {
        const auto it = spec.raw.find(k);
        return it == spec.raw.end() || it->second.empty() ? nullptr : &it->second;
    };
    const auto one = [&](int k, double& out) { if (const auto* v = get(k)) out = (*v)[0]; };
    one(2, spec.mass);
    if (const auto* v = get(3)) spec.gearCount = int((*v)[0]);
    if (const auto* v = get(4)) spec.shiftDelayTicks = int((*v)[0]);
    if (const auto* v = get(8)) spec.gearRatio = *v;
    if (const auto* v = get(7)) spec.velocityToRpm = *v;
    if (const auto* v = get(9)) spec.gearEfficiency = *v;
    if (const auto* v = get(10)) spec.torqueCurve = *v;
    one(11, spec.finalGear);
    one(12, spec.minRpm);
    one(13, spec.redlineRpm);
    one(14, spec.maxSpeed);
    one(16, spec.frontDriveRatio);
    if (const auto* v = get(17)) spec.abs = (*v)[0] != 0;
    one(18, spec.brakeDecel);
    one(19, spec.brakeBiasFront);
    one(24, spec.wheelBase);
    one(25, spec.frontGripBias);
    one(30, spec.lateralGripMultiplier);
    one(31, spec.downforce);
    one(32, spec.gasOffFactor);
    one(34, spec.turningCircleRadius);
    if (const auto* v = get(35); v && v->size() >= 3) for (int i = 0; i < 3; ++i) spec.frontTire[i] = (*v)[size_t(i)];
    if (const auto* v = get(36); v && v->size() >= 3) for (int i = 0; i < 3; ++i) spec.rearTire[i] = (*v)[size_t(i)];
    if (spec.torqueCurve.empty() || spec.gearRatio.size() < 3 || spec.velocityToRpm.size() < 3)
    {
        error = "carp.txt lacks the engine/gear tables";
        return false;
    }
    // the body box: three floats in the model header, next to carp.txt (NFS III and NFS4 models)
    if (std::ifstream fce{path.substr(0, path.find_last_of("/\\") + 1) + "car.fce", std::ios::binary})
    {
        float half[3];
        uint32_t version = 0;
        fce.read(reinterpret_cast<char*>(&version), 4);
        const std::streamoff at = version == 0x101014 ? 0x4c : 0x28;   // NFS4 FCE (version 0x101014): model half size at 0x4c (equals car+0x90 of the original); NFS III: 0x28
        if (fce.seekg(at) && fce.read(reinterpret_cast<char*>(half), sizeof(half)) && half[0] > 0.3f && half[0] < 3.f && half[2] > 0.5f && half[2] < 8.f)
            for (int i = 0; i < 3; ++i) spec.halfSize[i] = double(half[i]);
    }
    return true;
}

} // namespace lib4speed
