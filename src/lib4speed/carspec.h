/* lib4speed: NFS III car data from carp.txt (the "name(index)" / value line pairs of the car archive). Own parser: LibOpenNFS' CarpFile only reads it partly. */
#pragma once
#include <map>
#include <string>
#include <vector>

namespace lib4speed {

struct CarSpec {
    double mass = 1500;                         // kg (2)
    int gearCount = 8;                          // reverse + neutral + forward gears (3)
    std::vector<double> gearRatio;              // (8): [0] reverse, [1] neutral, [2..] forward
    std::vector<double> velocityToRpm;          // (7): engine rpm per m/s of car speed in that gear (= gear * final * 60 / (2 pi r), verified on the Corvette)
    std::vector<double> gearEfficiency;         // (9)
    std::vector<double> torqueCurve;            // (10): Nm in 256 rpm steps starting at 0
    double finalGear = 3.4;                     // (11)
    double minRpm = 900, redlineRpm = 6000;     // (12), (13)
    double maxSpeed = 78;                       // m/s (14)
    double frontDriveRatio = 0;                 // (16): 0 = rear wheel drive, 1 = front wheel drive
    double brakeDecel = 10;                     // m/s^2 (18)
    double brakeBiasFront = 0.55;               // (19)
    double wheelBase = 2.6;                     // m (24)
    double frontGripBias = 0.5;                 // (25): used as the static front weight fraction
    double lateralGripMultiplier = 3.3;         // (30)
    double downforce = 0;                       // (31)
    double gasOffFactor = 0.3;                  // (32): engine braking
    double turningCircleRadius = 6.1;           // m (34)
    double frontTire[3] = {245, 45, 17};        // width mm, aspect %, rim inch (35)
    double rearTire[3] = {275, 40, 18};         // (36)
    double halfSize[3] = {1.18325889, 0.668848336, 2.40644169};   // half sizes of the body box (car+0x114..0x11c): car.fce offset 0x28; the defaults are the Corvette's
    int shiftDelayTicks = 6;                    // (4)
    bool abs = true;                            // (17)

    double frontWheelRadius() const { return frontTire[2] * 0.0254 * 0.5 + frontTire[0] * 0.001 * frontTire[1] * 0.01; }
    double rearWheelRadius() const { return rearTire[2] * 0.0254 * 0.5 + rearTire[0] * 0.001 * rearTire[1] * 0.01; }
    double torqueAt(double rpm) const;          // linear interpolation of the torque curve
    std::map<int, std::vector<double>> raw;     // every field by its index, for what is not used yet
};

bool loadCarSpec(const std::string& path, CarSpec& spec, std::string& error);

} // namespace lib4speed
