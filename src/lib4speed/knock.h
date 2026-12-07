#pragma once

/* what the player sees of an object knocked over (record type 2): the original's drawing, 41ca40 with sub_40f940 / 41d510 / 41d5a0 */
#include <glm/glm.hpp>

#include <string>
#include <vector>

class KnockAnimation {
public:
    /* gamedata/tracks/trkNNN/trNN02.can (slow hit) and trNN03.can (fast hit): u32, u16 keyframes, u16 time per keyframe, then {i32 position[3] (16.16), i16 quaternion x y z w (2.14)} */
    bool load(const std::string& trackDirectory);
    /* the object-space transform (viewer coordinates, about the object's reference point `pivot`) `time` units of the game counter (64 per second) after the hit;
     * variant 2 / 3, heading = the car's direction at the hit (256 per turn), orient = the object's own direction */
    glm::mat4 matrix(int variant, int heading, int orient, int time, const glm::vec3& pivot) const;

private:
    struct Key { glm::vec3 pos; glm::vec4 q; };
    struct Track { int delay = 6; std::vector<Key> keys; };
    Track m_tracks[2];
};
