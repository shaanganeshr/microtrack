#pragma once
#include "microtrack/track.hpp"
#include <vector>

namespace microtrack{

struct Detection{float x; float y;};

class Tracker{
public:
    Tracker(float dist_threshold, int min_hits, int max_age);

    std::vector<Track> update(const std::vector<Detection>& detections, float dt);
private:
    float dist_threshold_;
    int min_hits_;
    int max_age_;
    int next_id_;
    std::vector<Track> tracks_;
};

}