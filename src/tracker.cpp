#include "microtrack/tracker.hpp"
#include "microtrack/hungarian.hpp"

#include <cmath>
#include <vector>
#include <algorithm>

namespace microtrack{

Tracker::Tracker(float dist_threshold, int min_hits, int max_age)
    :dist_threshold_(dist_threshold),
    min_hits_(min_hits),
    max_age_(max_age),
    next_id_(1){}

std::vector<Track> Tracker::update(const std::vector<Detection>& detections, float dt){
    //Predict all the track
    for(Track& track:tracks_){
        track.predict(dt);
    }

    //Build cost matrix and assign tracks to their detections
    std::vector<bool> matched_detection(detections.size(), false);
    if(!tracks_.empty() && !detections.empty()){
        const std::size_t ntracks=tracks_.size();
        const std::size_t ndetections=detections.size();
        std::vector<std::vector<float>> cost_matrix(ntracks, std::vector<float>(ndetections, 0.0f));

        for(std::size_t i=0; i<ntracks; i++){
            const float tx=tracks_[i].x();
            const float ty=tracks_[i].y();
            for(std::size_t j=0; j<ndetections; j++){
                const float dx=tx-detections[j].x;
                const float dy=ty-detections[j].y;
                cost_matrix[i][j]=std::sqrt((dx*dx+dy*dy));
            }
        }
        const auto assignment=hungarian_solve(cost_matrix);
        
        //Only choose detections with proper distance threshold and update the array
        for(std::size_t i=0; i<ntracks; i++){
            const int detection_idx=assignment[i];
            if(detection_idx!=-1 && cost_matrix[i][static_cast<std::size_t>(detection_idx)]<=dist_threshold_){
                const auto& det=detections[static_cast<std::size_t>(detection_idx)];
                tracks_[i].update(det.x, det.y);
                matched_detection[static_cast<std::size_t>(detection_idx)]=true;
            }else{
                tracks_[i].mark_missed();
            }
        }
    }else{
        for(Track& track:tracks_){
            track.mark_missed();
        }
    }

    //New tracks for detected but not matched
    for(std::size_t i=0; i<detections.size(); i++){
        if(!matched_detection[i]){
            tracks_.emplace_back(next_id_++, detections[i].x, detections[i].y, min_hits_, max_age_);
        }
    }

    //Delete TrackState::deleted tracks
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(), [](const Track& t){
            return t.status()==TrackState::Deleted;
        }),
        tracks_.end()
    );

    //Return confirmed
    std::vector<Track> confirmed;
    for(const Track& t:tracks_){
        if(t.status()==TrackState::Confirmed) confirmed.push_back(t);
    }

    return confirmed;
}

}