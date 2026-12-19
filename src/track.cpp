#include "microtrack/track.hpp"

namespace microtrack{

Track::Track(int id, float init_x, float init_y, int min_hits, int max_age)
    :kf_(init_x, init_y),
    id_(id),
    age_(1),
    hits_(1),
    time_since_update_(0),
    min_hits_(min_hits),
    max_age_(max_age),
    status_(min_hits<=1 ? TrackState::Confirmed : TrackState::Pending)
{}

void Track::predict(float dt){
    kf_.predict(dt);
    
    age_++;
    time_since_update_++;
}
 
void Track::mark_missed(){
    if(status_==TrackState::Pending){
        status_=TrackState::Deleted;
    }else if(status_==TrackState::Confirmed && time_since_update_>max_age_){
        status_=TrackState::Deleted;
    }
}

void Track::update(float meas_x, float meas_y){
    kf_.update(meas_x, meas_y);

    hits_++;
    time_since_update_=0;

    if(status_==TrackState::Pending && hits_>=min_hits_){
        status_=TrackState::Confirmed;
    }
}

}