#pragma once
#include "microtrack/kalman_filter.hpp"


namespace microtrack{
    enum class TrackState {Pending, Confirmed, Deleted};
class Track{
public:
    Track(int id, float init_x, float init_y, int min_hits=3, int max_age=5);
    void predict(float dt);
    void update(float meas_x, float meas_y);
    void mark_missed();

    int id() const {return id_;}
    TrackState status() const {return status_;}
    bool is_confirmed() const {return status_==TrackState::Confirmed;}
    bool is_deleted() const {return status_==TrackState::Deleted;}
    int age() const {return age_;}
    int hits() const {return hits_;}
    int time_since_update() const {return time_since_update_;}

    float x() const {return kf_.x();}
    float y() const {return kf_.y();}
    float vx() const {return kf_.vx();}
    float vy() const {return kf_.vy();}
    const KalmanFilter& filter() const {return kf_;}

private:
    KalmanFilter kf_;
    int id_;
    int age_;
    int hits_;
    int time_since_update_;
    int min_hits_;
    int max_age_;
    TrackState status_;
};

}