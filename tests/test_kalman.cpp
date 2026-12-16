#include "microtrack/kalman_filter.hpp"
#include <cassert>
#include <cmath>

int main(){
    microtrack::KalmanFilter kf(0.0f, 0.0f);

    const float initial_posvar=kf.covariance()(0, 0);
    const float initial_velvar=kf.covariance()(2, 2);

    const float initial_velx=10.0f;
    const float initial_vely=5.0f;
    const float dt=1.0f;

    for(int steps=1; steps<=20; steps++){
        const float noise=(steps%2==0)?0.2f:-0.2f;
        const float meas_x=initial_velx*steps*dt+noise;
        const float meas_y=initial_vely*steps*dt+noise;

        kf.predict(dt);
        kf.update(meas_x, meas_y);
    }

    assert(std::fabs(kf.vx()-initial_velx)<0.5f);
    assert(std::fabs(kf.vy()-initial_vely)<0.5f);
    assert(std::fabs(kf.x()-200.0f)<1.0f);
    assert(std::fabs(kf.y()-100.f)<1.0f);
    assert(kf.covariance()(0, 0)<initial_posvar);
    assert(kf.covariance()(2, 2)<initial_velvar);

    return 0;
}