#pragma once
#include "microtrack/matrix.hpp"

namespace microtrack{

class KalmanFilter {
public:
    KalmanFilter(float init_x, float init_y);
    void predict(float dt);
    void update(float meas_x, float meas_y);

    float x() const {return x_(0, 0);}
    float y() const {return x_(1, 0);}
    float vx() const {return x_(2, 0);}
    float vy() const {return x_(3, 0);}
    const Matrix<4, 4>& covariance() const {return P_;}
private:
    Matrix<4, 1> x_; //State matrix
    Matrix<4, 4> P_; //Covariance matrix
    Matrix<4, 4> F_; //Transition matrix
    Matrix<4, 4> Q_; //Process noise 
    Matrix<2, 4> H_; //Observation matrix
    Matrix<2, 2> R_; //Sensor noise
};

}