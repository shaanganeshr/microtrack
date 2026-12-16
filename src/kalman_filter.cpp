#include "microtrack/kalman_filter.hpp"

namespace microtrack{

KalmanFilter::KalmanFilter(float init_x, float init_y){
    x_(0, 0)=init_x;
    x_(1, 0)=init_y;

    F_=Matrix<4, 4>::identity(); //Transition matrix

    H_(0, 0)=1.0f; //Observation matrix
    H_(1, 1)=1.0f;

    R_=Matrix<2, 2>::identity(); //Sensor noise

    Q_(0, 0)=0.01f; //Process noise
    Q_(1, 1)=0.01f;
    Q_(2, 2)=0.1f;
    Q_(3, 3)=0.1f;

    P_(0, 0)=1.0f; //Covariance matrix
    P_(1, 1)=1.0f;
    P_(2, 2)=100.0f;
    P_(3, 3)=100.0f;
}

void KalmanFilter::predict(float dt){
    F_(0, 2)=dt;
    F_(1, 3)=dt;

    x_=F_*x_; //Predict state
    P_=F_*P_*F_.transpose()+Q_; //Predict covariance
}

void KalmanFilter::update(float meas_x, float meas_y){
    Matrix<2, 1> z; //Measurement matrix
    z(0, 0)=meas_x;
    z(1, 0)=meas_y;

    Matrix<2, 1> y=z-H_*x_; //Residual
    Matrix<2, 2> S=H_*P_*H_.transpose()+R_; //Innovation covariance
    Matrix<4, 2> K=P_*H_.transpose()*inverse_2x2(S); //Kalman gain

    x_=x_+K*y; //Update state
    P_=(Matrix<4, 4>::identity()-K*H_)*P_; //Update covariance
}

}