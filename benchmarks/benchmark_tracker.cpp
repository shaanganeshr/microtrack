#include "microtrack/kalman_filter.hpp"
#include "microtrack/tracker.hpp"
#include "microtrack/hungarian.hpp"

#include <opencv2/video/tracking.hpp>

#include <chrono>
#include <iostream>
#include <vector>
#include <utility>
#include <cmath>

cv::KalmanFilter cv_kf(float dt){
    cv::KalmanFilter kf(4,2,0,CV_32F);
    kf.transitionMatrix=(cv::Mat_<float>(4,4)<<
        1, 0, dt, 0,
        0, 1, 0, dt,
        0, 0, 1, 0,
        0, 0, 0, 1
    );
    kf.measurementMatrix=(cv::Mat_<float>(2,4)<<
        1, 0, 0, 0,
        0, 1, 0, 0
    );
    cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(1.0f));
    kf.processNoiseCov=(cv::Mat_<float>(4,4)<<
        0.01f, 0, 0, 0,
        0, 0.01f, 0, 0,
        0, 0, 0.1f, 0,
        0, 0, 0, 0.1f
    );
    kf.errorCovPost=(cv::Mat_<float>(4,4)<<
        1.0f, 0, 0, 0,
        0, 1.0f, 0, 0,
        0, 0, 100.0f, 0,
        0, 0, 0, 100.0f
    );
    return kf;
}

void bench_kalman() {
    constexpr int kWarmup=100;
    constexpr int kIters=100000;
    constexpr float dt=1.0f;

    std::vector<std::pair<float, float>> meas(kIters);
    for (int i=0; i<kIters; i++) {
        meas[i]={static_cast<float>(i), static_cast<float>(i)*0.5f};
    }

    volatile float sink=0.0f;

    microtrack::KalmanFilter mt(0.0f, 0.0f); 
    for (int i=0; i<kWarmup; i++) {
        mt.predict(dt);
        mt.update(meas[i].first, meas[i].second);
    }

    auto t0=std::chrono::steady_clock::now();
    for (int i=0; i<kIters; i++) {
        mt.predict(dt);
        mt.update(meas[i].first, meas[i].second);
        sink+=mt.x();
    }
    auto t1=std::chrono::steady_clock::now();
    double microtrack_ns=std::chrono::duration<double, std::nano>(t1-t0).count()/kIters;

    cv::KalmanFilter ocv_kf=cv_kf(dt);
    cv::Mat z(2, 1, CV_32F);
    for (int i=0; i<kWarmup; i++) {
        ocv_kf.predict();
        z.at<float>(0)=meas[i].first;
        z.at<float>(1)=meas[i].second;
        ocv_kf.correct(z);
    }

    t0=std::chrono::steady_clock::now();
    for (int i=0; i<kIters; ++i) {
        ocv_kf.predict();
        z.at<float>(0)=meas[i].first;
        z.at<float>(1)=meas[i].second;
        cv::Mat est=ocv_kf.correct(z);
        sink+=est.at<float>(0);
    }
    t1=std::chrono::steady_clock::now();
    double cv_ns=std::chrono::duration<double, std::nano>(t1-t0).count()/kIters;

    std::cout << "[Kalman] microtrack: " << microtrack_ns << " ns/step"
              << " | OpenCV: " << cv_ns << " ns/step"
              << " | sink=" << sink << "\n";
}

void bench_opencv_tracker_scaling(int num_objects, int num_frames) {
    constexpr float dt=1.0f;

    std::vector<std::vector<microtrack::Detection>> frames(num_frames);
    for (int f=0; f<num_frames; f++) {
        frames[f].reserve(num_objects);
        for (int i=0; i<num_objects; i++) {
            frames[f].push_back({static_cast<float>(f), static_cast<float>(i)*20.0f});
        }
    }

    std::vector<cv::KalmanFilter> filters;
    filters.reserve(num_objects);
    for (int i=0; i<num_objects; i++) {
        cv::KalmanFilter kf=cv_kf(dt);
        kf.statePost=(cv::Mat_<float>(4,1)<<
            0.0f, static_cast<float>(i)*20.0f, 0.0f, 0.0f
        );
        filters.push_back(std::move(kf));
    }

    std::vector<std::vector<float>> cost(num_objects, std::vector<float>(num_objects));
    cv::Mat z(2,1,CV_32F);
    volatile float sink=0.0f;

    auto run_frame=[&](int t){
        std::vector<std::pair<float, float>> preds(num_objects);
        for (int i=0; i<num_objects; i++) {
            cv::Mat est=filters[i].predict();
            preds[i]={est.at<float>(0), est.at<float>(1)};
        }

        for(int i=0; i<num_objects; i++) {
            for (int j=0; j<num_objects; j++) {
                float dx=preds[i].first-frames[t][j].x;
                float dy=preds[i].second-frames[t][j].y;
                cost[i][j]=std::sqrt(dx*dx+dy*dy);
            }
        }

        auto assignment=microtrack::hungarian_solve(cost);
        for (int i=0; i<num_objects; i++) {
            int j=assignment[i];
            z.at<float>(0)=frames[t][j].x;
            z.at<float>(1)=frames[t][j].y;
            cv::Mat est=filters[i].correct(z);
            sink+=est.at<float>(0);
        }
    };

    for(int f=0; f<5; f++){
        run_frame(f);
    }

    auto t0=std::chrono::steady_clock::now();
    for(int f=5; f<num_frames; f++){
        run_frame(f);
    }
    auto t1=std::chrono::steady_clock::now();
    int timed_frames=num_frames-5;
    double us_per_frame=std::chrono::duration<double, std::micro>(t1-t0).count()/timed_frames;
    double fps=1e6/us_per_frame;

    std::cout << "[OpenCV+Hungarian N=" << num_objects << "] "
              << us_per_frame << " us/frame (" << fps << " FPS)"
              << " | sink=" << sink << "\n";
}

void bench_tracker_scaling(int num_objects, int num_frames){
    constexpr float dt=1.0f;

    std::vector<std::vector<microtrack::Detection>> frames(num_frames);
    for (int f=0; f<num_frames; f++){
        frames[f].reserve(num_objects);
        for (int i=0; i<num_objects; i++){
            frames[f].push_back({static_cast<float>(f), static_cast<float>(i)*20.0f});
        }
    }

    microtrack::Tracker tracker(10.0f, 3, 2);
    volatile std::size_t sink=0;

    for (int f=0; f<5; f++){
        sink+=tracker.update(frames[f], dt).size();
    }

    auto t0=std::chrono::steady_clock::now();
    for (int f=5; f<num_frames; f++){
        auto active=tracker.update(frames[f], dt);
        sink+=active.size();
    }
    auto t1=std::chrono::steady_clock::now();

    int timed_frames=num_frames-5;
    double us_per_frame=std::chrono::duration<double, std::micro>(t1-t0).count()/timed_frames;
    double fps=1e6/us_per_frame;

    std::cout << "[Tracker N=" << num_objects << "] "
              << us_per_frame << " us/frame (" << fps << " FPS)"
              << " | sink=" << sink << "\n";
}

int main(){
    bench_kalman();
    for(int n:{10,50,100}){
        bench_tracker_scaling(n, 1000);
        bench_opencv_tracker_scaling(n, 1000);
    }
    return 0;
}