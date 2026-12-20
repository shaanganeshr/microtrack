#include "microtrack/hungarian.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

namespace{

bool approx_equal(float a, float b, float eps=1e-4f){
    return std::fabs(a-b)<=eps;
}

float total_cost(const std::vector<std::vector<float>>& cost, const std::vector<int>& res){
    float sum=0.0f;
    for(std::size_t r=0; r<res.size(); r++){
        if(res[r]!=-1){
            sum+=cost[r][static_cast<std::size_t>(res[r])];
        }
    }
    return sum;
}

void test_empty(){
    auto res=microtrack::hungarian_solve({});
    assert(res.empty());

    std::vector<std::vector<float>> no_dets(3, std::vector<float>{});
    auto res2=microtrack::hungarian_solve(no_dets);
    assert(res2.size()==3);
    assert((res2==std::vector<int>{-1, -1, -1}));
}

void test_greedy_trap(){
    std::vector<std::vector<float>> cost={
        {2.1f, 6.0f},
        {1.9f, 2.0f}
    };
    auto res=microtrack::hungarian_solve(cost);
    assert((res==std::vector<int>{0, 1}));
    assert(approx_equal(total_cost(cost, res), 4.1f));
}

void test_square_3x3(){
    std::vector<std::vector<float>> cost={
        {4.0f, 1.0f, 3.0f},
        {2.0f, 0.0f, 5.0f},
        {3.0f, 2.0f, 2.0f}
    };
    auto res=microtrack::hungarian_solve(cost);
    assert((res==std::vector<int>{1, 0, 2}));
    assert(approx_equal(total_cost(cost, res), 5.0f));
}

void test_more_dets_than_tracks(){
    std::vector<std::vector<float>> cost={
        {10.0f, 1.0f, 5.0f},
        {2.0f, 9.0f, 8.0f}
    };
    auto res=microtrack::hungarian_solve(cost);
    assert(res.size()==2);
    assert((res==std::vector<int>{1, 0}));
    assert(approx_equal(total_cost(cost, res), 3.0f));
}

void test_more_tracks_than_dets(){
    std::vector<std::vector<float>> cost={
        {10.0f, 12.0f},
        {9.0f, 1.0f},
        {2.0f, 8.0f}
    };
    auto res=microtrack::hungarian_solve(cost);
    assert(res.size()==3);
    assert((res==std::vector<int>{-1, 1, 0}));
    assert(approx_equal(total_cost(cost, res), 3.0f));
}

}

int main(){
    test_empty();
    test_greedy_trap();
    test_square_3x3();
    test_more_dets_than_tracks();
    test_more_tracks_than_dets();

    std::cout<<"All Hungarian tests passed.\n";
    return 0;
}