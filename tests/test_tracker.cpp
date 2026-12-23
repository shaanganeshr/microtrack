#include "microtrack/tracker.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

namespace {

bool approx_equal(float a, float b, float eps=1e-2f){
    return std::fabs(a-b)<eps;
}

void test_confirmation(){
    microtrack::Tracker tracker(10.0f, 3, 2);
    auto res1=tracker.update({{0,0}}, 1.0f);
    assert(res1.empty());

    auto res2=tracker.update({{1,0}}, 1.0f);
    assert(res2.empty());

    auto res3=tracker.update({{2,0}}, 1.0f);
    assert(res3.size()==1);
    int confirmed_id_a=res3[0].id();

    auto res4=tracker.update({{3,0}}, 1.0f);
    assert(res4.size()==1);
    int confirmed_id_a1=res4[0].id();
    assert(confirmed_id_a==confirmed_id_a1);
}

void test_distance_threshold(){
    microtrack::Tracker tracker(10.0f, 3, 2);
    auto res1=tracker.update({{0,0}}, 1.0f);
    auto res2=tracker.update({{1,0}}, 1.0f);
    auto res3=tracker.update({{2,0}}, 1.0f);
    assert(res3.size()==1);
    int id_a=res3[0].id();

    auto res4=tracker.update({{100,100}}, 1.0f);
    assert(res4.size()==1);
    assert(res4[0].id()==id_a);
    assert(approx_equal(res4[0].x(), 3.0f, 1.0f));
    assert(approx_equal(res4[0].y(), 0.0f, 1.0f));

    auto res5=tracker.update({{101,100}}, 1.0f);
    auto res6=tracker.update({{102,100}}, 1.0f);
    assert(res6.size()==1);
    int id_b=res6[0].id();
    assert(id_a!=id_b);
}

void test_deletion(){
    microtrack::Tracker tracker(10.0f, 3, 2);
    auto res1=tracker.update({{0,0}}, 1.0f);
    auto res2=tracker.update({{1,0}}, 1.0f);
    auto res3=tracker.update({{2,0}}, 1.0f);
    assert(res3.size()==1);

    auto res4=tracker.update({}, 1.0f);
    auto res5=tracker.update({}, 1.0f);
    auto res6=tracker.update({}, 1.0f);
    assert(res6.empty());
}

void test_id_unique(){
    microtrack::Tracker tracker(10.0f, 3, 2);
    auto res1=tracker.update({{0,0}, {0,50}}, 1.0f);
    auto res2=tracker.update({{0,1}, {0,51}}, 1.0f);
    auto res3=tracker.update({{0,2}, {0,52}}, 1.0f);
    assert(res3.size()==2);
    int id_a=approx_equal(res3[0].y(), 2.0f, 1.0f)?res3[0].id():res3[1].id();
    int id_b=approx_equal(res3[1].y(), 52.0f, 1.0f)?res3[1].id():res3[0].id();
    assert(id_a!=id_b);

    auto res4=tracker.update({{0,53}, {0,3}}, 1.0f);
    assert(res4.size()==2);
    int id_a_new=approx_equal(res4[0].y(), 2.0f, 1.0f)?res3[0].id():res3[1].id();
    int id_b_new=approx_equal(res4[1].y(), 52.0f, 1.0f)?res3[1].id():res3[0].id();

    assert(id_a==id_a_new);
    assert(id_b==id_b_new);
}

}

int main(){
    test_confirmation();
    test_deletion();
    test_distance_threshold();
    test_id_unique();

    std::cout<<"All Tracker tests have passed \n";
    return 0;
}