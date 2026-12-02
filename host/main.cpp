#include "kinematics.cpp"
#include <chrono>
#include <iostream>

int main() {
    Kinematics kin;
    Kinematics::Vec3 target = {{40.0, 120.0, 95.0}};

    auto t0 = std::chrono::steady_clock::now();
    IKResult res = kin.solveIK(target);
    auto t1 = std::chrono::steady_clock::now();

    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();

    std::cout << "Status: " << res.status
              << " | Iters: " << res.iterations
              << " | Error: " << res.res_err << " mm"
              << " | Time: " << us << " us\n";

    std::cout << "Angles (deg): ["
              << res.q_deg[0] << ", "
              << res.q_deg[1] << ", "
              << res.q_deg[2] << ", "
              << res.q_deg[3] << "]\n";
    return 0;
}
