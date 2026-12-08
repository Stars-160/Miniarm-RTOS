#pragma once
#include <array>
#include <string>

struct MDHRow {
    double a;
    double alpha;
    double d;
    double theta_i;
};

struct JointLimits {
    double min;
    double max;
};

struct IKResult {
    bool success = false;
    std::string status;
    std::array<double, 4> q_deg{};
    double res_err = 0.0;
    int iterations = 0;
};

class Kinematics {
public:
    static constexpr int NUM_JOINTS = 4;
    static constexpr int NUM_ITER = 2000;
    static constexpr double TOL_MM = 0.1;
    static constexpr double LAMBDA = 1.0;
    static constexpr double MAX_STEP = 5.73;

    using Vec3 = std::array<double, 3>;
    using JointVec = std::array<double, NUM_JOINTS>;
    using Mat4 = std::array<std::array<double, 4>, 4>;
    using Jac3x4 = std::array<std::array<double, NUM_JOINTS>, 3>;

    Kinematics();

    Vec3 position(const JointVec& q_deg) const;
    Jac3x4 jacobian(const JointVec& q_deg) const;
    IKResult solveIK(const Vec3& target_mm, const JointVec& q_seed_deg) const;
    IKResult solveIK(const Vec3& target_mm) const;
    JointVec defaultSeed() const { return q0_; }

private:
    std::array<MDHRow, NUM_JOINTS> mdh_;
    std::array<JointLimits, NUM_JOINTS> limits_;
    Mat4 tool_;
    JointVec q0_;

    static double deg2rad(double deg);
    static double norm3(const Vec3& v);
    static Mat4 identity4();
    static Mat4 matMul4(const Mat4& A, const Mat4& B);
    static Vec3 solve3x3(const double A[3][3], const Vec3& b);
    void mdhTransDeriv(const MDHRow& row, double q_deg, Mat4& A, Mat4& D) const;
    JointVec clampToLim(const JointVec& q_deg) const;
};
