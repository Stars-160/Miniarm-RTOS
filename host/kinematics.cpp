#include "kinematics.hpp"
#include <algorithm>
#include <cmath>

Kinematics::Kinematics() {
    mdh_[0] = {0.0,   0.0,  120.0, 0.0};
    mdh_[1] = {0.0,  90.0,    0.0, 0.0};
    mdh_[2] = {56.5,  0.0,    0.0, 0.0};
    mdh_[3] = {61.5,  0.0,    0.0, 0.0};

    tool_ = identity4();
    tool_[0][3] = 85.0;

    limits_[0] = {  0.0, 180.0};
    limits_[1] = {  0.0, 180.0};
    limits_[2] = {-90.0,  90.0};
    limits_[3] = {-90.0,  90.0};

    q0_ = {{90.0, 60.0, -60.0, -60.0}};
}

double Kinematics::deg2rad(double deg) {
    return deg * (M_PI / 180.0);
}

double Kinematics::norm3(const Vec3& v) {
    return std::sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

Kinematics::Mat4 Kinematics::identity4() {
    Mat4 I{};
    I[0][0] = 1.0; I[1][1] = 1.0; I[2][2] = 1.0; I[3][3] = 1.0;
    return I;
}

Kinematics::Mat4 Kinematics::matMul4(const Mat4& A, const Mat4& B) {
    Mat4 C{};
    for (int i = 0; i != 4; ++i)
        for (int k = 0; k != 4; ++k)
            for (int j = 0; j != 4; ++j)
                C[i][j] += A[i][k] * B[k][j];
    return C;
}

Kinematics::Vec3 Kinematics::solve3x3(const double A[3][3], const Vec3& b) {
    double M[3][4] = {
        {A[0][0], A[0][1], A[0][2], b[0]},
        {A[1][0], A[1][1], A[1][2], b[1]},
        {A[2][0], A[2][1], A[2][2], b[2]}
    };
    for (int i = 0; i != 3; ++i) {
        int pivot = i;
        for (int r = i + 1; r != 3; ++r) {
            if (std::abs(M[pivot][i]) <= std::abs(M[r][i])) pivot = r;
        }
        for (int c = i; c != 4; ++c) std::swap(M[i][c], M[pivot][c]);

        for (int r = i + 1; r != 3; ++r) {
            double f = M[r][i] / M[i][i];
            for (int c = i; c != 4; ++c) M[r][c] -= f * M[i][c];
        }
    }
    Vec3 x{};
    for (int i = 2; i != -1; --i) {
        double sum = M[i][3];
        for (int c = i + 1; c != 3; ++c) sum -= M[i][c] * x[c];
        x[i] = sum / M[i][i];
    }
    return x;
}

void Kinematics::mdhTransDeriv(const MDHRow& row, double q_deg, Mat4& A, Mat4& D) const {
    const double th = deg2rad(q_deg + row.theta_i);
    const double al = deg2rad(row.alpha);
    const double c = std::cos(th), s = std::sin(th);
    const double ca = std::cos(al), sa = std::sin(al);

    A[0] = {{c,    -s,    0.0,  row.a}};
    A[1] = {{s*ca,  c*ca, -sa, -row.d * sa}};
    A[2] = {{s*sa,  c*sa,  ca,  row.d * ca}};
    A[3] = {{0.0,   0.0,   0.0, 1.0}};

    D[0] = {{-s,    -c,     0.0, 0.0}};
    D[1] = {{ c*ca, -s*ca,  0.0, 0.0}};
    D[2] = {{ c*sa, -s*sa,  0.0, 0.0}};
    D[3] = {{ 0.0,   0.0,   0.0, 0.0}};
}

Kinematics::JointVec Kinematics::clampToLim(const JointVec& q_deg) const {
    JointVec clamped{};
    for (int i = 0; i != NUM_JOINTS; ++i) {
        clamped[i] = std::max(limits_[i].min, std::min(q_deg[i], limits_[i].max));
    }
    return clamped;
}

Kinematics::Vec3 Kinematics::position(const JointVec& q_deg) const {
    Mat4 T = identity4();
    Mat4 A{}, D{};
    for (int i = 0; i != NUM_JOINTS; ++i) {
        mdhTransDeriv(mdh_[i], q_deg[i], A, D);
        T = matMul4(T, A);
    }
    T = matMul4(T, tool_);
    return {{T[0][3], T[1][3], T[2][3]}};
}

Kinematics::Jac3x4 Kinematics::jacobian(const JointVec& q_deg) const {
    Mat4 A[NUM_JOINTS]{};
    Mat4 D[NUM_JOINTS]{};
    for (int i = 0; i != NUM_JOINTS; ++i) {
        mdhTransDeriv(mdh_[i], q_deg[i], A[i], D[i]);
    }

    constexpr double DEG_TO_RAD = M_PI / 180.0;
    Jac3x4 J{};
    for (int j = 0; j != NUM_JOINTS; ++j) {
        Mat4 dT = identity4();
        for (int i = 0; i != NUM_JOINTS; ++i) {
            dT = matMul4(dT, (i == j) ? D[i] : A[i]);
        }
        dT = matMul4(dT, tool_);
        J[0][j] = dT[0][3] * DEG_TO_RAD;
        J[1][j] = dT[1][3] * DEG_TO_RAD;
        J[2][j] = dT[2][3] * DEG_TO_RAD;
    }
    return J;
}

IKResult Kinematics::solveIK(const Vec3& target_mm, const JointVec& q_seed_deg) const {
    JointVec q = clampToLim(q_seed_deg);
    constexpr double LAMBDA2 = LAMBDA * LAMBDA;

    IKResult res;
    res.status = "max_iterations";

    for (int iter = 0; iter != NUM_ITER; ++iter) {
        res.iterations = iter;
        Vec3 p = position(q);
        Vec3 e = {{target_mm[0] - p[0], target_mm[1] - p[1], target_mm[2] - p[2]}};
        double err_norm = norm3(e);

        if (err_norm <= TOL_MM) {
            res.status = "converged";
            break;
        }

        Jac3x4 J = jacobian(q);

        double JJt[3][3]{};
        for (int r = 0; r != 3; ++r) {
            for (int c = 0; c != 3; ++c) {
                double sum = 0.0;
                for (int k = 0; k != NUM_JOINTS; ++k) {
                    sum += J[r][k] * J[c][k];
                }
                JJt[r][c] = sum + ((r == c) ? LAMBDA2 : 0.0);
            }
        }

        Vec3 y = solve3x3(JJt, e);
        JointVec dq{};
        double dq_norm2 = 0.0;
        for (int j = 0; j != NUM_JOINTS; ++j) {
            dq[j] = J[0][j] * y[0] + J[1][j] * y[1] + J[2][j] * y[2];
            dq_norm2 += dq[j] * dq[j];
        }

        double dq_norm = std::sqrt(dq_norm2);
        if (MAX_STEP <= dq_norm) {
            double scale = MAX_STEP / dq_norm;
            for (double& val : dq) val *= scale;
        }

        bool accepted = false;
        double step_scale = 1.0;
        for (int ls = 0; ls != 16; ++ls) {
            JointVec trial{};
            for (int j = 0; j != NUM_JOINTS; ++j) {
                trial[j] = q[j] + step_scale * dq[j];
            }
            trial = clampToLim(trial);

            Vec3 tp = position(trial);
            Vec3 te = {{target_mm[0] - tp[0], target_mm[1] - tp[1], target_mm[2] - tp[2]}};
            if (norm3(te) <= err_norm - 1e-9) {
                q = trial;
                accepted = true;
                break;
            }
            step_scale *= 0.5;
        }

        if (!accepted) {
            res.status = "stalled";
            break;
        }
    }

    res.q_deg = q;
    Vec3 final_p = position(q);
    Vec3 final_e = {{target_mm[0] - final_p[0], target_mm[1] - final_p[1], target_mm[2] - final_p[2]}};
    res.res_err = norm3(final_e);
    res.success = (res.res_err <= TOL_MM);
    return res;
}

IKResult Kinematics::solveIK(const Vec3& target_mm) const {
    return solveIK(target_mm, q0_);
}
