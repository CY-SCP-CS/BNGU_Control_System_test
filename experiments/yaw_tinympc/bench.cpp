#include <tinympc/tiny_api.hpp>
#include <Eigen/Cholesky>
#include "app_sentry_yaw_eso.h"
#include "app_sentry_yaw_lq.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string_view>

extern "C" const app_sentry_yaw_eso_config_t *nominal_model(void);
extern "C" const app_sentry_yaw_lq_config_t *baseline(void);

namespace {
constexpr double rad = 3.141592653589793 / 180;
constexpr double limit = 16384;
constexpr int hold = 5, knots = 21, duration = 2000;
using InputMatrix = Eigen::Matrix<double, 4, 2>;

void check(bool ok) {
    if (!ok) throw std::runtime_error("Check model, solver setup or numerical result");
}

struct Model {
    Matrix4d a, transform;
    InputMatrix b;
    Eigen::Matrix<double, 2, 4> k;

    Model() {
        const auto &eso = *nominal_model();
        const auto &lq = *baseline();
        check(eso.ready && lq.gains_ready && lq.r[0][0] == 1 && lq.r[1][1] == 1
              && lq.r[0][1] == 0 && lq.r[1][0] == 0);
        Matrix4d q;
        for (int i = 0; i < 4; ++i) {
            check(eso.bias[i] == 0);
            for (int j = 0; j < 4; ++j) {
                a(i,j) = eso.a[i][j];
                q(i,j) = lq.q_lqr[i][j];
            }
            for (int j = 0; j < 2; ++j) {
                b(i,j) = eso.b[i][j];
                k(j,i) = lq.k_lqr[j][i];
            }
        }
        // TinyMPC 1.0.0 reads diagonal costs. y = T*x, v = u/limit
        // gives ||y||^2 + ||v||^2 = (x'Qx + u'u)/limit^2.
        transform = q.llt().matrixU();
        transform /= limit;
        check((transform.transpose()*transform).isApprox(q/(limit*limit)));
        check(transform(1,0)==0 && transform(1,2)==0 && transform(1,3)==0);
    }
};

struct Mpc {
    TinySolver *s = nullptr;
    Mpc(const Model &m, int budget, int period) {
        Matrix4d a = Matrix4d::Identity();
        InputMatrix b = InputMatrix::Zero();
        for (int i=0; i<period; ++i) {
            b = m.a*b + m.b;
            a = m.a*a;
        }
        check(tiny_setup(&s, m.transform*a*m.transform.inverse(), m.transform*b*limit,
                         Vector4d::Zero(), Matrix4d::Identity(), Matrix2d::Identity(),
                         1., 4, 2, knots, 0) == 0);
        tinyMatrix xmax = tinyMatrix::Constant(4, knots, 1e6);
        xmax.row(1).setConstant(m.transform(1,1)*45*rad);
        tinyMatrix umax = tinyMatrix::Ones(2, knots-1);
        check(tiny_set_bound_constraints(s, -xmax, xmax, -umax, umax) == 0);
        s->settings->max_iter = budget;
        s->settings->abs_pri_tol = s->settings->abs_dua_tol = 1e-3;
    }
    Mpc(const Mpc&) = delete;
    ~Mpc() {
        delete s->solution;
        delete s->settings;
        delete s->cache;
        delete s->work;
        delete s;
    }
};

// Same outward command attenuation, braking and final clamp for both laws.
Vector2d protect(Vector2d u, const Vector4d &x) {
    double w = std::clamp((std::abs(x[1])-35*rad)/(10*rad), 0., 1.);
    if (x[1]*u[1] > 0) u[1] *= 1-w;
    if (x[1]*x[3] > 0) u[1] -= 1500*w*x[3];
    return u.cwiseMax(-limit).cwiseMin(limit);
}

struct Case { double step, joint, speed; };

void simulate(const Model &m, Case c, int period, int budget, bool trace=false) {
    auto solver = budget ? std::make_unique<Mpc>(m, budget, period) : nullptr;
    auto *s = solver ? solver->s : nullptr;
    Vector4d x(-c.step*rad, c.joint*rad, 0, c.speed);
    Vector2d cmd = Vector2d::Zero();
    double squared = 0, peak = std::abs(x[1]), peak_u = 0;
    int calls = 0, fallback = 0, iterations = 0, worst = 0;
    for (int ms=0; ms<duration; ++ms) {
        if (ms % period == 0) {
            cmd = -m.k*x;
            if (s) {
                check(tiny_set_x0(s, m.transform*x)==0);
                int status = tiny_solve(s);
                ++calls;
                iterations += s->solution->iter;
                worst = std::max(worst, s->solution->iter);
                bool solved = !status && s->solution->solved && s->solution->u.allFinite();
                if (trace) {
                    std::printf("%.0f,%.0f,%.1f,%d,%d,%d,%d,%d\n", c.step, c.joint,
                        c.speed, period, budget, ms, s->solution->iter, int(solved));
                }
                if (solved) {
                    cmd = limit*s->solution->u.col(0);
                    check(cmd.cwiseAbs().maxCoeff() <= limit + 1e-6);
                } else {
                    ++fallback; // use baseline on this sample
                }
            }
        }
        Vector2d u = protect(cmd,x);
        peak_u = std::max(peak_u, u.cwiseAbs().maxCoeff());
        x = m.a*x + m.b*u;
        check(x.allFinite() && u.allFinite() && peak_u <= limit);
        squared += x[0]*x[0];
        peak = std::max(peak, std::abs(x[1]));
    }
    if (s) check(calls == duration/period && calls > fallback && worst <= budget);
    if (c.step == 0 && c.joint == 0) check(squared == 0 && peak_u == 0 && fallback == 0);
    if (trace) return;
    std::printf("%.0f,%.0f,%.1f,%s,%d,%d,%.4f,%.4f,%.0f,%d,%d,%.2f,%d\n",
        c.step, c.joint, c.speed, s ? "TinyMPC+fallback" : "LQR",
        1000/period, budget, std::sqrt(squared/duration)/rad, peak/rad, peak_u,
        calls, fallback, calls ? double(iterations)/calls : 0, worst);
}
} // namespace

int main(int argc, char **argv) {
    // Upstream logs each solved step to cout. Keep stdout machine readable.
    std::cout.setstate(std::ios::failbit);
    Model model;
    bool trace = argc == 2 && std::string_view(argv[1]) == "--trace";
    if (argc > 1 && !trace) return 2;
    std::puts(trace ? "step_deg,joint_deg,speed_rad_s,period_ms,budget,release_ms,iterations,solved"
                    : "step_deg,joint_deg,speed_rad_s,law,Hz,budget,rmse_deg,peak_joint_deg,peak_CAN,solves,fallback,mean_iter,max_iter");
    for (Case c : {Case{0,0,0}, Case{10,0,0}, Case{60,0,0}, Case{90,0,0},
                   Case{30,40,1}, Case{-30,-40,-1}, Case{30,44,2}}) {
        if (trace) {
            for (int period : {5,10}) simulate(model,c,period,20,true);
            continue;
        }
        simulate(model,c,1,0);
        for (int budget : {0,5,20,40}) simulate(model,c,hold,budget);
    }
}
