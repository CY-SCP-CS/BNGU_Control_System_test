/**
 * @file    test_outer.cpp
 * @brief   用官方双精度 TinyMPC 检查板端单精度迭代和外环闭环模型。
 */
#include <tinympc/tiny_api.hpp>
#include "app_sentry_yaw_mpc_solver.h"
#include "app_sentry_yaw_lq.h"
#include "app_sentry_yaw_eso.h"
#include <stdexcept>

extern "C" const app_sentry_yaw_eso_config_t *nominal_model(void);
extern "C" const app_sentry_yaw_lq_config_t *baseline(void);

static void check(bool ok)
{
    if (!ok) throw std::runtime_error("TinyMPC reference mismatch");
}

static void compare(Vector4d initial, double rate)
{
    constexpr int n = YAW_MPC_STEPS + 1;
    constexpr float joint = 0.6981317f;
    Matrix4d a;
    tinyMatrix b(4,2);
    Vector4d f;
    for (int i=0; i<4; ++i) {
        for (int j=0; j<4; ++j) a(i,j)=s_mpc_a[i][j];
        for (int j=0; j<2; ++j) b(i,j)=s_mpc_b[i][j];
        f[i]=s_mpc_f[i]*rate;
    }

    // 将同一参考修正保持一个外环周期，逐毫秒仿真实际 LQR，核对合并后的预测。
    Vector2d offset(.03,-.02);
    Vector4d x = initial;
    Vector4d scale(1,1,.1,.1);
    const auto &model=*nominal_model();
    const auto &lq=*baseline();
    for (int t=0; t<1000/SENTRY_YAW_TINYMPC_HZ; ++t) {
        Vector2d u = Vector2d::Zero();
        for (int i=0; i<2; ++i)
            for (int j=0; j<4; ++j)
                u[i] -= lq.k_lqr[i][j]*(x[j] - (j<2 ? offset[j] : 0.));
        x[2] += lq.rate_feedforward*rate;
        Vector4d next = Vector4d::Zero();
        for (int i=0; i<4; ++i) {
            for (int j=0; j<4; ++j) next[i]+=model.a[i][j]*x[j];
            for (int j=0; j<2; ++j) next[i]+=model.b[i][j]*u[j];
        }
        x=next;
        x[0]-=.001*rate;
        x[2]-=lq.rate_feedforward*rate;
    }
    check((x.cwiseProduct(scale)-a*initial.cwiseProduct(scale)-b*offset-f).norm()<1e-6);

    TinySolver *ref=nullptr;
    check(!tiny_setup(&ref,a,b,f,Vector4d(8,4,1,1).asDiagonal(),2*Matrix2d::Identity(),1.,4,2,n,0));
    tinyMatrix xmax=tinyMatrix::Constant(4,n,1e6);
    xmax.row(1).setConstant(joint);
    tinyMatrix umax(2,n-1);
    umax.colwise()=Vector2d(.12,.10);
    check(!tiny_set_bound_constraints(ref,-xmax,xmax,-umax,umax));
    check(!tiny_set_x0(ref,initial.cwiseProduct(scale)));
    ref->settings->max_iter=20;
    int result=tiny_solve(ref);

    yaw_mpc_solver_t s{};
    Vector4f e=initial.cast<float>();
    yaw_mpc_start(&s,e.data(),rate);
    int status;
    do { status=yaw_mpc_iterate(&s,joint); } while (!status && s.iterations<20);
    check((status==1)==(result==0) && s.iterations==ref->solution->iter);
    for (int i=0; i<n; ++i) {
        for (int j=0; j<4; ++j)
            check(std::abs(ref->solution->x(j,i)-s.state[i][j].value)<1e-5);
        if (i<n-1) for (int j=0; j<2; ++j)
            check(std::abs(ref->solution->u(j,i)-s.input[i][j].value)<1e-5);
    }
    delete ref->solution;
    delete ref->cache;
    delete ref->work;
    delete ref->settings;
    delete ref;
}

int main()
{
    compare(Vector4d::Zero(),0);
    compare(Vector4d(-.08,.02,.1,-.2),0);
    compare(Vector4d(.15,-.05,.7,.2),1.2);
    compare(Vector4d(-1.2,.68,1,2),-.5);
    compare(Vector4d(.3,-.6,-2,-3),-1.);
}
