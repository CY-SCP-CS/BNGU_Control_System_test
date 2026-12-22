/**
 * @file    generate_outer.cpp
 * @brief   用官方 TinyMPC 预计算双 yaw 参考规划器的闭环矩阵与 Riccati 缓存。
 * @note    仅在主机运行，生成结果不依赖 Eigen 或动态分配。
 */
#include <tinympc/tiny_api.hpp>
#include "app_sentry_yaw_eso.h"
#include "app_sentry_yaw_lq.h"
#include <cstdio>
#include <stdexcept>
extern "C" const app_sentry_yaw_eso_config_t *nominal_model(void);
extern "C" const app_sentry_yaw_lq_config_t *baseline(void);

static void emit(const char *name, const tinyMatrix &m)
{
    if (!m.allFinite()) throw std::runtime_error("Invalid cache");
    std::printf("static const float %s[%d]", name, int(m.rows()));
    if (m.cols() > 1) std::printf("[%d]", int(m.cols()));
    std::printf(" = {\n");
    for (int i=0; i<m.rows(); ++i) {
        std::printf(m.cols()>1 ? "    {" : "    ");
        for (int j=0; j<m.cols(); ++j)
            std::printf("%s%.9ef", j ? ", " : "", m(i,j));
        std::puts(m.cols()>1 ? "}," : ",");
    }
    std::puts("};");
}

static void generate(int hz)
{
    const auto &model = *nominal_model();
    const auto &lq = *baseline();
    if (!model.ready || !lq.gains_ready) throw std::runtime_error("Unconfigured model");
    Matrix4d a;
    Eigen::Matrix<double,4,2> b;
    Eigen::Matrix<double,2,4> k;
    for (int i=0; i<4; ++i) {
        if (model.bias[i] != 0) throw std::runtime_error("Expected zero bias");
        for (int j=0; j<4; ++j) a(i,j)=model.a[i][j];
        for (int j=0; j<2; ++j) {
            b(i,j)=model.b[i][j];
            k(j,i)=lq.k_lqr[j][i];
        }
    }
    // e = [视线误差, 小关节角, 大轴速度 - 前馈系数 * 目标速度, 小关节速度]。
    // LQR 每毫秒重算 u = -K e + K[:,0:2] delta，外环区间内保持 delta。
    const Matrix4d loop = a-b*k;
    const Vector4d drift = (a-Matrix4d::Identity()).col(2)*lq.rate_feedforward
                           - Vector4d::UnitX()*0.001;
    Matrix4d A = Matrix4d::Identity();
    tinyMatrix B = tinyMatrix::Zero(4,2);
    Vector4d f = Vector4d::Zero();
    for (int i=0; i<1000/hz; ++i) {
        A = loop*A;
        B = loop*B + b*k.leftCols<2>();
        f = loop*f + drift;
    }
    // 速度坐标按 0.1 s 缩放。仿射项以单位目标速度预计算，板端线性缩放。
    const Matrix4d scale = Vector4d(1,1,.1,.1).asDiagonal();
    TinySolver *s = nullptr;
    if (tiny_setup(&s,scale*A*scale.inverse(),scale*B,scale*f,
                   Vector4d(8,4,1,1).asDiagonal(),2*Matrix2d::Identity(),
                   1.,4,2,hz/10+1,0)) throw std::runtime_error("TinyMPC setup failed");
    emit("s_mpc_a",s->work->Adyn);
    emit("s_mpc_b",s->work->Bdyn);
    emit("s_mpc_f",scale*f);
    emit("s_mpc_k",s->cache->Kinf);
    emit("s_mpc_inv",s->cache->Quu_inv);
    emit("s_mpc_loop_t",s->cache->AmBKt);
    emit("s_mpc_apf",s->cache->APf);
    emit("s_mpc_bpf",s->cache->BPf);
    delete s->solution;
    delete s->cache;
    delete s->work;
    delete s->settings;
    delete s;
    if (hz == 200) {
        std::puts("#endif");
        emit("s_mpc_inner_k",k);
        std::printf("static const float s_mpc_ff = %.9ef;\n",lq.rate_feedforward);
    }
}

int main()
{
    std::puts("/** @file app_sentry_yaw_mpc_cache.h\n *  @brief TinyMPC 1.0.0 offline cache. Regenerate with generate_outer.cpp. */");
    std::puts("#if SENTRY_YAW_TINYMPC_HZ == 100");
    generate(100);
    std::puts("#else");
    generate(200);
}
