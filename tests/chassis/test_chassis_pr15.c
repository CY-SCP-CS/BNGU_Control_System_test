#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "../../Self_core/App/sentry/chassis/app_sentry_chassis.c"
#include "app_sentry_velocity_ramp.h"
#include "../../Self_core/App/common/communication/app_gimbal_comm.c"
static float test_yaw;
static float gimbal_coord_trans(void) { return test_yaw; }
#include "build/gimbal_transform_under_test.h"
static uint32_t test_comm_ms;
uint32_t bsp_tim_get_tick_ms(void) { return test_comm_ms; }
uint32_t bsp_tim_get_tick_us(void) { return 0U; }
static unsigned assertions;
static app_chassis_comm_rx_t test_rx;
static app_remote_t test_remote = {.source = APP_REMOTE_CAN};
#define NEAR(a,e,t) do { float aa=(a),ee=(e); ++assertions; if(!isfinite(aa)||fabsf(aa-ee)>(t)){fprintf(stderr,"line %d: %s=%g expected %g\n",__LINE__,#a,(double)aa,(double)ee);exit(1);} }while(0)
const app_remote_t *app_remote_get(void){return &test_remote;}
uint8_t app_sentry_gimbal_is_ready(void){return 1U;}
uint8_t app_chassis_comm_read_rx(app_chassis_comm_rx_t *rx){*rx=test_rx;rx->speed_is_valid=1;return 1;}
uint8_t app_chassis_comm_power_tx(int16_t p){(void)p;return 0;}
uint8_t app_chassis_comm_omega_tx(float w){(void)w;return 0;}
static void test_ramp(void){
 app_sentry_velocity_ramp_t r={0}; float a=SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
 for(int n=0;n<1000;++n){app_sentry_velocity_ramp_update(&r,a,0,.001f);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(r.x,a*(n+1)*.001f,.03f);
#else
 NEAR(r.x,a,.03f);
#endif
 }
 int brake_steps=(int)ceilf(1000.f*a/SENTRY_CHASSIS_LINEAR_DECEL_MM_S2);
 for(int n=0;n<brake_steps;++n) { app_sentry_velocity_ramp_update(&r,0,0,.001f); }
 NEAR(r.x,0,.03f);
 r.x=a; for(int n=0;n<1000;++n)app_sentry_velocity_ramp_update(&r,-a,0,.001f);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(r.x,brake_steps>1000 ? a-SENTRY_CHASSIS_LINEAR_DECEL_MM_S2 : -a*(1.f-a/SENTRY_CHASSIS_LINEAR_DECEL_MM_S2),.03f);
#endif
 for(int n=0;n<brake_steps;++n) { app_sentry_velocity_ramp_update(&r,-a,0,.001f); }
 NEAR(r.x,-a,.03f);
 r=(app_sentry_velocity_ramp_t){0};for(int n=0;n<1000;++n)app_sentry_velocity_ramp_update(&r,a,a,.001f);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(r.x,a*.70710678f,.1f);NEAR(r.y,a*.70710678f,.1f);
#else
 NEAR(r.x,a,.03f);NEAR(r.y,a,.03f);
#endif
}
static void test_spin(void){
 for(int mode=0;mode<3;++mode){app_sentry_velocity_ramp_t r={1000,400,0,0};float yaw=0;
 memset(&s_motor_state,0,sizeof(s_motor_state));memset(&s_motion_state,0,sizeof(s_motion_state));
 for(int n=0;n<5000;++n){float w=mode==0?8:(mode==1?-8:6+4*sinf(n*.001f));yaw+=w*.001f;test_yaw=yaw;
 float x,y,bx0,by0,bx1,by1;app_sentry_gimbal_velocity_to_chassis(r.x,r.y,&x,&y);
 app_sentry_gimbal_velocity_to_chassis(1,0,&bx0,&by0);app_sentry_gimbal_velocity_to_chassis(0,1,&bx1,&by1);
 s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){x,y,w};s_motion_state.cur_speed.vw_speed=-3*w;chassis_ramp_update(.001f);
 float ox=s_motion_state.tar_speed.vx_speed,oy=s_motion_state.tar_speed.vy_speed;
 NEAR(ox,x,.0001f);NEAR(oy,y,.0001f);NEAR(ox*bx0+oy*by0,r.x,.01f);NEAR(ox*bx1+oy*by1,r.y,.01f);
 if(n>=1000){NEAR(r.x,1000,.03f);NEAR(r.y,400,.03f);}
 }}
}
static void test_can(void){
 test_remote.source=APP_REMOTE_CAN;app_gimbal_comm_init();test_yaw=0;app_gimbal_radar_cmd_t cmd={0};cmd.vx=1000;
 on_radar_cmd(APP_GIMBAL_CAN_ID_RADAR_SPEED,(uint8_t*)&cmd,8);
 for(int n=0;n<200;++n) { app_gimbal_comm_process(); }
 NEAR(s_can_chassis_ramp.x,1000,.03f);
 test_yaw=LIB_PI*.5f;app_gimbal_comm_process();int16_t x,y;memcpy(&x,test_last_can_frame,2);memcpy(&y,test_last_can_frame+2,2);
 float ex,ey;app_sentry_gimbal_velocity_to_chassis(1000,0,&ex,&ey);NEAR(x,ex,1);NEAR(y,ey,1);
 test_remote.source=APP_REMOTE_DBUS;app_gimbal_comm_process();NEAR(s_can_chassis_ramp.x,0,0);NEAR(s_has_radar_command,0,0);test_remote.source=APP_REMOTE_CAN;
}
static void test_stop(void){
 memset(&s_motor_state,0,sizeof(s_motor_state));memset(&s_motion_state,0,sizeof(s_motion_state));memset(&test_rx,0,sizeof(test_rx));pid_init_all();
 test_rx.speed.vx=1000;test_rx.speed.vz=3000;app_sentry_chassis_ctrl();NEAR(s_motion_state.tar_speed.vx_speed,1000,0);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(s_motion_state.tar_speed.vw_speed,SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2*.001f,.0001f);
#else
 NEAR(s_motion_state.tar_speed.vw_speed,3,.0001f);
#endif
 test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;app_sentry_chassis_ctrl();NEAR(s_motion_state.tar_speed.vx_speed,0,0);NEAR(s_motion_state.tar_speed.vw_speed,0,0);
 for(int i=0;i<4;++i)NEAR(s_motor_state.current[i],0,0);
}
static void test_spin_bypass(void){
 app_sentry_velocity_ramp_t r={0};
 app_sentry_velocity_ramp_update_for_motion(&r,1000,0,0,.001f);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(r.x,SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2*.001f,.001f);
#else
 NEAR(r.x,1000,0);
#endif
 app_sentry_velocity_ramp_update_for_motion(&r,1000,400,6,.001f);
 NEAR(r.x,1000,0);NEAR(r.y,400,0);
#if SENTRY_CHASSIS_RAMP_ENABLE && SENTRY_CHASSIS_SPIN_BYPASS_ENABLE
 NEAR(r.spin_bypass,1,0);
 for(int n=0;n<1000;++n)app_sentry_velocity_ramp_update_for_motion(&r,1000,400,6,.001f);
 /* 松开旋转后，旋转指令仍在减速，平移继续旁路。 */
 app_sentry_velocity_ramp_update_for_motion(&r,2000,0,0,.001f);
 NEAR(r.spin_bypass,1,0);NEAR(r.x,2000,0);
 for(int n=0;n<1000;++n)app_sentry_velocity_ramp_update_for_motion(&r,2000,0,0,.001f);
 NEAR(r.spin_bypass,0,0);NEAR(r.x,2000,0);
 app_sentry_velocity_ramp_update_for_motion(&r,0,0,0,.001f);
 NEAR(r.x,2000-SENTRY_CHASSIS_LINEAR_DECEL_MM_S2*.001f,.001f);
 /* 滞回区保持上一模式，低于退出阈值再接回斜坡。 */
 r=(app_sentry_velocity_ramp_t){0};
 app_sentry_velocity_ramp_update_for_motion(&r,1000,0,.6f,.001f);
 app_sentry_velocity_ramp_update_for_motion(&r,1000,0,.4f,.001f);NEAR(r.spin_bypass,1,0);
 app_sentry_velocity_ramp_update_for_motion(&r,0,0,.2f,.001f);NEAR(r.spin_bypass,0,0);
 NEAR(r.x,1000-SENTRY_CHASSIS_LINEAR_DECEL_MM_S2*.001f,.001f);
#endif
 /* CAN 上位机路径也须用相同的模式选择。 */
 test_remote.source=APP_REMOTE_CAN;app_gimbal_comm_init();test_yaw=0;
 app_gimbal_radar_cmd_t cmd={0};cmd.vx=2000;cmd.vz=-3000;
 on_radar_cmd(APP_GIMBAL_CAN_ID_RADAR_SPEED,(uint8_t*)&cmd,8);app_gimbal_comm_process();
 NEAR(s_can_chassis_ramp.x,2000,0);
}
static void test_chassis_only_control(void){
 memset(&s_motor_state,0,sizeof(s_motor_state));memset(&s_motion_state,0,sizeof(s_motion_state));
 memset(&test_rx,0,sizeof(test_rx));pid_init_all();test_rx.speed.vx=1000;
 app_sentry_chassis_ctrl();
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(s_motion_state.tar_speed.vx_speed,3.0f,.001f);
#else
 NEAR(s_motion_state.tar_speed.vx_speed,1000,0);
#endif
 test_rx.speed.vz=6000;
 for(int n=0;n<1000;++n)app_sentry_chassis_ctrl();
 test_rx.speed.vx=2000;app_sentry_chassis_ctrl();NEAR(s_motion_state.tar_speed.vx_speed,2000,0);
#if SENTRY_CHASSIS_RAMP_ENABLE
 NEAR(s_motion_state.planar_ramp.spin_bypass,1,0);
 test_rx.speed.vz=0;test_rx.speed.vx=500;app_sentry_chassis_ctrl();
 NEAR(s_motion_state.planar_ramp.spin_bypass,1,0);NEAR(s_motion_state.tar_speed.vx_speed,500,0);
 for(int n=0;n<1000;++n)app_sentry_chassis_ctrl();
 NEAR(s_motion_state.planar_ramp.spin_bypass,0,0);
 test_rx.speed.vx=0;app_sentry_chassis_ctrl();
 NEAR(s_motion_state.tar_speed.vx_speed,0,.001f); /* Preserve master release clipping with zero measured speed. */
#endif
 test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;app_sentry_chassis_ctrl();
 NEAR(s_motion_state.planar_ramp.x,0,0);NEAR(s_motion_state.planar_ramp.spin_bypass,0,0);
}
static void test_forward_timeout(void) {
 test_remote.source=APP_REMOTE_CAN;test_comm_ms=0;app_gimbal_comm_init();
 app_gimbal_radar_cmd_t cmd={0};cmd.vx=1000;
 on_radar_cmd(APP_GIMBAL_CAN_ID_RADAR_SPEED,(uint8_t*)&cmd,8);
 app_gimbal_comm_process();NEAR(s_has_radar_command,1,0);
 test_comm_ms=100;app_gimbal_comm_process();NEAR(s_has_radar_command,0,0);
 NEAR(s_can_chassis_ramp.x,0,0);test_comm_ms=0;
}
int main(void){test_forward_timeout();test_ramp();test_spin();test_can();test_stop();test_spin_bypass();test_chassis_only_control();printf("PASS: %u assertions (ramp=%d)\n",assertions,SENTRY_CHASSIS_RAMP_ENABLE);return 0;}
