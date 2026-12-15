#define main chassis_regression_main
#include "test_chassis_pr15.c"
#undef main

static void model_unit_tests(void)
{
    app_sentry_power_model_config_t c = APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG;
    app_sentry_power_model_result_t r;
    int16_t amps[4]={0}, rpm[4]={0};
    app_sentry_power_model_evaluate(&c,amps,rpm,0,0,0,100,&r);
    NEAR(r.total_w,4.708f,.0001f); NEAR(r.inputs_seen,0,0);NEAR(r.calibrated,0,0);
    c.drive=(app_sentry_power_coeffs_t){2,3,4};
    c.steer=(app_sentry_power_coeffs_t){5,6,7};
    c.drive_feedback_a_per_lsb=1; c.steer_feedback_a_per_lsb=1;c.idle_w=1;
    amps[0]=2;rpm[0]=60; amps[1]=-2;rpm[1]=-60;
    amps[2]=-3;rpm[2]=60; amps[3]=4;rpm[3]=0;
    float w=2*LIB_PI;
    app_sentry_power_model_evaluate(&c,amps,rpm,15,48,1,100,&r);
    NEAR(r.drive_w,2*(2*2*w+3*4+4*w*w),.001f);
    NEAR(r.steer_w,6*9+7*w*w+6*16,.001f);
    NEAR(r.features[0][0],4*w,.0001f);NEAR(r.features[1][0],0,0);
    NEAR(r.total_w,1+r.drive_w+r.steer_w,.001f);
    NEAR(r.model_minus_measured_w,r.total_w-48,.001f);
    NEAR(r.comparison_ready,0,0);
    c.measured_scope_confirmed=1;c.feedback_current_scale_confirmed=1;c.coefficients_calibrated=1;
    app_sentry_power_model_evaluate(&c,amps,rpm,15,48,1,100,&r);
    NEAR(r.comparison_ready,1,0); NEAR(r.calibrated,1,0);
    NEAR(r.estimated_over_limit_w,r.total_w-100,.001f);
    c.drive.a=-1;
    app_sentry_power_model_evaluate(&c,amps,rpm,15,48,1,100,&r); NEAR(r.calculation_ok,0,0);
    {uint32_t bits=0x7fc00000U; memcpy(&c.drive.a,&bits,4);}
    app_sentry_power_model_evaluate(&c,amps,rpm,15,48,1,100,&r); NEAR(r.calculation_ok,0,0);
}

static void model_integration_tests(void)
{
    uint8_t motor[8]={0,0,0,60,0x20,0,25,0};
    uint8_t meter[8]={0x60,0x09,0xc8,0,0xff,0xff,0xff,0xff}; /* 24 V, 2 A */
    memset(&s_motor_state,0,sizeof(s_motor_state));memset(&s_motion_state,0,sizeof(s_motion_state));
    s_power_state.model_config=(app_sentry_power_model_config_t)APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG;
    app_sentry_chassis_init();
    for(unsigned i=0;i<4;++i) on_motor_feedback(i<2?0x201U+i:0x205U+i-2,motor,8);
    on_power_measure_feedback(0x212,meter,8);
    memset(&test_rx,0,sizeof(test_rx)); test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_power_state.model.inputs_seen,1,0); NEAR(s_power_state.model.meter_seen,1,0);
    NEAR(s_power_state.model.current_a[0],10,.0001f);
    NEAR(s_power_state.model.current_a[2],1.5f,.0001f);
    NEAR(s_power_state.model.rotor_rad_s[0],2*LIB_PI,.0001f); /* No reduction of 19. */
    NEAR(s_power_state.model.measured_raw_w,48,.0001f);
    NEAR(s_power_state.model.calibrated,0,0);NEAR(s_power_state.model.comparison_ready,0,0);
    for(unsigned i=0;i<4;++i) NEAR(s_motor_state.current[i],0,0); /* Observation never drives motors. */
    NEAR(s_power_state.model.motor_power_w[2]>0,1,0); /* Real holding/steering feedback survives ESTOP reset. */
    app_sentry_chassis_init(); power_update();
    NEAR(s_power_state.model.inputs_seen,0,0);NEAR(s_power_state.model.meter_seen,0,0);
}
int main(void)
{
    model_unit_tests(); model_integration_tests();
    puts("PASS: power units, sign/braking convention, holding losses, groups, calibration flags, CAN integration, ESTOP isolation");
    return chassis_regression_main();
}
