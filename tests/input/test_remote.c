/* Real 18-byte UART input through the receiver, active profile and 1 kHz snapshot. */
#include "stubs/dbus_fixture.h"
#include "Config/remote_cfg.h"
#include <math.h>

static const app_remote_t *sample(const uint16_t ch[4], uint16_t wheel, uint8_t s1, uint8_t s2)
{
    pack(ch, wheel, s1, s2);
    frame[14] = 0x09U;
    receive(sizeof(frame));
    app_remote_update();
    return app_remote_get();
}

static inline void expect_axis(const app_remote_t *r, app_remote_axis_t axis, float expected)
{
    assert(app_remote_axis_valid(r, axis));
    assert(fabsf(r->axis[axis] - expected) < 1e-6f);
}

static void expect_inactive(const app_remote_t *r)
{
    assert(!r->valid_axes && !r->keys && r->launcher == APP_REMOTE_LAUNCHER_OFF);
    for (unsigned i = 0; i < APP_REMOTE_AXIS_COUNT; ++i) assert(r->axis[i] == 0.0f);
}

static void test_defaults(void)
{
    const uint16_t ch[4] = {1684, 694, 1354, 364};
    const app_remote_t *r = app_remote_get();
    assert(!r->online && r->source == APP_REMOTE_STOP);
    assert(app_remote_manual_data() == NULL);
    app_remote_update();
    assert(app_remote_manual_data() == NULL);
#if CURRENT_ROBOT == ROBOT_SENTRY && CURRENT_BOARD == BOARD_GIMBAL
    assert(!r->online && r->source == APP_REMOTE_CAN);
#else
    assert(!r->online && r->source == APP_REMOTE_STOP);
#endif
    for (unsigned s1 = 0; s1 < 4; ++s1) {
        for (unsigned s2 = 0; s2 < 4; ++s2) {
            sample(ch, 859, s1, s2);
#if CURRENT_ROBOT == ROBOT_SENTRY && CURRENT_BOARD == BOARD_GIMBAL
            assert(r->source == (s2 == 1 ? APP_REMOTE_DBUS : s2 == 3 ? APP_REMOTE_CAN : APP_REMOTE_STOP));
            if (s2 == 1) {
                expect_axis(r, APP_REMOTE_VX, 1.0f);
                expect_axis(r, APP_REMOTE_VY, -0.5f);
                expect_axis(r, APP_REMOTE_YAW, 0.5f);
                expect_axis(r, APP_REMOTE_PITCH, -1.0f);
                expect_axis(r, APP_REMOTE_OMEGA, -0.25f);
                assert(r->launcher == (s1 == 2 ? APP_REMOTE_LAUNCHER_FEED :
                                       s1 == 3 ? APP_REMOTE_LAUNCHER_SPIN : APP_REMOTE_LAUNCHER_OFF));
            }
#elif CURRENT_ROBOT == ROBOT_HERO && CURRENT_BOARD == BOARD_GIMBAL
            assert(r->source == (!s1 ? APP_REMOTE_STOP : s1 == 1 ? APP_REMOTE_DBUS : APP_REMOTE_AUTO));
            if (s1 == 1) {
#ifdef TEST_ARMORED_WHEEL
                expect_axis(r, APP_REMOTE_EXTENSION, -160.0f / 655.0f);
#else
                expect_axis(r, APP_REMOTE_EXTENSION, 1.0f);
#endif
                expect_axis(r, APP_REMOTE_LIFT, -325.0f / 655.0f);
                expect_axis(r, APP_REMOTE_YAW, 0.5f);
                expect_axis(r, APP_REMOTE_PITCH, -1.0f);
            }
#elif CURRENT_ROBOT == ROBOT_HERO && CURRENT_BOARD == BOARD_CHASSIS
            if (s1 != 3 || s2 == 0 || s2 == 2) {
                assert(r->source == APP_REMOTE_STOP);
            } else {
                assert(r->source == APP_REMOTE_DBUS);
                assert(r->frame == (s2 == 1 ? APP_REMOTE_FRAME_WORLD : APP_REMOTE_FRAME_BODY));
                expect_axis(r, APP_REMOTE_VX, -1.0f);
                expect_axis(r, APP_REMOTE_VY, -315.0f / 645.0f);
                expect_axis(r, APP_REMOTE_OMEGA, -1.0f);
            }
#elif CURRENT_ROBOT == ROBOT_NAVIGATION && CURRENT_BOARD == BOARD_CHASSIS
            if (s1 == 2) {
                assert(r->source == APP_REMOTE_CAN && r->frame == APP_REMOTE_FRAME_BODY);
            } else if (!s1 || !s2) {
                assert(r->source == APP_REMOTE_STOP);
            } else {
                assert(r->source == (s1 == 1 ? APP_REMOTE_GAMEPAD : APP_REMOTE_DBUS));
                assert(r->frame == (s2 == 1 ? APP_REMOTE_FRAME_WORLD :
                                    s2 == 3 ? APP_REMOTE_FRAME_BODY : APP_REMOTE_FRAME_HOLD));
                if (s1 == 3) {
                    expect_axis(r, APP_REMOTE_VX, -1.0f);
                    expect_axis(r, APP_REMOTE_VY, -0.5f);
                    expect_axis(r, APP_REMOTE_OMEGA, -1.0f);
                }
            }
#else
            assert(r->source == APP_REMOTE_STOP);
#endif
            if (r->source == APP_REMOTE_DBUS) {
                assert(r->online && app_input_read_keys(APP_INPUT_SOURCE_DBUS) == (APP_KEY_W | APP_KEY_D));
                assert(app_remote_manual_data() && app_remote_manual_data()->rc.s1 == s1);
            } else {
                assert(app_remote_manual_data() == NULL);
                expect_inactive(r);
            }
        }
    }
    assert(!app_input_read_keys(APP_INPUT_SOURCE_NONE) && !app_input_read_video_link_keys());
    assert(!app_input_read_keys(APP_INPUT_SOURCE_VIDEO_LINK));

#ifdef TEST_ARMORED_WHEEL
    /* The replacement cannot fall back to a deflected CH0, even when there is no wheel. */
    sample(ch, 0, 1, 3);
    assert(!app_remote_axis_valid(r, APP_REMOTE_EXTENSION) && r->axis[APP_REMOTE_EXTENSION] == 0.0f);
    expect_axis(r, APP_REMOTE_LIFT, -325.0f / 655.0f);
    sample(ch, 1024, 1, 3);
    expect_axis(r, APP_REMOTE_EXTENSION, 0.0f);
#endif

    /* A frame received mid-cycle may only affect the next control tick. */
    sample(ch, 1684, 3, 3);
    const app_remote_t saved = *r;
    receive(17);
    assert(r->source == saved.source && r->keys == saved.keys && r->valid_axes == saved.valid_axes);
    app_remote_update();
    assert(!r->online && r->source == APP_REMOTE_STOP);
    expect_inactive(r);
    sample(ch, 1684, 1, 1);
    now_ms += DRV_DBUS_TIMEOUT_MS;
    app_remote_update();
    assert(!r->online && r->source == APP_REMOTE_STOP);
    expect_inactive(r);
}

/* An extra mechanism uses only its own variables, without adding an APP_REMOTE_* axis. */
static void test_manual_binding(void)
{
#if CURRENT_ROBOT == ROBOT_SENTRY && CURRENT_BOARD == BOARD_CHASSIS
    assert(app_remote_manual_data() == NULL);
#else
    const uint16_t ch[] = {1684, 694, 1354, 364};
    const uint8_t manual = CURRENT_BOARD == BOARD_GIMBAL ? 1 : 3;
    float speed = 1.0f;
    const drv_dbus_binding_t controls[] = {{RC_WHEEL, &speed, 4.0f}};
    sample(ch, 1684, manual, manual);
    const drv_dbus_data_t *rc = app_remote_manual_data();
    assert(rc && rc->rc.rolling_wheel == 1684);
    pack(ch, 364, 2, 2);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data()->rc.rolling_wheel == 364);
    DRV_DBUS_APPLY(app_remote_manual_data(), controls);
    assert(speed == 4.0f && drv_dbus_select(rc, RC_S2, 1, 2, 3) == (manual == 1 ? 1 : 2));

    app_remote_update();
    assert(app_remote_get()->online && !app_remote_manual_data());
    DRV_DBUS_APPLY(app_remote_manual_data(), controls);
    assert(speed == 0.0f);
    sample(ch, 364, manual, manual);
    DRV_DBUS_APPLY(app_remote_manual_data(), controls);
    assert(speed == -4.0f);
    now_ms += DRV_DBUS_TIMEOUT_MS;
    app_remote_update();
    DRV_DBUS_APPLY(app_remote_manual_data(), controls);
    assert(speed == 0.0f && !app_remote_manual_data());
#endif
}

static void test_values(void)
{
    drv_dbus_data_t data = {0};
    for (int raw = 0; raw < 2048; ++raw) {
        data.rc.rolling_wheel = raw;
        const int d = raw - 1024;
        const bool in_range = raw >= 364 && raw <= 1684;
        float value;
        assert(drv_dbus_read_axis(&data, RC_WHEEL, 15, false, &value) == in_range);
        float expected = in_range ? copysignf(fmaxf(0.0f, fabsf((float)d) - 15.0f) / 645.0f, d) : 0.0f;
        assert(fabsf(value - expected) < 1e-6f);
        assert(drv_dbus_read_axis(&data, RC_WHEEL, 15, true, &value) == in_range);
        expected = in_range && (d < -15 || d > 15) ? d / 660.0f : 0.0f;
        assert(fabsf(value - expected) < 1e-6f);
        assert(drv_dbus_select(&data, RC_WHEEL, 1, 2, 3) ==
               (!in_range ? 0 : d >= 330 ? 1 : d <= -330 ? 3 : 2));
        assert(drv_dbus_select(&data, RC_WHEEL, 1, 0.25f, -1) ==
               (!in_range ? 0.0f : d >= 330 ? 1.0f : d <= -330 ? -1.0f : 0.25f));
    }
}

int main(void)
{
    drv_dbus_port_init();
    test_defaults();
    test_manual_binding();
    test_values();
    printf("PASS: DBUS robot=%d board=%d, switches, deadbands and manual inputs\n",
           CURRENT_ROBOT, CURRENT_BOARD);
    return 0;
}
