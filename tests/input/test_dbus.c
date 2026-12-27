#include "stubs/dbus_fixture.h"

static void good_frame(void)
{
    pack((uint16_t[]){364, 1024, 1543, 1684}, 1234, DRV_DBUS_SWITCH_UP, DRV_DBUS_SWITCH_MIDDLE);
    frame[6] = 0xFE;
    frame[7] = 0xFF;
    frame[12] = 1;
    frame[14] = 0xA5;
}

static void expect_empty(drv_dbus_rx_status_t expected)
{
    drv_dbus_data_t data;
    memset(&data, 0xFF, sizeof(data));
    assert(drv_dbus_port_read_snapshot(&data, NULL) == expected);
    assert(!data.rc.ch[0] && !data.mouse.left && !data.keyboard.w);
    assert(drv_dbus_port_get_data() == NULL);
}

static void test_decode(void)
{
    drv_dbus_data_t data;
    for (unsigned axis = 0; axis < 4; ++axis) {
        uint16_t ch[] = {364, 1023, 1025, 1684};
        for (unsigned raw = 0; raw < 2048; ++raw) {
            ch[axis] = raw;
            pack(ch, 1024, 1, 2);
            drv_dbus_decode(frame, &data);
            assert(!memcmp(data.rc.ch, ch, sizeof(ch)));
        }
    }
    for (unsigned raw = 0; raw <= UINT16_MAX; ++raw) {
        pack((uint16_t[]){364, 1024, 1684, 1024}, raw, 3, 2);
        drv_dbus_decode(frame, &data);
        assert(data.rc.rolling_wheel == raw);
    }
    for (unsigned switches = 0; switches < 16; ++switches) {
        const unsigned s1 = switches >> 2, s2 = switches & 3;
        pack((uint16_t[]){0, 0, 0, 0}, 0, s1, s2);
        drv_dbus_decode(frame, &data);
        assert(data.rc.s1 == s1 && data.rc.s2 == s2);
    }
}

static void test_snapshot(void)
{
    uint32_t age;
    drv_dbus_data_t data;
    drv_dbus_port_init();
    now_ms = UINT32_MAX - 5U;
    assert(drv_dbus_port_read_snapshot(NULL, &age) == DRV_DBUS_WAITING && age == UINT32_MAX);
    expect_empty(DRV_DBUS_WAITING);
    good_frame();
    receive(sizeof(frame));
    UART_HandleTypeDef other = {0};
    idle(&other);
    now_ms += DRV_DBUS_TIMEOUT_MS - 1U;
    primask = 1U;
    assert(drv_dbus_port_read_snapshot(&data, &age) == DRV_DBUS_VALID);
    assert(primask == 1U && age == DRV_DBUS_TIMEOUT_MS - 1U);
    primask = 0U;
    assert(data.rc.ch[0] == 364);
    assert(data.mouse.x == -2 && data.mouse.left && data.keyboard.w && data.keyboard.a && data.keyboard.ctrl);
    assert(drv_dbus_port_get_data()->rc.rolling_wheel == 1234);
    ++now_ms;
    expect_empty(DRV_DBUS_TIMEOUT);
    now_ms = UINT32_MAX - 5U; /* 再次回绕也不能复活旧帧。 */
    expect_empty(DRV_DBUS_TIMEOUT);
    now_ms = 0U;
    receive(sizeof(frame));
    now_ms = 1U;
    idle_on_restore = true; /* 解除屏蔽瞬间收到空帧，本次快照仍须完全属于上一帧。 */
    assert(drv_dbus_port_read_snapshot(&data, &age) == DRV_DBUS_VALID);
    assert(!idle_on_restore && !primask && age == 1U && data.rc.rolling_wheel == 1234);
    expect_empty(DRV_DBUS_INVALID);
    assert(drv_dbus_port_read_snapshot(NULL, &age) == DRV_DBUS_INVALID && !age);
    now_ms += DRV_DBUS_TIMEOUT_MS;
    expect_empty(DRV_DBUS_TIMEOUT);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());
    drv_dbus_port_init();
    expect_empty(DRV_DBUS_WAITING);
}

/* No board ID, App headers, mandatory switch, or enumeration of target quantities. */
static void test_bindings(void)
{
    struct { float speed, spin, extension; } cmd = {0};
    volatile float unrelated = 42.0f;
    const drv_dbus_binding_t bindings[] = {
        {RC_CH0, &cmd.speed, 3.0f},
        {RC_WHEEL, &cmd.spin, -10.0f},
        {RC_S1, &cmd.extension, 0.25f},
    };
    drv_dbus_port_init();
    assert(DRV_DBUS_UPDATE(bindings) == DRV_DBUS_WAITING);
    pack((uint16_t[]){1354, 0, 0, 0}, 364, 2, 0);
    receive(18);
    assert(DRV_DBUS_UPDATE(bindings) == DRV_DBUS_VALID);
    assert(cmd.speed == 1.5f && cmd.spin == 10.0f && cmd.extension == -0.25f);
    const drv_dbus_data_t *rc = drv_dbus_port_get_data();
    assert(rc && drv_dbus_select(rc, RC_S1, 10, 20, 30) == 30);
    assert(drv_dbus_value(rc, RC_CH0) == 0.5f);

    /* A single switch can be the entire control scheme. */
    pack((uint16_t[]){0, 0, 0, 0}, 0, 1, 0);
    receive(18);
    /* A new UART frame must not mix a new switch with a previous speed. */
    cmd.speed = 0.0f;
    DRV_DBUS_APPLY(rc, bindings);
    assert(cmd.speed == 1.5f && drv_dbus_select(rc, RC_S1, 0.45f, 0.2f, -0.1f) == -0.1f);
    assert(DRV_DBUS_UPDATE(bindings) == DRV_DBUS_VALID);
    assert(!cmd.speed && !cmd.spin && cmd.extension == 0.25f);
    now_ms += DRV_DBUS_TIMEOUT_MS;
    assert(DRV_DBUS_UPDATE(bindings) == DRV_DBUS_TIMEOUT);
    assert(!cmd.speed && !cmd.spin && !cmd.extension && unrelated == 42.0f);

    /* Any physical input can drive any target, and one input may drive several targets. */
    drv_dbus_data_t data = {0};
    for (int input = RC_CH0; input <= RC_S2; ++input) {
        drv_dbus_binding_t pair[] = {{input, &cmd.speed, 8.0f}, {input, &cmd.spin, -2.0f}};
        for (int direction = -1; direction <= 1; ++direction) {
            memset(&data, 0, sizeof(data));
            if (input <= RC_CH3) data.rc.ch[input - RC_CH0] = 1024 + direction * 660;
            else if (input == RC_WHEEL) data.rc.rolling_wheel = 1024 + direction * 660;
            else {
                uint8_t pos = direction > 0 ? 1 : direction < 0 ? 2 : 3;
                if (input == RC_S1) data.rc.s1 = pos;
                else data.rc.s2 = pos;
            }
            drv_dbus_apply(&data, pair, 2);
            assert(cmd.speed == direction * 8.0f && cmd.spin == direction * -2.0f);
            assert(drv_dbus_select(&data, input, 11, 7, -33) ==
                   (direction > 0 ? 11 : direction < 0 ? -33 : 7));
            assert(drv_dbus_select(&data, input, 0.45f, 0.2f, -0.1f) ==
                   (direction > 0 ? 0.45f : direction < 0 ? -0.1f : 0.2f));
        }
    }
    DRV_DBUS_APPLY(NULL, bindings);
    assert(!cmd.speed && !cmd.spin && !cmd.extension);
    assert(drv_dbus_select(NULL, RC_CH0, 1, 2, 3) == 0);
    assert(drv_dbus_select(NULL, RC_S1, 0.45f, 0.2f, -0.1f) == 0.0f);
    assert(drv_dbus_value(NULL, RC_WHEEL) == 0);
}

static void test_selection(void)
{
    drv_dbus_data_t frame_data = {0};
    frame_data.rc.s1 = DRV_DBUS_SWITCH_UP;
    frame_data.rc.s2 = DRV_DBUS_SWITCH_DOWN;
    /* Keep 32-bit integer precision, including when another call uses decimal levels. */
    assert(drv_dbus_select(&frame_data, RC_S1, INT32_MAX, 0, INT32_MIN) == INT32_MAX);
    assert(drv_dbus_select(&frame_data, RC_S2, INT32_MAX, 0, INT32_MIN) == INT32_MIN);
    assert(drv_dbus_select(&frame_data, RC_NONE, 1, 0.5f, -1) == 0.0f);
    assert(drv_dbus_select(&frame_data, RC_CH1, 1, 0.5f, -1) == 0.0f);
    frame_data.rc.ch[1] = 1024;
    int calls = 0;
    assert(drv_dbus_select(&frame_data, RC_CH1, 1, 0.5 * ++calls, -1) == 0.5f);
    assert(calls == 1);

    volatile float target = 0.0f;
    const drv_dbus_binding_t rows[] = {{RC_S1, &target, 4.0f}, {RC_S2, &target, 2.0f}};
    DRV_DBUS_APPLY(&frame_data, rows);
    assert(target == -2.0f);
    frame_data.rc.s2 = 0;
    DRV_DBUS_APPLY(&frame_data, rows);
    assert(target == 0.0f);
}

static void test_bad_frames(void)
{
    good_frame();
    for (unsigned len = 0; len <= 2 * sizeof(frame); ++len) {
        receive(sizeof(frame));
        assert(drv_dbus_port_get_data());
        receive(len);
        if (len == sizeof(frame)) {
            assert(drv_dbus_port_get_data());
        } else {
            expect_empty(DRV_DBUS_INVALID);
        }
    }
    remain = UINT16_MAX;
    idle(&huart3);
    expect_empty(DRV_DBUS_INVALID);
    memset(frame, 0, sizeof(frame));
    receive(sizeof(frame));
    expect_empty(DRV_DBUS_INVALID);
    memset(frame, 0xFF, sizeof(frame));
    receive(sizeof(frame));
    expect_empty(DRV_DBUS_INVALID);
    good_frame();
    frame[13] = 2U;
    receive(sizeof(frame));
    expect_empty(DRV_DBUS_INVALID);
}

static void test_recovery(void)
{
    good_frame();
    const uint32_t flags[] = {UART_FLAG_PE, UART_FLAG_FE, UART_FLAG_NE, UART_FLAG_ORE, UART_FLAG_RXNE};
    for (unsigned i = 0; i < sizeof(flags) / sizeof(flags[0]); ++i) {
        receive(sizeof(frame));
        assert(drv_dbus_port_get_data());
        usart.SR = flags[i];
        receive(sizeof(frame));
        expect_empty(DRV_DBUS_INVALID);
    }
    receive(sizeof(frame));
    huart3.ErrorCode = HAL_UART_ERROR_DMA;
    expect_empty(DRV_DBUS_INVALID); /* HAL 已报错，IDLE 未到。 */
    idle(&huart3);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());
    huart3.RxState = HAL_UART_STATE_READY; /* 超长帧触发 DMA 完成。 */
    expect_empty(DRV_DBUS_INVALID);
    idle(&huart3);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());

    stop_result = HAL_TIMEOUT;
    receive(sizeof(frame));
    expect_empty(DRV_DBUS_INVALID);
    stop_result = HAL_OK;
    idle(&huart3);
    expect_empty(DRV_DBUS_INVALID);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());

    start_result = HAL_BUSY;
    receive(sizeof(frame));
    expect_empty(DRV_DBUS_INVALID);
    assert(huart3.RxState == HAL_UART_STATE_READY);
    start_result = HAL_OK;
    expect_empty(DRV_DBUS_INVALID); /* 成功重启后，仍须等新帧。 */
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());

    start_result = HAL_ERROR;
    receive(sizeof(frame));
    start_result = HAL_OK;
    usart.SR = UART_FLAG_RXNE; /* 停收时已经有字节抵达，不能从帧中间启动。 */
    expect_empty(DRV_DBUS_INVALID);
    assert(huart3.RxState == HAL_UART_STATE_READY);
    idle(&huart3);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());

    huart3.hdmarx = NULL;
    drv_dbus_port_init();
    expect_empty(DRV_DBUS_INVALID);
    huart3.hdmarx = &remain;
    expect_empty(DRV_DBUS_INVALID);
    receive(sizeof(frame));
    assert(drv_dbus_port_get_data());
}

int main(void)
{
    test_decode();
    test_snapshot();
    test_bindings();
    test_selection();
    test_bad_frames();
    test_recovery();
    puts("PASS: DBUS direct bindings, decode, atomic snapshots, timeout, length checks and UART/DMA recovery");
    return 0;
}
