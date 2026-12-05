/** @file
 * @brief 草刈り出力の起動条件、可変抵抗の反映、状態送信をホストで検証する。
 */
#include <cassert>
#include "../src/main.cpp"

int main() {
    setup();
    assert(fake_pwm == 0);

    // 起動時につまみが最大でも、最小位置を確認するまでは停止する。
    for (fake_now = 1; fake_now <= 1000; ++fake_now) loop();
    assert(fake_pwm == 0 && waiting_for_minimum);
    assert(Serial.lines == 100);
    assert(Serial.motor_lines == 20);
    assert(Serial.last_motor_line == "P,1000,255,1023,191,0,1");

    // 途中でつまみを上げると、最小位置を確認する時間を数え直す。
    fake_adc = 0;
    for (; fake_now <= 1150; ++fake_now) loop();
    fake_adc = 512;
    for (; fake_now <= 1200; ++fake_now) loop();
    assert(fake_pwm == 0 && waiting_for_minimum);
    fake_adc = ADC_STOP_MAX;
    for (; fake_now <= 1500; ++fake_now) loop();
    assert(fake_pwm == 0 && waiting_for_minimum);
    for (; fake_now <= 1510; ++fake_now) loop();
    assert(fake_pwm == 0 && !waiting_for_minimum);

    // USBへ送信できなくてもA0だけで速度を操作する。
    Serial.space = 0;
    fake_adc = 512;
    for (; fake_now <= 1550; ++fake_now) loop();
    assert(fake_pwm == 95);
    Serial.space = 63;
    loop();
    assert(Serial.last_motor_line == "P,1551,127,512,95,95,0");
    fake_adc = ADC_MAX;
    for (++fake_now; fake_now <= 1560; ++fake_now) loop();
    assert(fake_pwm == MAX_MOTOR_PWM);
    fake_adc = 0;
    for (; fake_now <= 1570; ++fake_now) loop();
    assert(fake_pwm == 0);

    // 保持とジョグは草刈りの出力に影響せず、端点を越えない。
    auto send = [](const char *text) {
        while (*text) Serial.input.push_back(*text++);
        Serial.input.push_back('\n');
        loop();
    };
    send("S HOLD");
    assert(servo_held);
    const int start = held_angle_deg;
    send("S JOG 1");
    assert(held_angle_deg == (start < MAX_ANGLE_DEG ? start + 1 : start));
    for (int i = 0; i < 100; ++i) send("S JOG -1");
    assert(held_angle_deg == MIN_ANGLE_DEG && fake_pwm == 0);
    send("S RESUME");
    assert(!servo_held);
    const auto resumed = calculate_servo_state(fake_now - sweep_origin_ms);
    assert(fabsf(resumed.angle_deg - MIN_ANGLE_DEG) < 0.1f);

    for (unsigned long t = 0; t < 2000; ++t) {
        const auto state = calculate_servo_state(t);
        assert(state.angle_deg >= 70 && state.angle_deg <= 110);
    }

    send("S ZERO 87");
    assert(EEPROM.value == 255);  // 往復動作中は保存しない。
    send("S HOLD");
    for (int i = 0; i < 40; ++i) send("S JOG -1");
    send("S ZERO 70");
    assert(EEPROM.value == 255);  // 振幅を確保できない端点は拒否する。
    for (int i = 0; i < 17; ++i) send("S JOG 1");
    send("S ZERO 88");
    assert(EEPROM.value == 255);  // 操作者が見た角度と実際の保持指令が異なる。
    send("S ZERO 87");
    assert(EEPROM.value == 87 && servo_held && held_angle_deg == 87);
    saved_center_deg = 0;
    load_servo_center();
    assert(sweep_center_deg() == 87 && sweep_amplitude_deg() == 17);
    assert(fabsf(calculate_servo_state(500).angle_deg - 87) < 0.1f);
    send("S RESUME");
    assert(fabsf(calculate_servo_state(fake_now - sweep_origin_ms).angle_deg - 87) < 0.1f);
    EEPROM.value = 0;
    load_servo_center();
    assert(sweep_center_deg() == 90);

    send("S SWEEP 12 30");
    assert(sweep_period_ds == 20);  // 動作中は書き込まない。
    send("S HOLD");
    send("S SWEEP 12 101");
    assert(sweep_period_ds == 20);
    send("S SWEEP 12 30");
    assert(sweep_amplitude_deg() == 12 && sweep_period_ds == 30);
    requested_amplitude_deg = 1;
    sweep_period_ds = 10;
    load_sweep_settings();
    assert(sweep_amplitude_deg() == 12 && sweep_period_ds == 30);
    assert(fabsf(calculate_servo_state(0).angle_deg - 78) < 0.1f);
    assert(fabsf(calculate_servo_state(1500).angle_deg - 102) < 0.1f);
    assert(fabsf(calculate_servo_state(3000).angle_deg - 78) < 0.1f);
    held_angle_deg = 90;
    send("S RESUME");
    assert(fabsf(calculate_servo_state(fake_now - sweep_origin_ms).angle_deg - 90) < 0.1f);
    EEPROM.update(SWEEP_EEPROM_ADDRESS + 2, 0);
    load_sweep_settings();
    assert(sweep_amplitude_deg() == 20 && sweep_period_ds == 20);
}
