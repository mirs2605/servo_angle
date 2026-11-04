#include <Arduino.h>
#include <Servo.h>
#include <math.h>

// --- 設定項目（定数） ---
const int SERVO_PIN = 9;                 // サーボ信号ピン
const int SERVO_UPDATE_INTERVAL_MS = 20; // サーボ目標角度を更新する周期 [ms] (50Hz)
const int STATE_PUBLISH_FREQ_HZ = 10;    // LiDARとの角度データ同期周波数 [Hz]
const int STATE_PUBLISH_INTERVAL_MS = 1000 / STATE_PUBLISH_FREQ_HZ; // 100ms

// 動作設定
const int MIN_ANGLE_DEG = 70;            // 最小指令角度 [度]。中央90度から-20度
const int MAX_ANGLE_DEG = 110;           // 最大指令角度 [度]。中央90度から+20度
const float SWEEP_TIME_SEC = 1.0f;       // 片道1秒、往復2秒

Servo servo;

/**
 * @brief 指定時刻の正弦波サーボ角度と角速度を計算する
 */
struct ServoState
{
	float angle_deg;
	float velocity_deg_s;
};

ServoState calculate_servo_state(unsigned long timestamp_ms) {
	// 1往復は2 * SWEEP_TIME_SEC。端点で速度が0になる正弦波にする。
	const float period_sec = SWEEP_TIME_SEC * 2.0f;
	const float t = timestamp_ms / 1000.0f;
	const float phase = fmodf(t, period_sec) / period_sec;
	const float center = (MIN_ANGLE_DEG + MAX_ANGLE_DEG) * 0.5f;
	const float amplitude = (MAX_ANGLE_DEG - MIN_ANGLE_DEG) * 0.5f;
	const float omega = 2.0f * PI / period_sec;
	const float phase_rad = 2.0f * PI * phase;
	return {
		center - amplitude * cosf(phase_rad),
		amplitude * omega * sinf(phase_rad)
	};
}

/**
 * @brief タイムスタンプと角度をシリアル通信でPCへ送信
 */
void send_data_to_pc(unsigned long timestamp_ms, float angle_deg, float velocity_deg_s) {
	// 例: "TIMESTAMP,ANGLE_DEG,ANGULAR_VELOCITY_DEG_S" 形式
	Serial.print(timestamp_ms);
	Serial.print(",");
	Serial.print(angle_deg, 4);
	Serial.print(",");
	Serial.println(velocity_deg_s, 4);
}

void setup() {
	Serial.begin(115200);
	servo.attach(SERVO_PIN, 500, 2400);
	servo.write(static_cast<int>(calculate_servo_state(millis()).angle_deg + 0.5f));
}

void loop() {
	static unsigned long last_servo_update = 0;
	static unsigned long last_state_publish = 0;
	static ServoState current_servo_state{MIN_ANGLE_DEG, 0.0f};
	unsigned long now = millis();

	// サーボの軌道更新はシリアル通信と独立して50Hzで実行する。
	if (now - last_servo_update >= SERVO_UPDATE_INTERVAL_MS) {
		last_servo_update = now;
		current_servo_state = calculate_servo_state(now);
		servo.write(static_cast<int>(current_servo_state.angle_deg + 0.5f));
	}

	// LiDARの公称10Hzに合わせ、角度サンプルだけを100msごとに送る。
	if (now - last_state_publish >= STATE_PUBLISH_INTERVAL_MS) {
		last_state_publish = now;
		current_servo_state = calculate_servo_state(now);
		send_data_to_pc(now, current_servo_state.angle_deg, current_servo_state.velocity_deg_s);
	}
}
