/** @file
 * @brief Unoで草刈りMD10CをD5/D7、首振りサーボをD9から制御する。
 * 草刈り出力はA0の可変抵抗で操作する。起動時は最小位置を確認するまで出力0。
 * USBへ角度指令CSVを100 Hz、可変抵抗と草刈りPWM設定値をP行で20 Hz目標で送る。
 */
#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// --- 設定項目（定数） ---
const int SERVO_PIN = 9;                 // サーボ信号ピン
const int SERVO_UPDATE_INTERVAL_MS = 20; // サーボ目標角度を更新する周期 [ms] (50Hz)
const int STATE_PUBLISH_FREQ_HZ = 100;    // 指令角度の送信周波数 [Hz]
const int STATE_PUBLISH_INTERVAL_MS = 1000 / STATE_PUBLISH_FREQ_HZ; // 10 ms

// 動作設定
const int MIN_ANGLE_DEG = 70;            // 最小指令角度 [度]。中央90度から-20度
const int MAX_ANGLE_DEG = 110;           // 最大指令角度 [度]。中央90度から+20度
constexpr int DEFAULT_CENTER_DEG = 90;
constexpr int CENTER_EEPROM_ADDRESS = 0;
constexpr int SWEEP_EEPROM_ADDRESS = 1;
constexpr int DEFAULT_PERIOD_DS = 20;  // 往復時間 [0.1 s]
constexpr int MIN_PERIOD_DS = 10;
constexpr int MAX_PERIOD_DS = 100;
constexpr int MAX_AMPLITUDE_DEG = 20;

// Timer1はServoが使用するため、草刈りPWMはTimer0のD5へ出す。
constexpr uint8_t MOTOR_PWM_PIN = 5;
constexpr uint8_t MOTOR_DIR_PIN = 7;
constexpr uint8_t MOTOR_VOLUME_PIN = A0;
constexpr unsigned long MOTOR_UPDATE_MS = 10;
constexpr int MAX_MOTOR_PWM = 191; // 255 × 0.75を切り捨てる。
constexpr unsigned long MOTOR_PUBLISH_MS = 50;
constexpr int ADC_MAX = 1023;
constexpr int ADC_STOP_MAX = 8; // つまみの最小位置に約0.8%の停止範囲を設ける。
constexpr unsigned long MINIMUM_HOLD_MS = 300;
int volume_adc = 0; // A0の直近の読取り値 [0, 1023]。
int volume_pwm = 0;
int applied_motor_pwm = 0; // D5へ設定した値。電圧・回転数の実測値ではない。
bool waiting_for_minimum = true;
bool minimum_detected = false;
unsigned long minimum_since_ms = 0;

// 起動時はA0の最小位置が連続するまで駆動を許可しない。
void update_motor(unsigned long now) {
    volume_adc = analogRead(MOTOR_VOLUME_PIN);
    const bool at_minimum = volume_adc <= ADC_STOP_MAX;
    if (waiting_for_minimum) {
        if (!at_minimum) {
            minimum_detected = false;
        } else if (!minimum_detected) {
            minimum_detected = true;
            minimum_since_ms = now;
        } else if (now - minimum_since_ms >= MINIMUM_HOLD_MS) {
            waiting_for_minimum = false;
        }
    }
    volume_pwm = at_minimum ? 0 : static_cast<long>(volume_adc) * MAX_MOTOR_PWM / ADC_MAX;
    applied_motor_pwm = waiting_for_minimum ? 0 : volume_pwm;
    analogWrite(MOTOR_PWM_PIN, applied_motor_pwm);
}

/**
 * @brief 可変抵抗入力と草刈り出力をPで始まるCSV行で送る。
 * @param now 起動後時刻 [ms]。ADC値は直近の10 ms周期の読取り値。
 * @return 送信バッファへ格納した場合true。空き不足時はfalseで送信しない。
 */
bool send_motor_state(unsigned long now) {
    // 最大38 byte以下。角度送信後に空きが戻るまで、呼出し側が再試行する。
    if (Serial.availableForWrite() < 40) return false;
    Serial.print("P,");
    Serial.print(now);
    Serial.print(",");
    Serial.print(volume_adc <= ADC_STOP_MAX ? 0 : static_cast<long>(volume_adc) * 255 / ADC_MAX);
    Serial.print(",");
    Serial.print(volume_adc);
    Serial.print(",");
    Serial.print(volume_pwm);
    Serial.print(",");
    Serial.print(applied_motor_pwm);
    Serial.print(",");
    Serial.println(waiting_for_minimum ? 1 : 0);
    return true;
}

Servo servo;
bool servo_held = false;
int held_angle_deg = DEFAULT_CENTER_DEG;
int sweep_period_ds = DEFAULT_PERIOD_DS;
int requested_amplitude_deg = MAX_AMPLITUDE_DEG;
bool sweep_settings_saved = false;
int saved_center_deg = 0;  // 0はEEPROMに有効な校正値がないことを示す。

/** @brief 保存済みの水平角 [deg] を返す。未校正時は90°を返す。 */
int sweep_center_deg() {
    return saved_center_deg == 0 ? DEFAULT_CENTER_DEG : saved_center_deg;
}

/** @brief 70〜110°の範囲に収まる対称な首振りの片側振幅 [deg] を返す。 */
static int maximum_amplitude_deg() {
    // 中心の両側を同じ角度だけ動かし、機構の端点を越えない。
    const int center = sweep_center_deg();
    const int below = center - MIN_ANGLE_DEG;
    const int above = MAX_ANGLE_DEG - center;
    return below < above ? below : above;
}

/** @brief 保存した振幅を水平位置からの可動範囲内に制限して返す [deg]。 */
int sweep_amplitude_deg() {
    const int limit = maximum_amplitude_deg();
    return requested_amplitude_deg < limit ? requested_amplitude_deg : limit;
}

static uint8_t sweep_checksum(int amplitude, int period) {
    return static_cast<uint8_t>(amplitude ^ period ^ 0x80);
}

static void load_sweep_settings() {
    const int amplitude = EEPROM.read(SWEEP_EEPROM_ADDRESS);
    const int period = EEPROM.read(SWEEP_EEPROM_ADDRESS + 1);
    const int checksum = EEPROM.read(SWEEP_EEPROM_ADDRESS + 2);
    sweep_settings_saved = amplitude >= 1 && amplitude <= MAX_AMPLITUDE_DEG &&
        period >= MIN_PERIOD_DS && period <= MAX_PERIOD_DS &&
        checksum == sweep_checksum(amplitude, period);
    if (sweep_settings_saved) {
        requested_amplitude_deg = amplitude;
        sweep_period_ds = period;
    } else {
        requested_amplitude_deg = MAX_AMPLITUDE_DEG;
        sweep_period_ds = DEFAULT_PERIOD_DS;
    }
}

static void save_sweep_settings(int amplitude, int period) {
    const uint8_t checksum = sweep_checksum(amplitude, period);
    if (EEPROM.read(SWEEP_EEPROM_ADDRESS) != amplitude ||
        EEPROM.read(SWEEP_EEPROM_ADDRESS + 1) != period ||
        EEPROM.read(SWEEP_EEPROM_ADDRESS + 2) != checksum) {
        // 書き込み途中で電源が切れた記録を起動時に採用しない。
        EEPROM.update(SWEEP_EEPROM_ADDRESS + 2, 0);
        EEPROM.update(SWEEP_EEPROM_ADDRESS, amplitude);
        EEPROM.update(SWEEP_EEPROM_ADDRESS + 1, period);
        EEPROM.update(SWEEP_EEPROM_ADDRESS + 2, checksum);
    }
    load_sweep_settings();
}

/** @brief EEPROMの保存角を読み、71〜109°以外は未校正として扱う。 */
void load_servo_center() {
    const int stored = EEPROM.read(CENTER_EEPROM_ADDRESS);
    saved_center_deg = (stored > MIN_ANGLE_DEG && stored < MAX_ANGLE_DEG) ? stored : 0;
}

unsigned long sweep_origin_ms = 0;
char command_line[20];
size_t command_length = 0;
bool discard_command = false;

/**
 * @brief 首振りの指令角度 [deg] と角速度 [deg/s]。実測値ではない。
 */
struct ServoState
{
	float angle_deg;
	float velocity_deg_s;
};

/**
 * @brief 起動後時刻から首振りの指令角度と解析的な角速度を求める。
 * @param timestamp_ms 起動からの経過時間 [ms]。
 * @return 70〜110度の指令角度と角速度 [deg/s]。軸の実測値ではない。
 */
ServoState calculate_servo_state(unsigned long timestamp_ms) {
	// 整数の経過時間で周期を取ってから位相を求める。
	const unsigned long period_ms = sweep_period_ds * 100UL;
	const float period_sec = period_ms / 1000.0f;
	const float phase = static_cast<float>(timestamp_ms % period_ms) / period_ms;
	const float center = sweep_center_deg();
	const float amplitude = sweep_amplitude_deg();
	const float omega = 2.0f * PI / period_sec;
	const float phase_rad = 2.0f * PI * phase;
	return {
		center - amplitude * cosf(phase_rad),
		amplitude * omega * sinf(phase_rad)
	};
}

/**
 * @brief 指令軌道の時刻・角度・角速度をCSVで送る。バッファ不足時は送らない。
 * @param timestamp_ms 指令軌道の時刻 [ms]。
 * @param angle_deg 指令角度 [deg]。
 * @param velocity_deg_s 指令角速度 [deg/s]。
 */
void send_data_to_pc(unsigned long timestamp_ms, float angle_deg, float velocity_deg_s) {
    // 最大行長は約32 byte。空き不足時は標本を捨て、送信待ちで制御を止めない。
    if (Serial.availableForWrite() < 40) return;
	// 例: "TIMESTAMP,ANGLE_DEG,ANGULAR_VELOCITY_DEG_S,SAVED_CENTER_DEG" 形式
	Serial.print(timestamp_ms);
	Serial.print(",");
	Serial.print(angle_deg, 4);
	Serial.print(",");
	Serial.print(velocity_deg_s, 4);
	Serial.print(",");
	Serial.println(saved_center_deg);
}

/**
 * @brief USBから首振り保持・微動・中心角の保存・再開の指令を受け付ける。
 * @param now 起動からの経過時間 [ms]。再開時に首振りの位相を合わせる。
 * @param current 現在のサーボ指令状態。保持開始時の角度に使う。
 * @details 不正な行は破棄する。中心角の保存は保持中の71〜109°で行う。
 */
void receive_servo_commands(unsigned long now, const ServoState & current) {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            command_line[command_length] = '\0';
            if (!discard_command) {
                if (strcmp(command_line, "S HOLD") == 0 && !servo_held) {
                    held_angle_deg = constrain(static_cast<int>(current.angle_deg + 0.5f), MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                    servo_held = true;
                } else if (servo_held && strcmp(command_line, "S JOG 1") == 0) {
                    held_angle_deg = constrain(held_angle_deg + 1, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                } else if (servo_held && strcmp(command_line, "S JOG -1") == 0) {
                    held_angle_deg = constrain(held_angle_deg - 1, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                } else if (servo_held && strncmp(command_line, "S ZERO ", 7) == 0) {
                    char *end = nullptr;
                    const long requested = strtol(command_line + 7, &end, 10);
                    if (*end == '\0' && requested == held_angle_deg &&
                        requested > MIN_ANGLE_DEG && requested < MAX_ANGLE_DEG) {
                        EEPROM.update(CENTER_EEPROM_ADDRESS, static_cast<uint8_t>(requested));
                        load_servo_center();
                    }
                } else if (servo_held && strncmp(command_line, "S SWEEP ", 8) == 0) {
                    char *after_amplitude = nullptr;
                    const long amplitude = strtol(command_line + 8, &after_amplitude, 10);
                    if (*after_amplitude == ' ') {
                        char *end = nullptr;
                        const long period = strtol(after_amplitude + 1, &end, 10);
                        if (*end == '\0' && amplitude >= 1 &&
                            amplitude <= maximum_amplitude_deg() &&
                            period >= MIN_PERIOD_DS && period <= MAX_PERIOD_DS) {
                            save_sweep_settings(amplitude, period);
                        }
                    }
                } else if (servo_held && strcmp(command_line, "S RESUME") == 0) {
                    // 新しい範囲内の最も近い位置に対応する位相から再開する。
                    const float phase = acosf(constrain(
                        static_cast<float>(sweep_center_deg() - held_angle_deg) /
                        sweep_amplitude_deg(), -1.0f, 1.0f));
                    sweep_origin_ms = now - static_cast<unsigned long>(phase * (sweep_period_ds * 100.0f) / (2.0f * PI));
                    servo_held = false;
                }
            }
            command_length = 0;
            discard_command = false;
        } else if (!discard_command) {
            if (command_length < sizeof(command_line) - 1) command_line[command_length++] = c;
            else { command_length = 0; discard_command = true; }
        }
    }
}

/** @brief 草刈りを出力0で初期化し、115200 baud通信と首振りを開始する。 */
void setup() {
    pinMode(MOTOR_PWM_PIN, OUTPUT);
    pinMode(MOTOR_DIR_PIN, OUTPUT);
    digitalWrite(MOTOR_DIR_PIN, LOW);
    analogWrite(MOTOR_PWM_PIN, 0);
    load_servo_center();
    load_sweep_settings();
	Serial.begin(115200);
	servo.attach(SERVO_PIN, 500, 2400);
	servo.write(static_cast<int>(calculate_servo_state(millis()).angle_deg + 0.5f));
}

/** @brief 10 ms周期の草刈り出力更新・角度送信、20 ms周期のサーボ更新、50 ms周期の草刈り状態送信を行う。 */
void loop() {
    static unsigned long last_motor_update = 0;
	static unsigned long last_servo_update = 0;
	static unsigned long last_state_publish = 0;
    static unsigned long last_motor_publish = 0;
    static unsigned long last_sweep_publish = 0;
	static ServoState current_servo_state{MIN_ANGLE_DEG, 0.0f};
	unsigned long now = millis();
    receive_servo_commands(now, current_servo_state);
    if (now - last_motor_update >= MOTOR_UPDATE_MS) {
        last_motor_update = now;
        update_motor(now);
    }

	// サーボの軌道更新はシリアル通信と独立して50Hzで実行する。
	if (now - last_servo_update >= SERVO_UPDATE_INTERVAL_MS) {
		last_servo_update = now;
		current_servo_state = servo_held ? ServoState{static_cast<float>(held_angle_deg), 0.0f} :
            calculate_servo_state(now - sweep_origin_ms);
		servo.write(static_cast<int>(current_servo_state.angle_deg + 0.5f));
	}

	// 指令軌道を10 msごとに送る。サーボ信号と実際の軸位置の更新周期とは異なる。
	if (now - last_state_publish >= STATE_PUBLISH_INTERVAL_MS) {
		last_state_publish = now;
		current_servo_state = servo_held ? ServoState{static_cast<float>(held_angle_deg), 0.0f} :
            calculate_servo_state(now - sweep_origin_ms);
		send_data_to_pc(now, current_servo_state.angle_deg, current_servo_state.velocity_deg_s);
	}
    if (now - last_motor_publish >= MOTOR_PUBLISH_MS && send_motor_state(now)) {
        last_motor_publish = now;
    }
    if (now - last_sweep_publish >= 100 && Serial.availableForWrite() >= 24) {
        last_sweep_publish = now;
        Serial.print("S,");
        Serial.print(sweep_amplitude_deg());
        Serial.print(",");
        Serial.print(sweep_period_ds);
        Serial.print(",");
        Serial.print(servo_held ? 1 : 0);
        Serial.print(",");
        Serial.print(requested_amplitude_deg);
        Serial.print(",");
        Serial.println(sweep_settings_saved ? 1 : 0);
    }
}
