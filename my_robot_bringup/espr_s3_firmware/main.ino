#include <micro_ros_arduino.h>
#include <ESP32Servo.h>
#include <geometry_msgs/msg/twist.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

// --- ピン配置設定 ---
#define PIN_PWMA  1   // モーター速度制御
#define PIN_AIN1  2   // モーター方向1
#define PIN_AIN2  4   // モーター方向2
#define PIN_STBY  8   // スタンバイ解除
#define PIN_SERVO 10  // サーボ信号線

Servo steeringServo;
int currentAngle = 90; // 初期値

// micro-ROS用オブジェクト
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// ラズパイから速度命令が届いた時の処理
void subscription_callback(const void * msin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msin;

  // --- 1. 駆動系制御 (TB6612FNG) ---
  float x = msg->linear.x;
  
  // スタンバイ解除 (念のため毎回HIGH)
  digitalWrite(PIN_STBY, HIGH);

  if (x > 0.05) { // 前進
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
  } else if (x < -0.05) { // 後退
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
  } else { // 停止
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
  }
  
  // 速度(PWM)設定：シミュレーション値 1.0 = PWM 200程度に変換
  int pwmVal = constrain(abs(x) * 200, 0, 255);
  analogWrite(PIN_PWMA, pwmVal);

  // --- 2. ステアリング制御 (MG995: 相対角制御) ---
  float z = msg->angular.z;
  if (abs(z) > 0.05) { // 旋回命令がある時だけ
    // zが正なら左(加算)、負なら右(減算)
    int step = (z > 0) ? 2 : -2; 
    currentAngle = constrain(currentAngle + step, 60, 120); // 限界角を60-120に制限
    steeringServo.write(currentAngle);
  }
}

void setup() {
  set_microros_transports();

  // ピンモード設定
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  
  // 初期状態：スタンバイ解除
  digitalWrite(PIN_STBY, HIGH);

  // サーボ初期化
  steeringServo.attach(PIN_SERVO);
  steeringServo.write(currentAngle);

  // micro-ROS初期化
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "car_controller", "", &support);
  
  // cmd_vel トピックを購読
  rclc_subscription_init_default(
    &subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &subscriber, &msg, &subscription_callback, ON_NEW_DATA);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}