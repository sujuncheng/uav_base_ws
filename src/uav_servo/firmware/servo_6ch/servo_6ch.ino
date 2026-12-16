// 6 路固件。命令 [正整数 ID, 各通道角度]，回执仅表示已写入驱动。
#include <Servo.h>
#include <ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>

const uint8_t PINS[] = {3, 5, 6, 9, 10, 11};
const uint8_t CHANNELS = sizeof(PINS) / sizeof(PINS[0]);
Servo servos[CHANNELS];
// 仅一收一发，给协商帧、命令与回执预留空间，减少 AVR 静态 RAM 占用。
ros::NodeHandle_<ArduinoHardware, 2, 2, 160, 160> nh;
std_msgs::Int32 ack;
ros::Publisher ack_pub("/uav_servo/ack", &ack);
int32_t last_id = 0;
uint8_t previous[CHANNELS];

void command(const std_msgs::Int32MultiArray& msg) {
  if (msg.data_length != CHANNELS + 1 || msg.data[0] <= 0) return;
  const int32_t id = msg.data[0];
  for (uint8_t i = 0; i < CHANNELS; ++i) {
    const int32_t angle = msg.data[i + 1];
    if (angle < 0 || angle > 180 || (id == last_id && angle != previous[i])) return;
  }
  if (id != last_id) {
    for (uint8_t i = 0; i < CHANNELS; ++i) {
      previous[i] = msg.data[i + 1];
      servos[i].write(previous[i]);
    }
    last_id = id;
  }
  ack.data = id;
  ack_pub.publish(&ack);
}
ros::Subscriber<std_msgs::Int32MultiArray> sub("/uav_servo/command", &command);

void setup() {
  for (uint8_t i = 0; i < CHANNELS; ++i) {
    servos[i].attach(PINS[i]);
    servos[i].write(90);
  }
  nh.initNode();
  nh.advertise(ack_pub);
  nh.subscribe(sub);
}

void loop() {
  nh.spinOnce();
  delay(10);
}
