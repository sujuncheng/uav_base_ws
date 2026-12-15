/**
 * @file servo_6ch.ino
 * @brief 6路舵机控制 Arduino 固件
 *
 * 订阅 ROS 话题: /arduino_ros (std_msgs/Int32MultiArray)
 *   data[0..5] -> 引脚 {3, 5, 6, 9, 10, 11}, 范围 0~180°
 */

#include <Servo.h>
#include <ros.h>
#include <std_msgs/Int32MultiArray.h>

const int NUM_SERVOS = 6;
const int servo_pins[NUM_SERVOS] = {3, 5, 6, 9, 10, 11};
Servo servos[NUM_SERVOS];

ros::NodeHandle nh;

void messageCallback(const std_msgs::Int32MultiArray& msg) {
  if (msg.data_length < NUM_SERVOS) return;

  for (int i = 0; i < NUM_SERVOS; i++) {
    int angle = constrain(msg.data[i], 0, 180);
    servos[i].write(angle);
  }
}

ros::Subscriber<std_msgs::Int32MultiArray> sub("/arduino_ros", &messageCallback);

void setup() {
  nh.initNode();
  nh.subscribe(sub);
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(servo_pins[i]);
    servos[i].write(90);
  }
}

void loop() {
  nh.spinOnce();
  delay(10);
}
