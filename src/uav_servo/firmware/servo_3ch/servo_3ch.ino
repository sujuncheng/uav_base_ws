/**
 * @file servo_3ch.ino
 * @brief 3路舵机控制 Arduino 固件
 *
 * 订阅 ROS 话题: /arduino_ros (geometry_msgs/Point)
 *   x -> 舵机1 (Pin 3), y -> 舵机2 (Pin 5), z -> 舵机3 (Pin 6), 范围 0~180°
 */

#include <Servo.h>
#include <ros.h>
#include <geometry_msgs/Point.h>

#define SERVO_PIN_1 3
#define SERVO_PIN_2 5
#define SERVO_PIN_3 6

ros::NodeHandle nh;

Servo servo1;
Servo servo2;
Servo servo3;

void messageCallback(const geometry_msgs::Point& msg)
{
  int angle1 = constrain((int)msg.x, 0, 180);
  int angle2 = constrain((int)msg.y, 0, 180);
  int angle3 = constrain((int)msg.z, 0, 180);

  servo1.write(angle1);
  servo2.write(angle2);
  servo3.write(angle3);
}

ros::Subscriber<geometry_msgs::Point> sub("/arduino_ros", &messageCallback);

void setup()
{
  servo1.attach(SERVO_PIN_1);
  servo2.attach(SERVO_PIN_2);
  servo3.attach(SERVO_PIN_3);

  servo1.write(90);
  servo2.write(90);
  servo3.write(90);

  nh.initNode();
  nh.subscribe(sub);
}

void loop()
{
  nh.spinOnce();
  delay(10);
}
