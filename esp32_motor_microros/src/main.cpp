#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h> 
#include <nav_msgs/msg/odometry.h> // 1. Added Odometry Header

// ====================================================================
// --- HARDWARE CONFIGURATION -----------------------------------------
// ====================================================================
#define ENCODER_L_A 32
#define ENCODER_L_B 33
const int enL = 15;
const int inL1 = 2;
const int inL2 = 4;  

#define ENCODER_R_A 25
#define ENCODER_R_B 26
const int enR = 5;
const int inR1 = 16;
const int inR2 = 17;

const int pwmChanL = 0;
const int pwmChanR = 1;
const int pwmFreq = 5000;
const int pwmResolution = 8;

// ====================================================================
// --- PHYSICAL ROBOT SPECIFICATIONS ----------------------------------
// ====================================================================
const float TICKS_PER_REV = 12.0; 
const float GEAR_RATIO = 34.0;         
const float WHEEL_DIAMETER = 0.067; 
const float WHEEL_BASE = 0.50;      

// Pre-calculate meters per individual encoder tick
const float METERS_PER_TICK = (PI * WHEEL_DIAMETER) / (TICKS_PER_REV * GEAR_RATIO);

// ====================================================================
// --- PID GAINS & STATE VARIABLES ------------------------------------
// ====================================================================
float Kp = 0.35;  
float Ki = 0.70;  
float Kd = 0.10;  

volatile float targetRPM_L = 0.0;
volatile float targetRPM_R = 0.0;
volatile int dirL = 0;
volatile int dirR = 0;

volatile long ticks_L = 0;
volatile long ticks_R = 0;
long last_ticks_L = 0;
long last_ticks_R = 0;
unsigned long last_time = 0;

// --- Global Robot Pose (Odometry States) ---
float pose_x = 0.0;
float pose_y = 0.0;
float pose_theta = 0.0;

float error_L = 0.0, lastError_L = 0.0, integral_L = 0.0, derivative_L = 0.0;
float error_R = 0.0, lastError_R = 0.0, integral_R = 0.0, derivative_R = 0.0;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// --- micro-ROS Objects ---
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// Telemetry publishers
rcl_publisher_t rpm_L_pub;
rcl_publisher_t rpm_R_pub;
std_msgs__msg__Float32 rpm_msg_L;
std_msgs__msg__Float32 rpm_msg_R;

// 2. Added Odometry Publisher & Message Instance
rcl_publisher_t odom_pub;
nav_msgs__msg__Odometry odom_msg;

void IRAM_ATTR readEncoderL();
void IRAM_ATTR readEncoderR();
void setMotors(int dL, int pwmL, int dR, int pwmR);

// --- ROS 2 CALLBACK FUNCTION (INVERSE KINEMATICS) ---
void cmd_vel_callback(const void * msvgin) {  
  const geometry_msgs__msg__Twist * incoming_msg = (const geometry_msgs__msg__Twist *)msvgin;
  
  float linear_x = incoming_msg->linear.x;
  float angular_z = incoming_msg->angular.z;
  
  float v_L = linear_x - (angular_z * WHEEL_BASE / 2.0);
  float v_R = linear_x + (angular_z * WHEEL_BASE / 2.0);
  
  float conversion_factor = 60.0 / (PI * WHEEL_DIAMETER);
  float raw_rpm_L = v_L * conversion_factor;
  float raw_rpm_R = v_R * conversion_factor;
  
  dirL = (raw_rpm_L > 0.01) ? 1 : ((raw_rpm_L < -0.01) ? -1 : 0);
  dirR = (raw_rpm_R > 0.01) ? 1 : ((raw_rpm_R < -0.01) ? -1 : 0);
  
  targetRPM_L = abs(raw_rpm_L);
  targetRPM_R = abs(raw_rpm_R);
}

// ====================================================================
// --- INITIALIZATION SETUP -------------------------------------------
// ====================================================================
void setup() {
  set_microros_transports();
  
  pinMode(ENCODER_L_A, INPUT); pinMode(ENCODER_L_B, INPUT);
  pinMode(ENCODER_R_A, INPUT); pinMode(ENCODER_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_L_A), readEncoderL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_R_A), readEncoderR, RISING);
  
  ledcSetup(pwmChanL, pwmFreq, pwmResolution);
  ledcAttachPin(enL, pwmChanL);
  pinMode(inL1, OUTPUT); pinMode(inL2, OUTPUT);

  ledcSetup(pwmChanR, pwmFreq, pwmResolution);
  ledcAttachPin(enR, pwmChanR);
  pinMode(inR1, OUTPUT); pinMode(inR2, OUTPUT);

  delay(2000); 

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_differential_node", "", &support);

  rclc_subscription_init_default(
    &subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"
  );

  rclc_publisher_init_default(
    &rpm_L_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "motor_rpm/left"
  );
  rclc_publisher_init_default(
    &rpm_R_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "motor_rpm/right"
  );

  // 3. Initialize Odometry Publisher
  rclc_publisher_init_default(
    &odom_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"
  );

  // Pre-fill static frame IDs to save string allocation cycles in loop
  odom_msg.header.frame_id.data = (char*)"odom";
  odom_msg.header.frame_id.size = strlen(odom_msg.header.frame_id.data);
  odom_msg.header.frame_id.capacity = odom_msg.header.frame_id.size + 1;
  
  odom_msg.child_frame_id.data = (char*)"base_link";
  odom_msg.child_frame_id.size = strlen(odom_msg.child_frame_id.data);
  odom_msg.child_frame_id.capacity = odom_msg.child_frame_id.size + 1;

  executor = rclc_executor_get_zero_initialized_executor();
  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &subscriber, &msg, &cmd_vel_callback, ON_NEW_DATA);
}

// ====================================================================
// --- MAIN LOOP RUNTIME (30MS CORRECTIONS & ODOMETRY) ----------------
// ====================================================================
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

  unsigned long current_time = millis();
  float elapsed_time = (current_time - last_time) / 1000.0;
  
  if (elapsed_time >= 0.03) { 
    float loc_target_L = targetRPM_L;
    float loc_target_R = targetRPM_R;
    int loc_dir_L = dirL;
    int loc_dir_R = dirR;

    portENTER_CRITICAL(&mux);
    long curr_ticks_L = ticks_L;
    long curr_ticks_R = ticks_R;
    portEXIT_CRITICAL(&mux); 
    
    // Maintain directional ticks for odometry calculations
    long delta_L = curr_ticks_L - last_ticks_L;
    long delta_R = curr_ticks_R - last_ticks_R;
    
    // --- 4. Odometry Computation (Dead Reckoning) ---
    float dS_L = (float)delta_L * METERS_PER_TICK;
    float dS_R = (float)delta_R * METERS_PER_TICK;
    
    float dS = (dS_R + dS_L) / 2.0;
    float d_theta = (dS_R - dS_L) / WHEEL_BASE;
    
    // Update global position estimates using mid-point orientation angle
    pose_x += dS * cos(pose_theta + (d_theta / 2.0));
    pose_y += dS * sin(pose_theta + (d_theta / 2.0));
    pose_theta += d_theta;
    
    // Keep orientation bound between -PI and +PI
    if (pose_theta > PI) pose_theta -= 2 * PI;
    else if (pose_theta < -PI) pose_theta += 2 * PI;

    // --- 5. Populate and Publish Odometry Message ---
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    odom_msg.header.stamp.sec = ts.tv_sec;
    odom_msg.header.stamp.nanosec = ts.tv_nsec;

    // Set Pose dimensions
    odom_msg.pose.pose.position.x = pose_x;
    odom_msg.pose.pose.position.y = pose_y;
    odom_msg.pose.pose.position.z = 0.0;

    // Conversion: Euler angle (yaw) to Quaternion (Z-axis rotation only)
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = sin(pose_theta / 2.0);
    odom_msg.pose.pose.orientation.w = cos(pose_theta / 2.0);

    // Set active twists (velocities)
    odom_msg.twist.twist.linear.x = dS / elapsed_time;
    odom_msg.twist.twist.angular.z = d_theta / elapsed_time;

    rcl_publish(&odom_pub, &odom_msg, NULL);

    // --- PID Speed Logic (Uses absolute values so PID remains stable) ---
    float factor = 60.0 / (TICKS_PER_REV * elapsed_time * GEAR_RATIO);
    float rpm_meas_L = abs((float)delta_L * factor);
    float rpm_meas_R = abs((float)delta_R * factor);
    
    rpm_msg_L.data = rpm_meas_L * loc_dir_L;
    rpm_msg_R.data = rpm_meas_R * loc_dir_R;
    rcl_publish(&rpm_L_pub, &rpm_msg_L, NULL);
    rcl_publish(&rpm_R_pub, &rpm_msg_R, NULL);

    float outL = 0.0, outR = 0.0;

    // Left Motor PID
    if (loc_dir_L == 0 || loc_target_L < 1.0) {
      integral_L = 0.0; lastError_L = 0.0;
    } else {
      error_L = loc_target_L - rpm_meas_L;
      integral_L += error_L * elapsed_time;
      derivative_L = (error_L - lastError_L) / elapsed_time;
      outL = (Kp * error_L) + (Ki * integral_L) + (Kd * derivative_L);
      outL = constrain(outL, 0.0, 255.0); 
      lastError_L = error_L;
    }

    // Right Motor PID
    if (loc_dir_R == 0 || loc_target_R < 1.0) {
      integral_R = 0.0; lastError_R = 0.0;
    } else {
      error_R = loc_target_R - rpm_meas_R;
      integral_R += error_R * elapsed_time;
      derivative_R = (error_R - lastError_R) / elapsed_time;
      outR = (Kp * error_R) + (Ki * integral_R) + (Kd * derivative_R);
      outR = constrain(outR, 0.0, 255.0);
      lastError_R = error_R;
    }
    
    setMotors(loc_dir_L, (int)outL, loc_dir_R, (int)outR);
    
    last_ticks_L = curr_ticks_L;
    last_ticks_R = curr_ticks_R;
    last_time = current_time; 
  }
}

void setMotors(int dL, int pwmL, int dR, int pwmR) {
  if (dL == 1) {
    digitalWrite(inL1, HIGH);  digitalWrite(inL2, LOW);
  } else if (dL == -1) {
    digitalWrite(inL1, LOW);   digitalWrite(inL2, HIGH);
  } else {
    digitalWrite(inL1, LOW);   digitalWrite(inL2, LOW);
  }
  ledcWrite(pwmChanL, pwmL);

  if (dR == 1) {
    digitalWrite(inR1, HIGH);  digitalWrite(inR2, LOW);
  } else if (dR == -1) {
    digitalWrite(inR1, LOW);   digitalWrite(inR2, HIGH);
  } else {
    digitalWrite(inR1, LOW);   digitalWrite(inR2, LOW);
  }
  ledcWrite(pwmChanR, pwmR);
}

void IRAM_ATTR readEncoderL() {
  if (digitalRead(ENCODER_L_B) > 0) ticks_L++; else ticks_L--;
}

void IRAM_ATTR readEncoderR() {
  if (digitalRead(ENCODER_R_B) > 0) ticks_R++; else ticks_R--;
}