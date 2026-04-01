#include <chrono>

#include "Kernel.h"
#include "config/pins.hpp"
#include "config/wheel_config.hpp"
#include "control/odometry/wheel_odometry.hpp"
#include "control/position_controller/position_controller.hpp"

// #include "driver/imu.hpp"
// #include "control/odometry/imu_wheel_odometry.hpp"

// #include "control/section_controller.hpp"
// #include "control/sections/section1.hpp"

int main() {
    constexpr int frequency = 2;
    constexpr chrono::milliseconds wait_time =
        static_cast<chrono::milliseconds>(1s) / frequency;

    Encoder front_encoder(
        InterruptInPins::OMNI_ENCODER1_A, DigitalInPins::OMNI_ENCODER1_B
    );
    Encoder rear_left_encoder(
        InterruptInPins::OMNI_ENCODER2_A, DigitalInPins::OMNI_ENCODER2_B
    );
    Encoder rear_right_encoder(
        InterruptInPins::OMNI_ENCODER3_A, DigitalInPins::OMNI_ENCODER3_B
    );
    Encoder measuring_x_encoder(
        InterruptInPins::MEASURING_ENCODER1_A,
        DigitalInPins::MEASURING_ENCODER1_B
    );
    Encoder measuring_y_encoder(
        InterruptInPins::MEASURING_ENCODER2_A,
        DigitalInPins::MEASURING_ENCODER2_B
    );

    DCMotor front_motor(
        PwmOutPins::OMNI_MOTOR1_PWM, DigitalOutPins::OMNI_MOTOR1_DIR
    );
    DCMotor rear_left_motor(
        PwmOutPins::OMNI_MOTOR2_PWM, DigitalOutPins::OMNI_MOTOR2_DIR
    );
    DCMotor rear_right_motor(
        PwmOutPins::OMNI_MOTOR3_PWM, DigitalOutPins::OMNI_MOTOR3_DIR
    );

    PIDGain motor_pid_gain = {0.7f, 0.0f, 0.0f, frequency};

    Wheels wheels = {
        .motor_front =
            {
                .positions = WheelSettings::front,
                .encoder = &front_encoder,
                .dc_motor = &front_motor,
                .pid_gain = motor_pid_gain,
            },
        .motor_rear_left =
            {
                .positions = WheelSettings::rear_left,
                .encoder = &rear_left_encoder,
                .dc_motor = &rear_left_motor,
                .pid_gain = motor_pid_gain,
            },
        .motor_rear_right =
            {
                .positions = WheelSettings::rear_right,
                .encoder = &rear_right_encoder,
                .dc_motor = &rear_right_motor,
                .pid_gain = motor_pid_gain,
            },
        .measuring_front =
            {
                .positions = WheelSettings::front,
                .encoder = &front_encoder,
            },
        .measuring_rear_left =
            {
                .positions = WheelSettings::rear_left,
                .encoder = &rear_left_encoder,
            },
        .measuring_rear_right =
            {
                .positions = WheelSettings::rear_right,
                .encoder = &rear_right_encoder,
            },
        .measuring_x =
            {
                .positions = WheelSettings::measuring_x,
                .encoder = &measuring_x_encoder,
            },
        .measuring_y = {
            .positions = WheelSettings::measuring_y,
            .encoder = &measuring_y_encoder,
        },
    };

    PIDGain position_pid_gain = {0.1f, 0.0f, 0.0f, frequency};
    constexpr meters_per_second_t max_speed = 10_mps;

    array<MeasuringWheel, 5> measuring_wheels = {
        wheels.measuring_front,
        wheels.measuring_rear_left,
        wheels.measuring_rear_right,
        wheels.measuring_x,
        wheels.measuring_y,
    };
    array<MotorWheel, 3> motor_wheels = {
        wheels.motor_front,
        wheels.motor_rear_left,
        wheels.motor_rear_right,
    };

    WheelOdometry<5> odometry(measuring_wheels);

    // Imu imu(PinsForSensor::IMU_SDA, PinsForSensor::IMU_SCL);
    // imu.init();
    // ImuWheelOdometry<5> imu_odometry(measuring_wheels, imu);

    PositionController<5, 3> position_controller(
        odometry, motor_wheels, position_pid_gain, max_speed
    );

    position_controller.setTargetPosition({10_m, 0_m, 0_deg});

    while (true) {
        auto next_exec_time = Kernel::Clock::now() + wait_time;

        Pose2D pos = position_controller.getCurrentPosition();

        printf(
            "position: %f, %f, %f\n",
            pos.x.value(),
            pos.y.value(),
            pos.theta.value()
        );
        printf(
            " encoder: %d, %d, %d\n",
            front_encoder.getCount(),
            rear_left_encoder.getCount(),
            rear_right_encoder.getCount()
        );
        printf(
            "    duty: %f, %f, %f\n",
            front_motor.getDuty(),
            rear_left_motor.getDuty(),
            rear_right_motor.getDuty()
        );
        printf("\n");

        ThisThread::sleep_until(next_exec_time);
    }

    // Servo servo(PA_0, 1s, 1s);
    // Section1 section1(position_controller, servo, {10_m, 0_m, 90_deg});
    // array<ISection *, 1> sections = {&section1};
    // SectionController<1> section_controller(sections);

    // section_controller.start();

    // while (section_controller.isRunning())
    // {
    //     wait_us(wait_time.count());
    // }
}
