#include <memory>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/bool.hpp>


#include <pigpio.h>

using namespace std::placeholders;
using Twist = geometry_msgs::msg::Twist;
using Int32 = std_msgs::msg::Int32;
using Bool = std_msgs::msg::Bool;

const int LEFT_EN = 13;
const int RIGHT_EN = 12;

const int LEFT_BACKWARD = 5;
const int LEFT_FORWARD = 6;
const int RIGHT_FORWARD = 16;
const int RIGHT_BACKWARD = 20;

const double MOTOR_RPM = 60;
const double WHEEL_DIA = 0.065;
const double WHEEL_SEP = 0.17;
const double MAX_PWM_VAL = 100;
const double MIN_PWM_VAL = 20;

const double WHEEL_RADIUS = WHEEL_DIA /2.0;
const double CIRCUMFERENCE = 2.0 * M_PI * WHEEL_RADIUS;
const double MAX_SPEED = (CIRCUMFERENCE * MOTOR_RPM) / 60.0;


class Differential : public rclcpp::Node {
    public:
    Differential() : Node("differential"){
        vel_subscription_ = this->create_subscription<Twist>("cmd_vel",10,std::bind(&Differential::callback,this,_1));
        lpwm_pub_ = this->create_publisher<Int32>("lpwm",10);
        rpwm_pub_ = this->create_publisher<Int32>("rpwm",10);
        ldir_pub_ = this->create_publisher<Bool>("ldir", 10);
        rdir_pub_ = this->create_publisher<Bool>("rdir", 10);
    }
    ~Differential()
    {
        stop();
    }

    private:
    void stop()
    {
        gpioPWM(LEFT_EN,0);
        gpioPWM(RIGHT_EN,0);
        gpioWrite(LEFT_FORWARD, PI_HIGH);
        gpioWrite(LEFT_BACKWARD, PI_HIGH);
        gpioWrite(RIGHT_FORWARD, PI_HIGH);
        gpioWrite(RIGHT_BACKWARD, PI_HIGH);

        Int32 zero_pwm_;
        zero_pwm_.data = 0;
        Bool true_dir_;
        true_dir_.data = true;

        lpwm_pub_->publish(zero_pwm_);
        rpwm_pub_->publish(zero_pwm_);
        ldir_pub_->publish(true_dir_);
        rdir_pub_->publish(true_dir_);
        
    }

    void wheel_vel_executer(double left_speed, double right_speed)
    {
        double lspeedPWM = std::max(std::min(((std::abs(left_speed) / MAX_SPEED) * MAX_PWM_VAL), MAX_PWM_VAL), MIN_PWM_VAL);
        double rspeedPWM = std::max(std::min(((std::abs(right_speed) / MAX_SPEED) * MAX_PWM_VAL), MAX_PWM_VAL), MIN_PWM_VAL);

        gpioPWM(LEFT_EN, static_cast<int>(lspeedPWM));
        gpioPWM(RIGHT_EN, static_cast<int>(rspeedPWM));

        Int32 lpwm_msg, rpwm_msg;
        lpwm_msg.data = static_cast<int>(lspeedPWM);
        rpwm_msg.data = static_cast<int>(rspeedPWM);
        lpwm_pub_->publish(lpwm_msg);
        rpwm_pub_->publish(rpwm_msg);

        Bool ldir_msg, rdir_msg;

        if(left_speed >= 0.0)
        {
            gpioWrite(LEFT_FORWARD, PI_HIGH);
            gpioWrite(LEFT_BACKWARD, PI_LOW);
            ldir_msg.data = true;
        }
        else{
            gpioWrite(LEFT_FORWARD, PI_LOW);
            gpioWrite(LEFT_BACKWARD, PI_HIGH);
            ldir_msg.data = false;
        }
        ldir_pub_->publish(ldir_msg);

         if (right_speed >= 0.0) {
            gpioWrite(RIGHT_FORWARD, PI_HIGH);
            gpioWrite(RIGHT_BACKWARD, PI_LOW);
            rdir_msg.data = true;
        } else {
            gpioWrite(RIGHT_FORWARD, PI_LOW);
            gpioWrite(RIGHT_BACKWARD, PI_HIGH);
            rdir_msg.data = false;
        }
        rdir_pub_->publish(rdir_msg);
    }
    
    void callback()
    {   
        double linear_vel = data->linear.x;
        double angular_vel = data->angular.z;

        double VrplusVl = 2.0 * linear_vel;
        double VrminusVl = angular_vel * WHEEL_SEPARATION;

        double right_vel = (VrplusVl + VrminusVl) / 2.0;
        double left_vel = VrplusVl - right_vel;

        if (left_vel == 0.0 && right_vel == 0.0) {
            stop();
        } else {
            wheel_vel_executer(left_vel, right_vel);
        }
    }

    rclcpp::Subscription<Twist>::SharedPtr vel_subscription_;
    rclcpp::Publisher<Int32>::SharedPtr lpwm_pub_;
    rclcpp::Publisher<Int32>::SharedPtr rpwm_pub_;
    rclcpp::Publisher<Bool>::SharedPtr ldir_pub_;
    rclcpp::Publisher<Bool>::SharedPtr rdir_pub_;


};


bool init_gpio(){
    if (gpioInitialise() < 0) {
        std::cerr<<"pigpio library initialisation failed!!" <<std::endl;
        return false;
    }

    gpioSetMode(LEFT_EN, PI_OUTPUT);
    gpioSetMode(RIGHT_EN, PI_OUTPUT);
    gpioSetMode(LEFT_FORWARD, PI_OUTPUT);
    gpioSetMode(LEFT_BACKWARD, PI_OUTPUT);
    gpioSetMode(RIGHT_FORWARD, PI_OUTPUT);
    gpioSetMode(RIGHT_BACKWARD, PI_OUTPUT);

    gpioSetPWMfrequency(LEFT_EN, 100);
    gpioSetPWMfrequency(RIGHT_EN, 100);
}

int main(int argc, char **argv)
{

    if (!init_gpio()) return -1;

    rclcpp::init(argc,argv);
    auto node = std::make_shared<Differential>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    gpioTerminate();
    return 0;
}
