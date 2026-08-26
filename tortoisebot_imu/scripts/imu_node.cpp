#include <cmath>
#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <memory>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>



using namespace std::placeholders;
using namespace std::chrono_literals;
using Imu = sensor_msgs::msg::Imu;


#define BNO055_I2C_ADDR 0x28
#define BNO055_QUATERNION_DATA_W_LSB 0x20
#define BNO055_GYRO_DATA_X_LSB 0x14
#define BNO055_LINEAR_ACCEL_DATA_X_LSB 0x28


class ImuPublisher : public rclcpp::Node{
    public:
    ImuPublisher():Node("imu_publisher"){
        publisher_ = this->create_publisher<Imu>("/imu/data",10);
        timer_ = this->create_wall_timer(
            100ms,std::bind(&ImuPublisher::publish_imu_data,this));

        offsets_gyroscope_ = {-2.0,-2.0,1.0};
        offsets_accelerometer_ = {-59.0,-2.0,-22.0};

        init_i2c("/dev/i2c-1",BNO055_I2C_ADDR);
        RCLCPP_INFO(this->get_logger(),"BNO055 IMU Initialized");

    }
    ~ImuPublisher(){
    if(i2c_file_ >= 0){
        close(i2c_file_);
        }
    }
    private:
    int i2c_file_ = -1;
    rclcpp::Publisher<Imu>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<double> offsets_gyroscope_;
    std::vector<double> offsets_accelerometer_;

    void init_i2c(const std::string &device, uint8_t addr){
        i2c_file_ = open(device.c_str(), O_RDWR);
        if(i2c_file_ < 0){
            RCLCPP_ERROR(this->get_logger(),"Failed to open I2C device %s", device.c_str());
            return;
        }
        if(ioctl(i2c_file_,I2C_SLAVE,addr) < 0 ){
            RCLCPP_ERROR(this->get_logger(),"Failed to acquire bus access/talk to slave");
        }
    }
    

    bool read_registers(uint8_t reg, uint8_t *buffer, size_t len)
    {
        if(i2c_file_ < 0) return false;
        if(write(i2c_file_,&reg,1) != 1) return false;
        return read(i2c_file_,buffer,len) == static_cast<ssize_t>(len);

    }
    void publish_imu_data()
    {
        auto msg = Imu();
        msg.header.stamp = this->now();
        msg.header.frame_id = "imu";

        for(int i = 0; i < 9; ++i){
            msg.orientation_covariance[i] = -1.0;
            msg.angular_velocity_covariance[i] = -1.0;
            msg.linear_acceleration_covariance[i] = -1.0;
        }

        uint8_t quad_buf[8];
        if(read_registers(BNO055_QUATERNION_DATA_W_LSB, quad_buf, 8)){
            int16_t w_raw = (quad_buf[1] << 8) | quad_buf[0];
            int16_t x_raw = (quad_buf[3] << 8) | quad_buf[2];
            int16_t y_raw = (quad_buf[5] << 8) | quad_buf[4];
            int16_t z_raw = (quad_buf[7] << 8) | quad_buf[6];

            double scale = 1.0/(1<<14);
            msg.orientation.w = w_raw * scale;
            msg.orientation.x = x_raw * scale;
            msg.orientation.y = y_raw * scale;
            msg.orientation.z = z_raw * scale;

        }
        else{
            RCLCPP_WARN(this->get_logger(),"Failed to read the quarternion data");
        }

        uint8_t gyro_burf[6];
        if(read_registers(BNO055_GYRO_DATA_X_LSB, gyro_burf, 6)){
            int16_t x_raw = (gyro_burf[1] << 8) | gyro_burf[0];
            int16_t y_raw = (gyro_burf[3] << 8) | gyro_burf[2];
            int16_t z_raw = (gyro_burf[5] << 8) | gyro_burf[0];

            double scale = M_PI / 180.0;
            msg.angular_velocity.x = (x_raw - offsets_gyroscope_[0] * scale);
            msg.angular_velocity.y = (y_raw - offsets_gyroscope_[1] * scale);
            msg.angular_velocity.z = (z_raw - offsets_gyroscope_[2] * scale);
        }
        else{
            RCLCPP_WARN(this->get_logger(),"Failed to read gyroscope data");
        }
        uint8_t accel_buf[6];
        if (read_registers(BNO055_LINEAR_ACCEL_DATA_X_LSB, accel_buf, 6)) {
            int16_t x_raw = (accel_buf[1] << 8) | accel_buf[0];
            int16_t y_raw = (accel_buf[3] << 8) | accel_buf[2];
            int16_t z_raw = (accel_buf[5] << 8) | accel_buf[4];
            
            double scale = 1.0 / 100.0;

            msg.linear_acceleration.x = (x_raw - offsets_accelerometer_[0]) * scale;
            msg.linear_acceleration.y = (y_raw - offsets_accelerometer_[1]) * scale;
            msg.linear_acceleration.z = (z_raw - offsets_accelerometer_[2]) * scale;
        } else {
        RCLCPP_WARN(this->get_logger(), "Failed to read linear acceleration data");
        }

        publisher_->publish(msg);
        RCLCPP_DEBUG(this->get_logger(),"Published IMU data");            
     
    }

    
};

int main(int argv, char **argc)
{
    rclcpp::init(argv,argc);
    auto node = std::make_shared<ImuPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
