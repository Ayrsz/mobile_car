#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <CYdLidar.h> 
#include <chrono>
#include <map>
#include <string>
#include <vector>
#include <limits> // Para std::numeric_limits
#include <iostream>

using namespace std;
using namespace ydlidar;

class YDLidarPublisher : public rclcpp::Node {
public:
    YDLidarPublisher() : Node("ydlidar_publisher") {
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan_grupo1", 50);

        if (!initLidar()) {
            RCLCPP_ERROR(this->get_logger(), "Falha ao iniciar o LiDAR! Encerrando nó...");
            rclcpp::shutdown();
            return;
        };
        
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&YDLidarPublisher::timerCallback, this)
        );
    }

    ~YDLidarPublisher() {
        RCLCPP_INFO(this->get_logger(), "Desligando LiDAR...");
        laser_.turnOff();
        laser_.disconnecting();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    CYdLidar laser_;
    string frame_id_ = "laser_frame";

    std::string detectLidarPort() {
        std::map<std::string, std::string> ports = lidarPortList();
        std::string port = "/dev/ydlidar";

        if (ports.empty()) {
            RCLCPP_WARN(this->get_logger(), "Nenhuma porta detectada. Usando padrão: %s", port.c_str());
            return port;
        }

        for (const auto &p : ports) {
            port = p.second;
        }
        
        RCLCPP_INFO(this->get_logger(), "Porta detectada: %s", port.c_str());
        return port;
    }

    bool initLidar() {
        string port = detectLidarPort();
        
        int baud = 512000;
        int type = TYPE_TRIANGLE;
        int devtype = YDLIDAR_TYPE_SERIAL;
        bool single = false;
        float freq = 10.0f;
        int sample_rate = 4;
        float min_r = 0.01f, max_r = 32.0f;
        float min_a = -180.0f, max_a = 180.0f;
        // ... dentro de initLidar()
        bool intensity = true;
        int intensity_bit = 10; // Experimente 8 ou 10 dependendo do seu modelo (X4, G4, etc.)

        laser_.setlidaropt(LidarPropIntenstiy, &intensity, sizeof(bool));
        laser_.setlidaropt(LidarPropIntenstiyBit, &intensity_bit, sizeof(int));

        // Outros filtros de hardware que você talvez não esteja usando:
        bool auto_reconnect = true;
        laser_.setlidaropt(LidarPropAutoReconnect, &auto_reconnect, sizeof(bool));

        /// Counterclockwise
        bool b_optvalue = false;
        laser_.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));

        laser_.setlidaropt(LidarPropSerialPort, port.c_str(), port.size());
        laser_.setlidaropt(LidarPropSerialBaudrate, &baud, sizeof(int));
        laser_.setlidaropt(LidarPropLidarType, &type, sizeof(int));
        laser_.setlidaropt(LidarPropDeviceType, &devtype, sizeof(int));
        laser_.setlidaropt(LidarPropSingleChannel, &single, sizeof(bool));
        laser_.setlidaropt(LidarPropScanFrequency, &freq, sizeof(float));
        laser_.setlidaropt(LidarPropSampleRate, &sample_rate, sizeof(int));
        laser_.setlidaropt(LidarPropMinRange, &min_r, sizeof(float));
        laser_.setlidaropt(LidarPropMaxRange, &max_r, sizeof(float));
        laser_.setlidaropt(LidarPropMinAngle, &min_a, sizeof(float));
        laser_.setlidaropt(LidarPropMaxAngle, &max_a, sizeof(float));

        if (!laser_.initialize()) return false;
        if (!laser_.turnOn()) return false;

        return true;
    }

    void timerCallback() {
        LaserScan scan_grupo1;
        if (laser_.doProcessSimple(scan_grupo1)) {
            auto msg = convertToRosMsg(scan_grupo1);
            publisher_->publish(msg);
        }
    }

    sensor_msgs::msg::LaserScan convertToRosMsg(const LaserScan& src) {
        sensor_msgs::msg::LaserScan msg;
        
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id_;

        // --- ALTERAÇÃO AQUI: Remoção da conversão para radianos ---
        // Agora os valores vão em GRAUS puros
        msg.angle_min = src.config.min_angle; 
        msg.angle_max = src.config.max_angle; 
        msg.angle_increment = src.config.angle_increment; 
        // ---------------------------------------------------------

        msg.scan_time = src.config.scan_time;
        msg.time_increment = src.config.time_increment;
        msg.range_min = src.config.min_range;
        msg.range_max = src.config.max_range;

        msg.ranges.resize(src.points.size());
        msg.intensities.resize(src.points.size());

        for (size_t i = 0; i < src.points.size(); i++) {
            float range = src.points[i].range;
            
            // Mantivemos a lógica de infinito para 0.0 pois o ROS exige isso 
            // para não tratar 0 como "obstáculo colado no sensor"
            if (range == 0.0) {
                msg.ranges[i] = std::numeric_limits<float>::infinity();
            } else {
                msg.ranges[i] = range;
            }
            
            msg.intensities[i] = src.points[i].intensity;
        }

        return msg;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<YDLidarPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}