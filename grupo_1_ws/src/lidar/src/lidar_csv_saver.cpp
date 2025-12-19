#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <fstream>
#include <iostream>
#include <cmath>
#include <limits>

class LidarCsvSaver : public rclcpp::Node {
public:
    LidarCsvSaver() : Node("lidar_csv_saver") {
        // QoS Best Effort para garantir que pegamos o dado mais recente
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
        
        subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_grupo1", qos, std::bind(&LidarCsvSaver::topic_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "Aguardando dados do LiDAR para gravar CSV...");
    }

private:
    void topic_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Verifica se a varredura tem dados
        if (msg->ranges.empty()) return;

        RCLCPP_INFO(this->get_logger(), "Dados recebidos! Gravando 'scan_data.csv'...");

        std::ofstream dataFile;
        dataFile.open("scan_data.csv");

        // Cabeçalho do CSV
        dataFile << "angle_degrees,distance_meters\n";

        for (size_t i = 0; i < msg->ranges.size(); i++) {
            float range = msg->ranges[i];
            // Filtra infinitos e zeros (ruídos comuns do YDLidar)
            bool is_valid = range > msg->range_min && 
                            range < msg->range_max && 
                            !std::isinf(range) &&
                            range != 0.0f;

            if (is_valid) {
                // Cálculo do ângulo baseado no seu Publisher (que envia em graus)
                float angle = msg->angle_min + (i * msg->angle_increment);

                float angle_f_i = angle + 2*M_PI/360 * 118;

                if( angle_f_i > M_PI){
                    angle_f_i = -2*M_PI + angle_f_i;
                }

                else if (angle_f_i < -M_PI){
                    angle_f_i = 2*M_PI + angle_f_i;
                }

                float angle_f = angle_f_i*-1;

                dataFile << angle_f << "," << range << "\n";

                std::cout << angle_f << '\n';
            }
        }

        dataFile.close();
        RCLCPP_INFO(this->get_logger(), "Arquivo gravado com sucesso. Encerrando nó.");
        
        // Encerra o nó após gravar o primeiro frame completo
        rclcpp::shutdown();
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarCsvSaver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}