#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>     // Para std::isinf

using std::placeholders::_1;

class LidarListener : public rclcpp::Node {
public:
    LidarListener() : Node("lidar_listener") {
        // QoS 10 para garantir leitura rápida
        subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", 10, std::bind(&LidarListener::topic_callback, this, _1));
    }

private:
    void topic_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) const {
        // Log para marcar o início de uma nova varredura
        // RCLCPP_INFO(this->get_logger(), "--- Nova Varredura ---");

        int pontos_detectados = 0;

        // Loop por TODOS os ângulos/pontos do sensor
        for (size_t i = 0; i < msg->ranges.size(); i++) {
            float dist = msg->ranges[i];

            // CONDIÇÃO DO FILTRO:
            // 1. !std::isinf(dist) -> Ignora infinito (sem retorno)
            // 2. dist > 0.10 -> Maior que 10 cm
            // 3. dist < 1.00 -> Menor que 1 metro

            // if (!std::isinf(dist) && dist > 0.10f && dist < 1.00f) {
                
                // Calcula o ângulo atual (Como seu publisher envia em graus, o resultado já é graus)
                float angulo = msg->angle_min + (i * msg->angle_increment);

                float var = -1.5707;
                if(var-0.0001 < angulo && angulo < var+0.0001){
                    RCLCPP_INFO(this->get_logger(), "dist: %f\n0 angle: %f\n", dist, angulo);
                }

                // RCLCPP_INFO(this->get_logger(), 
                //     "ALERTA PROXIMIDADE! Ângulo: %6.2f° | Distância: %.3fm", 
                //     angulo, dist);
                
                pontos_detectados++;
            // }
        }

        // Se quiser saber se a área segura está limpa:
        if (pontos_detectados == 0) {
            // Descomente a linha abaixo se quiser ver mensagens quando estiver livre
            // RCLCPP_INFO(this->get_logger(), "Nenhum obstáculo próximo (entre 10cm e 1m).");
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarListener>());
    rclcpp::shutdown();
    return 0;
}