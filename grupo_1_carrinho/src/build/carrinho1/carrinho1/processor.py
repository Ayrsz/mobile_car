import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import lgpio
import time
from math import pi as PI
from threading import Thread
import numpy as np

VEL_LINEAR = 0.1
global VEL_ANGULAR 
VEL_ANGULAR = 0


class Processor(Node):

    def __init__(self):
        super().__init__('processor')
        self.subscription = self.create_subscription(
            LaserScan,
            'scan_grupo1',
            self.message_from_lidar,
            10)
        
        self.publisher_ = self.create_publisher(String, 'driver_topic', 10)
        #self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        self.message_to_driver()
        self.i += 1
    
        
    def message_from_lidar(self, msg):
        global VEL_ANGULAR
        start_angle = msg.angle_min
        end_angle = msg.angle_max

        angles = []
        j = 0
        for i in msg.ranges:
            angle_0 = msg.angle_min + j * msg.angle_increment
            angle_f_i = angle_0 + 2*PI/360 * 118
            if angle_f_i > PI:
                angle_f_i = -2*PI + angle_f_i
            elif angle_f_i < -PI:
                angle_f_i = 2*PI + angle_f_i
            
            angle_f = angle_f_i*-1
            angles.append(angle_f)
            j = j + 1

        ## será considerado ângulo 0 como sendo o ângul1  # secondso "para frente" do carro, angulos positivos no sentido anti horário e ângulos negativos sentido horário
        ## OBS.: a partir deste ponto, todas as indicações do Lidar serão consideradas como filtradas, então filtros adicionais devem ser feitos acima

        #    45°    -45°
        #     \  0° /
        #      \ | /
        #       \|/
        #        ^
        #      |   |
        #      |   |
        #       ---
        #       rear

        ## implementando vfh, para tal, vamos pegar um cone de 120°, ou seja, 60° -> -60°
        ## cada setor terá um ângulo de 5° ou seja, haverão 120/5 = 24 setores
        ## cada setor terá o ângulo inicial, e densidade de obstâculos
        cone_angle = 2*PI/3 # 120°
        angle_diff = 2*PI/72 # 5°
        sector_max_dist = 0.4
        sector_min_dist = 0
        k = 1
        threshold = 0.1

        # inicializando os setores
        setores = []
        for i in np.arange(-cone_angle/2, cone_angle/2, angle_diff):
            setores.append([i, 0])
        # seconds
        # obtendo a densidade de obstáculo de cada setor
        i = 0

        for distance in msg.ranges:
            angle = angles[i]

            if angle <= cone_angle/2 and angle >= -cone_angle/2 and distance <= sector_max_dist and distance >= sector_min_dist:
                setor_i = self.get_setor_from_angle(setores, angle, angle_diff)
                if setor_i is not None:
                    setores[setor_i][1] += k * (1 - distance/sector_max_dist)

            i = i + 1

        for i in range(len(setores)):
            if setores[i][1] <= threshold:
                setores[i][1] = 1
            else:
                setores[i][1] = 0
        
        max_continuos_place = 0
        values = []

        # Encontrar a maior subsequencia de 1's, encontrar o arco, CUIDADO! Problema é definir o threshold
        
        max_len = 0
        size = 0
        start = 0
        end = 0
        best_start = 0
        best_end = 0
        for i in range(len(setores)):
            
            if setores[i][1] == 1 and size == 0:
                start = setores[i][0]
                
            if setores[i][1] == 1:
                size += 1
            if (setores[i][1] == 0 and size > 0) or (i >= len(setores)-1):
                end = setores[i][0]
                if size > max_len:
                    max_len = size
                    best_start = start
                    best_end = end
                size = 0
        
        msg_out = String()
        if max_len <= 2:
            
            msg_out.data = f"{0}|{0}"
            self.publisher_.publish(msg_out)
    
            self.get_logger().info(
                f"TAMANHO DO SETOR: {max_len:.3f}\n"+
                f"VEL_ANGULAR atualizado PARAR!: {0:.3f}"
            )
            
        else:
        
            target_angle = (best_start + best_end) / 2
            offset = 0.1
            VEL_ANGULAR = 2*target_angle + offset
            
            msg_out.data = f"{VEL_LINEAR}|{VEL_ANGULAR}"
            self.publisher_.publish(msg_out)

            self.get_logger().info(
                f"TAMANHO DO SETOR: {max_len:.3f}\n"+
                f"VEL_ANGULAR atualizado: {VEL_ANGULAR:.3f}"
            )


        
    def message_to_driver(self):
        msg = String()
        msg.data = f"{VEL_LINEAR}|{VEL_ANGULAR}"
        self.publisher_.publish(msg)
        self.get_logger().info(f'Enviado: {msg.data}')
        

        

    def get_setor_from_angle(self, setores, angle, angle_diff):
        for i, setor in enumerate(setores):
            if angle >= setor[0] and angle <= setor[0] + angle_diff:
                return i





def main(args=None):
    rclpy.init(args=args)

    processor = Processor()

    rclpy.spin(processor)


    processor.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
