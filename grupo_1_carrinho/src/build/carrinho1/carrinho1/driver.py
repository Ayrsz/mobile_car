import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import lgpio
import time
from math import pi as PI
from threading import Thread


# Variáveis para cálculo da velocidade
RAIO_RODA = 0.034 
DISTANCIA_ENTRE_RODA = 0.2185
PULSOS_POR_VOLTA = 56 * 11
DISTANCIA_POR_PULSO = 2*PI*RAIO_RODA/PULSOS_POR_VOLTA
#########################

##### Mapeamento dos pinos #####

#A = ESQUERDO
#B = DIREIRO

t = 0.3

## Controle dos motores
PWMA_PIN = 13
PWMB_PIN = 12

AIN1_PIN = 24
AIN2_PIN = 22
BIN1_PIN = 16
BIN2_PIN = 17

STBY_PIN = 27
#############

## Encoders

# Motor Esquerdo(A)
ENC_AMR_ESQ = 5
ENC_VRD_ESQ = 6
###

# Motor direito(B)
ENC_AMR_DIR = 26
ENC_VRD_DIR = 23

# Setup interface 
h = lgpio.gpiochip_open(0)

#############

GLOBAL_qtd_pulsos_dir = 0
GLOBAL_qtd_pulsos_esq = 0
GLOBAL_pwmA = 0
GLOBAL_pwmB = 0
GLOBAL_vel_alvo_dir = 0.213622
GLOBAL_vel_alvo_esq = 0.213622

# callback chamado em cada borda de subida
def contador_pulsos_dir(gpio, level, tick, user):
    global GLOBAL_qtd_pulsos_dir
    GLOBAL_qtd_pulsos_dir += 1

def contador_pulsos_esq(gpio, level, tick, user):
    global GLOBAL_qtd_pulsos_esq
    GLOBAL_qtd_pulsos_esq += 1


def run():
    i = 0
    try:
        while True:
            global GLOBAL_pwmA
            global GLOBAL_pwmB
            global GLOBAL_vel_alvo_dir
            global GLOBAL_vel_alvo_esq
            global GLOBAL_qtd_pulsos_dir
            global GLOBAL_qtd_pulsos_esq
          
            print("Velocidade atual direito: ", GLOBAL_qtd_pulsos_dir*DISTANCIA_POR_PULSO*1.0/t)
            print("Velocidade atual esquerdo: ", GLOBAL_qtd_pulsos_esq*DISTANCIA_POR_PULSO*1.0/t)
            print("qtd pulsos dir: ", GLOBAL_qtd_pulsos_dir)
            print("qtd pulsos esq: ", GLOBAL_qtd_pulsos_esq)
            print("vel alvo dir: ", GLOBAL_vel_alvo_dir)
            print("vel alvo esq: ", GLOBAL_vel_alvo_esq)
            print("testando o drive")


            vel_dir = GLOBAL_qtd_pulsos_dir*DISTANCIA_POR_PULSO*1.0/t
            vel_esq = GLOBAL_qtd_pulsos_esq*DISTANCIA_POR_PULSO*1.0/t

            diff_esq = GLOBAL_vel_alvo_esq - vel_esq
            diff_dir = GLOBAL_vel_alvo_dir - vel_dir
            print("erro esq: ", diff_esq)
            print("erro dir: ", diff_dir)

            K=10

            GLOBAL_pwmA += K * diff_esq
            GLOBAL_pwmB += K * diff_dir
            if GLOBAL_pwmA < 0: GLOBAL_pwmA = 0
            if GLOBAL_pwmB < 0: GLOBAL_pwmB = 0
            #print("valor pwmB: ", GLOBAL_pwmB)
            #print("valor pwmA: ", GLOBAL_pwmA)
            if GLOBAL_vel_alvo_dir == 0 and GLOBAL_vel_alvo_esq == 0:
                print("teste")
                lgpio.tx_pwm(h, PWMA_PIN, 1000, 0)
                lgpio.tx_pwm(h, PWMB_PIN, 1000, 0)
            else:
                lgpio.tx_pwm(h, PWMA_PIN, 1000, GLOBAL_pwmA)
                lgpio.tx_pwm(h, PWMB_PIN, 1000, GLOBAL_pwmB)
                

            GLOBAL_qtd_pulsos_dir = 0
            GLOBAL_qtd_pulsos_esq = 0
            # print("pulsos_dir: ", GLOBAL_qtd_pulsos_dir)
            # print("pulsos_esq: ", GLOBAL_qtd_pulsos_esq)
            time.sleep(t)
    except KeyboardInterrupt:
        lgpio.tx_pwm(h,PWMA_PIN, 10000, 0)
        lgpio.tx_pwm(h,PWMB_PIN, 10000, 0)
        time.sleep(0.5)
        print("Saindo...")
        lgpio.gpiochip_close(h)


class DriverSubscriber(Node):

    def __init__(self):
        super().__init__('driver')
        self.subscription = self.create_subscription(
            String,
            'driver_topic',
            self.message_from_processing,
            10)

        lgpio.gpio_claim_output(h, BIN1_PIN)
        lgpio.gpio_claim_output(h, BIN2_PIN)
        lgpio.gpio_claim_output(h, STBY_PIN)
        lgpio.gpio_claim_output(h, PWMB_PIN)
        lgpio.gpio_claim_output(h, PWMA_PIN)
        lgpio.gpio_claim_output(h, AIN1_PIN)
        lgpio.gpio_claim_output(h, AIN2_PIN)

        lgpio.gpio_claim_alert(h,ENC_VRD_ESQ,1)
        lgpio.callback(h,ENC_VRD_ESQ, 1, contador_pulsos_esq)

        lgpio.gpio_claim_alert(h,ENC_AMR_DIR,1)
        lgpio.callback(h,ENC_AMR_DIR, 1, contador_pulsos_dir)


        #print("Lendo encoder... pressione Ctrl+C para parar")

        lgpio.gpio_write(h,STBY_PIN,1)

        lgpio.gpio_write(h,AIN1_PIN,0)
        lgpio.gpio_write(h,AIN2_PIN,1)
        lgpio.gpio_write(h,BIN1_PIN,1)
        lgpio.gpio_write(h,BIN2_PIN,0)

        lgpio.tx_pwm(h, PWMA_PIN, 1000, 0)
        lgpio.tx_pwm(h, PWMB_PIN, 1000, 0)

        running_thread = Thread(target=run)
        running_thread.start()

        
    def message_from_processing(self, msg):
        msg = str(msg.data)
        msg = msg.split("|")
        vel_linear_alvo = float(msg[0])
        vel_angular_alvo = float(msg[1])

        global GLOBAL_vel_alvo_dir 
        GLOBAL_vel_alvo_dir = vel_linear_alvo + DISTANCIA_ENTRE_RODA/2*vel_angular_alvo
        global GLOBAL_vel_alvo_esq 
        GLOBAL_vel_alvo_esq = vel_linear_alvo - DISTANCIA_ENTRE_RODA/2*vel_angular_alvo

        self.get_logger().info('I heard: "%s"' % msg)

        if(GLOBAL_vel_alvo_dir < 0):
            lgpio.gpio_write(h,BIN1_PIN,0)
            lgpio.gpio_write(h,BIN2_PIN,1)
            GLOBAL_vel_alvo_dir = -GLOBAL_vel_alvo_dir
        elif(GLOBAL_vel_alvo_dir > 0):
            lgpio.gpio_write(h,BIN1_PIN,1)
            lgpio.gpio_write(h,BIN2_PIN,0)

        if(GLOBAL_vel_alvo_esq < 0):
            lgpio.gpio_write(h,AIN1_PIN,1)
            lgpio.gpio_write(h,AIN2_PIN,0)
            GLOBAL_vel_alvo_esq = -GLOBAL_vel_alvo_esq

        elif(GLOBAL_vel_alvo_esq > 0):
            lgpio.gpio_write(h,AIN1_PIN,0)
            lgpio.gpio_write(h,AIN2_PIN,1)


def main(args=None):
    rclpy.init(args=args)

    driverSub = DriverSubscriber()

    rclpy.spin(driverSub)


    driverSub.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()