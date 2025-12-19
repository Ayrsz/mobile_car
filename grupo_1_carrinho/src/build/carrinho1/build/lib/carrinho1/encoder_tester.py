import lgpio
import time
from math import pi as PI



# Variáveis para cálculo da velocidade
RAIO_RODA = 0.034 
DISTANCIA_ENTRE_RODA = 0.2185
PULSOS_POR_VOLTA = 56 * 11
DISTANCIA_POR_PULSO = 2*PI*RAIO_RODA/PULSOS_POR_VOLTA
#########################

##### Mapeamento dos pinos #####

#A = ESQUERDO
#B = DIREIRO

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
#############

h = lgpio.gpiochip_open(0)

t = 0.1
qtd_pulsos_dir = 0
qtd_pulsos_esq = 0
# callback chamado em cada borda de subida
def contador_pulsos_dir(gpio, level, tick, user):
    global qtd_pulsos_dir
    qtd_pulsos_dir += 1

def contador_pulsos_esq(gpio, level, tick, user):
    global qtd_pulsos_esq
    qtd_pulsos_esq += 1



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

pwmA = 30.0
pwmB = 30.0
vel_linear = 0.1
vel_angular = 0

vel_alvo_dir = vel_linear + DISTANCIA_ENTRE_RODA/2*vel_angular
vel_alvo_esq = vel_linear - DISTANCIA_ENTRE_RODA/2*vel_angular
if(vel_alvo_dir < 0):
    lgpio.gpio_write(h,BIN1_PIN,0)
    lgpio.gpio_write(h,BIN2_PIN,1)
    vel_alvo_dir = -vel_alvo_dir

if(vel_alvo_esq < 0):
    lgpio.gpio_write(h,AIN1_PIN,1)
    lgpio.gpio_write(h,AIN2_PIN,0)
    vel_alvo_esq = -vel_alvo_esq



lgpio.tx_pwm(h, PWMA_PIN, 1000, 100)
lgpio.tx_pwm(h, PWMB_PIN, 1000, 100)

acumulado_esq = 0
acumulado_dir = 0


try:
    while True:
        print("Velocidade atual direito: ", qtd_pulsos_dir*DISTANCIA_POR_PULSO*1.0/t)
        print("Velocidade atual esquerdo: ", qtd_pulsos_esq*DISTANCIA_POR_PULSO*1.0/t)
        print("qtd pulsos dir: ", qtd_pulsos_dir)
        print("qtd pulsos esq: ", qtd_pulsos_esq)
        print("vel alvo dir: ", vel_alvo_dir)
        print("vel alvo esq: ", vel_alvo_esq)

        vel_dir = qtd_pulsos_dir*DISTANCIA_POR_PULSO*1.0/t
        vel_esq = qtd_pulsos_esq*DISTANCIA_POR_PULSO*1.0/t

        diff_esq = vel_alvo_esq - vel_esq
        acumulado_esq += diff_esq
        diff_dir = vel_alvo_dir - vel_dir
        acumulado_dir += diff_dir
        K = 10

        pwmA += K * diff_esq #+ 1 * acumulado_esq
        pwmB += K * diff_dir #+ 1 * acumulado_dir
        if pwmA < 0: pwmA = 0
        if pwmB < 0: pwmB = 0
        print("valor pwmB: ", pwmB)
        print("valor pwmA: ", pwmA)
        lgpio.tx_pwm(h, PWMA_PIN, 1000, pwmA)
        lgpio.tx_pwm(h, PWMB_PIN, 1000, pwmB)
        print("acumulado dir: ", acumulado_dir)
        print("acumulado esq: ", acumulado_esq)

        qtd_pulsos_dir = 0
        qtd_pulsos_esq = 0
        # print("pulsos_dir: ", qtd_pulsos_dir)
        # print("pulsos_esq: ", qtd_pulsos_esq)
        time.sleep(t)
except KeyboardInterrupt:
    lgpio.tx_pwm(h,PWMA_PIN, 10000, 0)
    lgpio.tx_pwm(h,PWMB_PIN, 10000, 0)
    time.sleep(0.5)
    print("Saindo...")
    lgpio.gpiochip_close(h)
