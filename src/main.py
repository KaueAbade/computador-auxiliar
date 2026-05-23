from modules.drone import *
from modules.camera import *
import math
import time
import os

altitude_decolagem = 5  # Altitude de decolagem em metros
tolerancia = 0.5        # Tolerância para considerar que o drone atingiu uma posição em metros

def main():
    try:
        # Conectando ao drone
        drone = Drone("tcp:127.0.0.1:5762")
        print("Conexão estabelecida com o drone via %s (system %u component %u)" % (drone.info.connection_string, drone.info.target_system, drone.info.target_component))
        while True:
            try:
                drone.set_mode(drone.mode.GUIDED)
                drone.arm()
            except CommandRejected as e:
                print("Drone não armado. Tentando novamente...")
                time.sleep(1)
            else:
                print("Drone armado e no modo GUIDED.")
                break

        # Conectando à câmera
        while True:
            try:
                camera = Camera(CameraDevice.GSTREAMER, connection_string="127.0.0.1:5600")
            except Exception as e:
                print("Erro ao conectar à câmera: %s" % e)
                time.sleep(1)
            else:
                print("Câmera estabelecida com a camera via %s" % CameraDevice.GSTREAMER.value)
                break

        # Aponta o gimbal para frente e decola até a altitude de decolagem
        print("Iniciando sequência de voo...")
        drone.slew_gimbal(-90, 0)  # -90 graus de pitch aponta o gimbal para frente
        drone.takeoff(altitude_decolagem)

        # Aguarda o drone atingir a altitude de decolagem e depois tira uma foto
        await_altitude(drone, altitude_decolagem, timeout=30)
        array_to_image(camera.capture_array(), "captura_frente.jpg")
        print("Drone decolou até %.2f metros. Imagem capturada e salva como 'captura_frente.jpg'." % altitude_decolagem)

        # Movimenta o drone 10 metros em X e Y e aponta o gimbal para baixo
        drone.goto_local(10, 10)
        drone.slew_gimbal(0, 180)  # Aponta o gimbal para baixo

        # Tira uma foto quando o drone atingir a posição alvo
        while not drone.is_stopped():
            time.sleep(0.5)
        array_to_image(camera.capture_array(), "captura_baixo.jpg")
        print("Drone se movimentou para a posição alvo. Imagem capturada e salva como 'captura_baixo.jpg'.")

        # Retorna o drone para a posição de decolagem
        drone.return_to_launch()
        print("Comando de retorno enviado. Aguardando o drone retornar para a posição de decolagem...")
        while not drone.is_landed(tolerance=0.5, timeout=30):
            time.sleep(0.5)
        
        print("Drone pousou na posição de decolagem com sucesso.")

    except DroneTimeout as e:
        print("Timeout: %s" % e)

    except DroneUnavailable as e:
        print("Drone indisponível: %s" % e)

    except DroneError as e:
        print("Erro: %s" % e)

        if drone.is_armed():
            drone.land()
            print("Comando de pouso de emergencia enviado. Aguardando o drone pousar...")
            while not drone.is_landed(tolerance=0.5, timeout=30):
                time.sleep(0.5)
            print("Drone pousou com sucesso.")
        else:
            print("Drone já desarmado, pouso de emergência não necessário.")

    drone.disarm()
    print("Drone desarmado. Conexão encerrada.")

def await_altitude(drone, target_altitude, timeout):
    start_time = time.time()
    while time.time() - start_time < timeout:
        remaining_time = timeout - (time.time() - start_time)
        altitude = drone.get_altitude(timeout=remaining_time)
        if math.isclose(altitude, target_altitude, abs_tol=tolerancia):
            return True
    return False

def array_to_image(array, filename):
    output_folder = os.path.join(os.getcwd(), "output")
    if not os.path.exists(output_folder):
        os.makedirs(output_folder)
    cv2.imwrite(os.path.join(output_folder, filename), array)

if __name__ == "__main__":
    main()