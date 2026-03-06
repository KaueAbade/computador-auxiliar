from modules.drone import *
from modules.camera import *
import math
import time

altitude_decolagem = 5  # Altitude de decolagem em metros
tolerancia = 0.5        # Tolerância para considerar que o drone atingiu uma posição (em metros)

def main():
    try:
        # Conectar o drone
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
                break

        camera = Camera(CameraDevice.GSTREAMER, connection_string="127.0.0.1:5600")
        print("Câmera estabelecida com a camera via %s" % CameraDevice.GSTREAMER.value)

        print("Drone armado e no modo GUIDED. Decolando...")
        drone.takeoff(altitude_decolagem)

        drone.slew_gimbal(-90, 0)  # Aponta o gimbal para baixo

        await_altitude(drone, altitude_decolagem, timeout=30)
        print("Drone decolou até %.2f metros." % altitude_decolagem)

        array_to_image(camera.capture_array(), "captura.jpg")
        print("Imagem capturada e salva como 'captura.jpg'.")

        drone.goto_local(100, 100)
        drone.slew_gimbal(0, 0)  # Retorna o gimbal para a posição original
        print("Comando de movimento enviado. Aguardando o drone atingir a posição...")

        sleep(10)  # Aguarda um tempo para o drone começar a se mover
        print("Pare!!!")
        drone.stop()

        while not drone.is_stopped():
            time.sleep(0.5)

        array_to_image(camera.capture_array(), "captura_parada.jpg")
        print("Imagem capturada após parada e salva como 'captura_parada.jpg'.")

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
    output_path = "./output/"
    cv2.imwrite(output_path + filename, array)

if __name__ == "__main__":
    main()