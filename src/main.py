from modules.drone import *
from modules.camera import *
import math
import time

altitude_decolagem = 5  # Altitude de decolagem em metros
tolerancia = 0.5        # Tolerância para considerar que o drone atingiu uma posição (em metros)
sleep_time = 2          # Tempo de espera em segundos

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

        # Conectar a câmera
        camera = Camera(CameraDevice.NETWORK, connection_string="127.0.0.1:5600")
        print("Câmera estabelecida com a camera via %s" % CameraDevice.NETWORK.value)
        
        print("Drone armado e no modo GUIDED. Decolando...")
        drone.takeoff(altitude_decolagem)
        await_altitude(drone, altitude_decolagem, timeout=30)
        print("Drone decolou até %.2f metros." % altitude_decolagem)
        camera.capture_image("decolagem.jpg")

        print("Mantendo a posicão por %i segundos..." % sleep_time)
        time.sleep(sleep_time)

        drone.goto_local(100, 100)
        print("Comando de movimento enviado. Aguardando o drone atingir a posição...")

        time.sleep(10)
        print("Pare!!!")
        drone.stop()
        time.sleep(10)
        
        while not drone.is_stopped():
            time.sleep(0.5)
            
        print("Drone atingiu a posição. Mantendo a posição por 10 segundos...")
        time.sleep(10)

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

        drone.land()
        print("Comando de pouso de emergencia enviado. Aguardando o drone pousar...")
        while not drone.is_landed(tolerance=0.5, timeout=30):
            time.sleep(0.5)
        
        print("Drone pousou com sucesso.")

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

if __name__ == "__main__":
    main()