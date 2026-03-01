from modules.drone import Drone, DroneError, NotArmed, BadMode
import math
import time

altitudeDecolagem = 3   # Altitude de decolagem em metros
altitudeTeste = 5      # Altitude de movimentacão em metros

def main():
    try:
        # Conectar o drone
        drone = Drone("tcp:127.0.0.1:5762")
        print("Conexão estabelecida com o drone via %s (system %u component %u)" % (drone.info.connection_string, drone.info.target_system, drone.info.target_component))
        
        drone.set_mode(drone.mode.GUIDED)
        drone.arm()
        
        print("Drone armado e no modo GUIDED. Decolando...")
        drone.takeoff(altitudeDecolagem)

        start_takingoff_time = time.time()
        takingoff_timeout = 30  # Tempo máximo para o drone decolar em segundos
        while time.time() - start_takingoff_time < takingoff_timeout:  
            remaining_time = takingoff_timeout - (time.time() - start_takingoff_time)
            altitude = drone.get_altitude(timeout=remaining_time)
            print("Altitude atual: %.2f m" % altitude)
            if math.isclose(altitude, altitudeDecolagem, abs_tol=0.5):
                break
        print("Drone atingiu a altitude desejada na decolagem.")

        print("Mantendo a altitude por 2 segundos...")
        time.sleep(2)

        print("Alterando a altitude para %i metros..." % altitudeTeste)
        drone.set_altitude(altitudeTeste)

        start_movement_time = time.time()
        movement_timeout = 30  # Tempo máximo para o drone se movimentar em segundos
        while time.time() - start_movement_time < movement_timeout:  
            remaining_time = movement_timeout - (time.time() - start_movement_time)
            altitude = drone.get_altitude(timeout=remaining_time)
            print("Altitude atual: %.2f m" % altitude)
            if math.isclose(altitude, altitudeTeste, abs_tol=0.5):
                break
        print("Drone atingiu a altitude desejada.")
    except DroneError as e:
        print("Erro: %s" % e)

    try:
        drone.land()
        print("Comando de pouso enviado. Aguardando o drone pousar...")

        start_landing_time = time.time()
        landing_timeout = 30  # Tempo máximo para o drone pousar em segundos
        while time.time() - start_landing_time < landing_timeout: 
            remaining_time = landing_timeout - (time.time() - start_landing_time)
            altitude = drone.get_altitude(timeout=remaining_time)
            if math.isclose(altitude, 0, abs_tol=0.1):
                break
        print("Drone pousou com sucesso.")

        drone.disarm()
        print("Drone desarmado. Conexão encerrada.")
    except DroneError as e:
        print("Erro: %s" % e)

if __name__ == "__main__":
    main()