from modules.drone import *

altitudeTeste = 5  # Altitude de decolagem em metros

def main():
    try:
        # Conectar o drone
        drone = Drone("tcp:127.0.0.1:5762")
        print("Conexão estabelecida com o drone via %s (system %u component %u)" % (drone.info.connection_string, drone.info.target_system, drone.info.target_component))
        
        drone.set_mode(drone.mode.GUIDED)
        drone.arm()
        
        print("Drone armado e no modo GUIDED. Decolando...")
        drone.takeoff(altitudeTeste)

        start_takingoff_time = time()
        takingoff_timeout = 30  # Tempo máximo para o drone decolar em segundos
        while time() - start_takingoff_time < takingoff_timeout:  
            remaining_time = takingoff_timeout - (time() - start_takingoff_time)
            altitude = drone.get_altitude(timeout=remaining_time)
            if isclose(altitude, altitudeTeste, abs_tol=0.1):
                break
        print("Drone atingiu a altitude desejada na decolagem.")
    except DroneError as e:
        print("Erro: %s" % e)

    try:
        drone.land()
        print("Comando de pouso enviado. Aguardando o drone pousar...")

        start_landing_time = time()
        landing_timeout = 30  # Tempo máximo para o drone pousar em segundos
        while time() - start_landing_time < landing_timeout: 
            remaining_time = landing_timeout - (time() - start_landing_time)
            altitude = drone.get_altitude(timeout=remaining_time)
            if isclose(altitude, 0, abs_tol=0.1):
                break
        print("Drone pousou com sucesso.")

        drone.disarm()
        print("Drone desarmado. Conexão encerrada.")
    except DroneError as e:
        print("Erro: %s" % e)

if __name__ == "__main__":
    main()