from modules.drone import *

altitudeTeste = 5  # Altitude de decolagem em metros

def main():
    try:
        # Conectar o drone
        drone = Drone("tcp:127.0.0.1:5762")
        print("Conexão estabelecida com o drone via %s (system %u component %u)" % (drone.info.connection_string, drone.info.target_system, drone.info.target_component))
        
        drone.arm()
        drone.set_mode(drone.mode.GUIDED)
        
        print("Drone armado e no modo GUIDED. Decolando...")
        drone.takeoff(altitudeTeste)

        try:
            drone.await_altitude(altitudeTeste)
            print("Drone atingiu a altitude desejada na decolagem.")
        except DroneTimeout as e:
            print("Aviso: %s" % e)

        drone.land()
        print("Comando de pouso enviado. Aguardando o drone pousar...")

        try:
            drone.await_altitude(0)
            print("Drone pousou com sucesso.")
        except DroneTimeout as e:
            print("Aviso: %s" % e)

        drone.set_mode(drone.mode.STABILIZE) # Modo de voo padrão
        drone.disarm()
        print("Drone desarmado. Conexão encerrada.")

    except DroneError as e:
        print("Erro: %s" % e)


if __name__ == "__main__":
    main()